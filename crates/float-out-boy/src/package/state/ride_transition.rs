use super::darkride::DarkRide;
use super::motor_runtime::MotorRuntimeSnapshot;
use super::reverse_stop::ReverseStop;
use super::{
    Angle, Current, FloatOutBoyBeeperAlert, FloatOutBoyChargingState, FloatOutBoyFootpadState,
    FloatOutBoyMode, FloatOutBoyPackageState, FloatOutBoyRunState, FloatOutBoySetpointAdjustment,
    FloatOutBoyStopCause, FloatOutBoyStopCondition, FloatOutBoyWheelSlipState, Imu,
    RideModifierInput, Rpm, SystemInstant,
};
use crate::protocol::saturating_trunc_f32_to_u8;
use crate::protocol::{FloatOutBoyBeepReason, FloatOutBoyRideState};
use vescpkg_rs::BmsFaults;
use vescpkg_rs::TickDuration;
use vescpkg_rs::{
    BatteryCellCount, Ratio, RpmPerSecond, SignedRatio, Temperature, VescSeconds, Voltage,
};

// C map: parking-brake quickstop thresholds at `third_party/float-out-boy/src/main.c:419-421`.
const QUICK_STOP_ERPM: Rpm = Rpm::from_revolutions_per_minute(200.0);
const QUICK_STOP_PITCH: Angle = Angle::from_degrees(14.0);
// C map: pitch/quickstop remote-setpoint suppression at
// `third_party/float-out-boy/src/main.c:419-421,499-506`.
const REMOTE_SETPOINT_FAULT_ANGLE: Angle = Angle::from_degrees(30.0);
// C map: moving switch-fault suppression roll limit at `third_party/float-out-boy/src/main.c:393-397`.
const MOVING_FAULT_ROLL: Angle = Angle::from_degrees(40.0);
// C map: push-start speed and angle thresholds at `third_party/float-out-boy/src/main.c:1055-1067`.
const PUSH_START_ERPM_MIN: Rpm = Rpm::from_revolutions_per_minute(1000.0);
const PUSH_START_ANGLE: Angle = Angle::from_degrees(45.0);
// C map: wheelslip detection and traction-control clear thresholds at
// `third_party/float-out-boy/src/main.c:551-575`.
const TRACTION_ACCEL_DETECT: RpmPerSecond = RpmPerSecond::from_rpm_per_second(10_000.0);
const TRACTION_ACCEL_CLEAR: RpmPerSecond = RpmPerSecond::from_rpm_per_second(7_000.0);
const TRACTION_DUTY: SignedRatio = SignedRatio::from_ratio_const(0.3);
const TRACTION_CLEAR_DELAY: TickDuration = TickDuration::saturating_from_millis(200);
const TRACTION_RAW_DUTY_CLEAR: Ratio = Ratio::from_ratio_const(0.85);
const TRACTION_ERPM: Rpm = Rpm::from_revolutions_per_minute(2000.0);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum FloatOutBoyStateTransition {
    Hold,
    ContinueRunning,
    RestoreFlywheel,
    Stop(FloatOutBoyStopCause),
    Engage,
}

impl FloatOutBoyStateTransition {
    fn fault(condition: FloatOutBoyStopCondition) -> Self {
        Self::Stop(FloatOutBoyStopCause::Fault(condition))
    }
}

/// Apply Float Out Boy's run-state writes after fault and engage decisions.
///
/// Source map: `state_stop` sets READY, stop condition, and clears wheelslip at
/// `third_party/float-out-boy/src/state.c:29-33`; `state_engage` sets RUNNING,
/// `SAT_CENTERING`, and `STOP_NONE` at `third_party/float-out-boy/src/state.c:36-39`;
/// READY flywheel abort returns to NORMAL before startup checks at
/// `third_party/float-out-boy/src/main.c:957-963` via `third_party/float-out-boy/src/main.c:1869-1873`.
#[inline]
pub(crate) fn apply_float_out_boy_transition(
    ride: FloatOutBoyRideState,
    transition: FloatOutBoyStateTransition,
) -> FloatOutBoyRideState {
    match transition {
        FloatOutBoyStateTransition::Hold | FloatOutBoyStateTransition::ContinueRunning => ride,
        FloatOutBoyStateTransition::RestoreFlywheel => ride.with_mode(FloatOutBoyMode::Normal),
        FloatOutBoyStateTransition::Stop(cause) => {
            let stopped = ride
                .with_run_state(FloatOutBoyRunState::Ready)
                .with_wheelslip(FloatOutBoyWheelSlipState::None);
            match cause {
                FloatOutBoyStopCause::Fault(condition) => stopped.with_stop_condition(condition),
                FloatOutBoyStopCause::FlywheelFootpad => stopped,
            }
        }
        FloatOutBoyStateTransition::Engage => ride
            .with_run_state(FloatOutBoyRunState::Running)
            .with_setpoint_adjustment(FloatOutBoySetpointAdjustment::Centering)
            .with_stop_condition(FloatOutBoyStopCondition::None),
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn pack_voltage_threshold(
    configured: Voltage,
    battery_cell_count: Option<BatteryCellCount>,
) -> Voltage {
    if configured.as_volts() < 10.0 {
        battery_cell_count.map_or(configured, |count| configured * count)
    } else {
        configured
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn seconds_to_ticks(seconds: VescSeconds) -> TickDuration {
    seconds.saturating_to_ticks()
}

pub(super) fn startup_ready_beep_count(warning_threshold: Voltage, battery_voltage: Voltage) -> u8 {
    let deficit = (warning_threshold - battery_voltage).as_volts();
    saturating_trunc_f32_to_u8(deficit).min(6).saturating_add(1)
}

fn refresh_ready_alert(
    state: &mut FloatOutBoyPackageState,
    system_time_ticks: SystemInstant,
) -> Option<(FloatOutBoyBeepReason, FloatOutBoyBeeperAlert)> {
    let mut alert = state
        .bms
        .take_ready_alert_reason(system_time_ticks, state.disengage_ticks)
        .map(|reason| (reason, FloatOutBoyBeeperAlert::Short(4)));

    // READY nags after 30 idle minutes, at most once per minute, and suppresses
    // the alert while pack voltage rises.
    if state.idle_ticks != state.last_idle_ticks {
        state.last_idle_ticks = state.idle_ticks;
        state.idle_voltage = vescpkg_rs::BatteryVoltage::default();
    }
    if system_time_ticks.wrapping_duration_since(state.idle_ticks)
        <= TickDuration::saturating_from_secs(1_800)
    {
        state.nag_ticks = system_time_ticks;
    } else if system_time_ticks.wrapping_duration_since(state.nag_ticks)
        > TickDuration::saturating_from_secs(60)
    {
        state.nag_ticks = system_time_ticks;
        let voltage = state.all_data_payloads.motor_battery_voltage();
        if voltage > state.idle_voltage {
            state.idle_voltage = voltage;
        } else if alert.is_none() {
            alert = Some((FloatOutBoyBeepReason::Idle, FloatOutBoyBeeperAlert::Long(2)));
        }
    }
    alert
}

struct ControlTick {
    ride_state: FloatOutBoyRideState,
    beep_reason: FloatOutBoyBeepReason,
    beeper_alert: Option<FloatOutBoyBeeperAlert>,
    startup_became_ready: bool,
    balance_pitch: Angle,
    imu_pitch: Angle,
    imu_roll: Angle,
    motor_erpm: Rpm,
    footpad: FloatOutBoyFootpadState,
}

/// Only a settled tick can be used to evaluate engagement.
struct SettledControlTick<'a> {
    phase: &'a ControlTick,
    now: SystemInstant,
}

impl ControlTick {
    fn settled(
        &self,
        state: &FloatOutBoyPackageState,
        now: SystemInstant,
    ) -> Option<SettledControlTick<'_>> {
        state
            .imu_timeout
            .data_settled(now)
            .then_some(SettledControlTick { phase: self, now })
    }

    fn set_adjustment(&mut self, adjustment: FloatOutBoySetpointAdjustment) {
        self.ride_state = self.ride_state.with_setpoint_adjustment(adjustment);
    }
}

fn debounce_fault(
    active: bool,
    timer: &mut SystemInstant,
    delay: impl FnOnce() -> VescSeconds,
    now: SystemInstant,
) -> bool {
    if active {
        now.wrapping_duration_since(*timer) > seconds_to_ticks(delay())
    } else {
        *timer = now;
        false
    }
}

fn evaluate_can_engage_settled(
    state: &FloatOutBoyPackageState,
    settled: &SettledControlTick<'_>,
) -> bool {
    let phase = settled.phase;
    let system_time_ticks = settled.now;
    if phase.ride_state.charging() == FloatOutBoyChargingState::Charging {
        return false;
    }
    if phase.ride_state.mode() == FloatOutBoyMode::Flywheel {
        return true;
    }
    match phase.footpad {
        FloatOutBoyFootpadState::Both => true,
        FloatOutBoyFootpadState::None => false,
        FloatOutBoyFootpadState::Left | FloatOutBoyFootpadState::Right => {
            state.config.faults().dual_switch()
                || (state.config.startup().simplestart_enabled()
                    && (system_time_ticks.wrapping_duration_since(state.disengage_ticks)
                        > TickDuration::saturating_from_secs(2)
                        || system_time_ticks.wrapping_duration_since(state.engage_ticks)
                            <= TickDuration::saturating_from_secs(1)))
        }
    }
}

fn evaluate_upright_faults(
    state: &mut FloatOutBoyPackageState,
    system_time_ticks: SystemInstant,
    phase: &ControlTick,
    remote_setpoint_abs: Angle,
    can_engage: bool,
) -> Option<FloatOutBoyStateTransition> {
    let ride_state = phase.ride_state;
    let pitch = phase.imu_pitch;
    let pitch_abs = pitch.abs();
    let roll_abs = phase.imu_roll.abs();
    let motor_erpm = phase.motor_erpm;
    let motor_erpm_abs = motor_erpm.abs();
    let faults = state.config.faults();
    let flywheel = ride_state.mode() == FloatOutBoyMode::Flywheel;
    let half_erpm = faults.adc_half_erpm().rpm();

    let switch_open = phase.footpad.is_clear() && !flywheel;
    if switch_open {
        let elapsed = system_time_ticks.wrapping_duration_since(state.faults.switch);
        let switch_faults_disabled = faults.moving_faults_disabled()
            && motor_erpm > half_erpm * 2.0
            && roll_abs < MOVING_FAULT_ROLL;
        if !switch_faults_disabled
            && (elapsed > seconds_to_ticks(faults.switch_full_delay())
                || (motor_erpm_abs < half_erpm * 6.0
                    && elapsed > seconds_to_ticks(faults.switch_half_delay())))
        {
            return Some(FloatOutBoyStateTransition::fault(
                FloatOutBoyStopCondition::SwitchFull,
            ));
        }
        if faults.quickstop_enabled()
            && motor_erpm_abs < QUICK_STOP_ERPM
            && pitch_abs > QUICK_STOP_PITCH
            && remote_setpoint_abs < REMOTE_SETPOINT_FAULT_ANGLE
            && (pitch >= Angle::ZERO) == (motor_erpm >= Rpm::ZERO)
        {
            return Some(FloatOutBoyStateTransition::fault(
                FloatOutBoyStopCondition::Quickstop,
            ));
        }
    } else {
        state.faults.switch = system_time_ticks;
    }

    if ride_state.setpoint_adjustment() == FloatOutBoySetpointAdjustment::ReverseStop
        && let Some(stop_condition) = state
            .reverse_stop
            .check_fault(!phase.footpad.is_clear(), system_time_ticks)
    {
        return Some(FloatOutBoyStateTransition::fault(stop_condition));
    }

    if debounce_fault(
        !faults.dual_switch() && !can_engage && motor_erpm_abs < half_erpm,
        &mut state.faults.switch_half,
        || faults.switch_half_delay(),
        system_time_ticks,
    ) {
        return Some(FloatOutBoyStateTransition::fault(
            FloatOutBoyStopCondition::SwitchHalf,
        ));
    }

    // Check flywheel footpad abort ahead of roll faults so releasing the pad
    // after a simultaneous roll expiry still restores normal mode on READY.
    if flywheel && !phase.footpad.is_clear() {
        return Some(FloatOutBoyStateTransition::Stop(
            FloatOutBoyStopCause::FlywheelFootpad,
        ));
    }

    // Preserve Float Out Boy's immediate 100..135 deg upright roll stop even when
    // `roll_angle` is configured below 100 deg; C Refloat (`src/main.c:434-443`)
    // places this band check inside the `else` branch above.
    if debounce_fault(
        roll_abs > faults.roll_angle(),
        &mut state.faults.angle_roll,
        || faults.roll_delay(),
        system_time_ticks,
    ) || DarkRide::upright_roll_fault(faults.darkride_enabled(), roll_abs)
    {
        return Some(FloatOutBoyStateTransition::fault(
            FloatOutBoyStopCondition::Roll,
        ));
    }

    None
}

fn evaluate_running_faults(
    state: &mut FloatOutBoyPackageState,
    system_time_ticks: SystemInstant,
    phase: &ControlTick,
) -> FloatOutBoyStateTransition {
    let ride_state = phase.ride_state;
    let pitch_abs = phase.imu_pitch.abs();
    let motor_erpm = phase.motor_erpm;
    let remote_setpoint_abs = state.all_data_payloads.setpoints().remote().abs();
    let can_engage = phase
        .settled(state, system_time_ticks)
        .is_some_and(|tick| evaluate_can_engage_settled(state, &tick));
    if ride_state.darkride().is_active() {
        // Restart the upright half-switch timer while darkride is active so
        // returning upright does not trip a stale immediate half-switch stop
        // (C Refloat `src/main.c:331-362` leaves `fault_switch_half_timer` untouched).
        state.faults.switch_half = system_time_ticks;
        if let Some(stop_condition) = state.darkride.evaluate_active_fault(
            motor_erpm,
            ride_state.wheelslip(),
            can_engage,
            system_time_ticks,
            &mut state.faults.switch,
            &mut state.faults.angle_roll,
        ) {
            return FloatOutBoyStateTransition::fault(stop_condition);
        }
    } else if let Some(outcome) = evaluate_upright_faults(
        state,
        system_time_ticks,
        phase,
        remote_setpoint_abs,
        can_engage,
    ) {
        return outcome;
    }

    let faults = state.config.faults();
    if debounce_fault(
        pitch_abs > faults.pitch_angle() && remote_setpoint_abs < REMOTE_SETPOINT_FAULT_ANGLE,
        &mut state.faults.angle_pitch,
        || faults.pitch_delay(),
        system_time_ticks,
    ) {
        return FloatOutBoyStateTransition::fault(FloatOutBoyStopCondition::Pitch);
    }

    FloatOutBoyStateTransition::ContinueRunning
}

const DIRTY_LANDING_PITCH_MARGIN_DEGREES: f32 = 10.0;

fn startup_ready_beep(
    state: &FloatOutBoyPackageState,
) -> (Option<FloatOutBoyBeepReason>, FloatOutBoyBeeperAlert) {
    let warning_threshold = pack_voltage_threshold(
        state.config.low_voltage_threshold(),
        state.motor_config.battery_cell_count,
    ) + Voltage::from_volts(5.0);
    let battery_voltage = state.all_data_payloads.motor_battery_voltage().voltage();
    let reason = (battery_voltage < warning_threshold).then_some(FloatOutBoyBeepReason::LowBattery);
    let alert =
        FloatOutBoyBeeperAlert::Long(startup_ready_beep_count(warning_threshold, battery_voltage));
    (reason, alert)
}

fn evaluate_ready_engagement(
    state: &FloatOutBoyPackageState,
    settled: &SettledControlTick<'_>,
) -> bool {
    let phase = settled.phase;
    let system_time_ticks = settled.now;
    let ride_state = phase.ride_state;
    let roll_abs = phase.imu_roll.abs();
    let startup = state.config.startup();
    let mut pitch_tolerance = startup.pitch_tolerance();
    if ride_state.mode() != FloatOutBoyMode::Flywheel
        && startup.dirty_landings_enabled()
        && state
            .faults
            .dirty_landing_window_open(system_time_ticks, ride_state.stop_condition())
    {
        pitch_tolerance += Angle::from_degrees(DIRTY_LANDING_PITCH_MARGIN_DEGREES);
    }
    let roll_tolerance = startup.roll_tolerance();
    let balance_pitch_abs = phase.balance_pitch.abs();
    let can_engage = evaluate_can_engage_settled(state, settled);
    if can_engage && balance_pitch_abs < pitch_tolerance && roll_abs < roll_tolerance {
        return true;
    }
    if DarkRide::ready_angles_allow_engagement(
        ride_state,
        balance_pitch_abs,
        pitch_tolerance,
        roll_abs,
        roll_tolerance,
        state.disengage_ticks,
        system_time_ticks,
    ) {
        return true;
    }
    let motor_erpm = phase.motor_erpm;
    can_engage
        && startup.pushstart_enabled()
        && motor_erpm.abs() > PUSH_START_ERPM_MIN
        && balance_pitch_abs < PUSH_START_ANGLE
        && roll_abs < PUSH_START_ANGLE
        && !ReverseStop::blocks_push_start(state.config.faults().reversestop_enabled(), motor_erpm)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct ImuRuntimeSnapshot {
    pub(super) is_ready: bool,
    pub(super) pitch: Angle,
    pub(super) roll: Angle,
    pub(super) yaw: Angle,
}

impl ImuRuntimeSnapshot {
    pub(in crate::package) fn sample(imu: &impl Imu, run_state: FloatOutBoyRunState) -> Self {
        let is_ready = run_state == FloatOutBoyRunState::Startup && imu.is_ready();
        let attitude = imu.rpy();
        Self {
            is_ready,
            pitch: attitude.pitch(),
            roll: attitude.roll(),
            yaw: attitude.yaw(),
        }
    }
}

fn footpad_warning(state: &FloatOutBoyPackageState, tick: &ControlTick) -> bool {
    if tick.ride_state.run_state() != FloatOutBoyRunState::Running
        || tick.ride_state.mode() == FloatOutBoyMode::Flywheel
        || !tick.footpad.is_clear()
    {
        return false;
    }
    let warning_erpm = if state.config.foot_beep_enabled() {
        Rpm::from_revolutions_per_minute(2_000.0)
    } else {
        Rpm::from_revolutions_per_minute(100_000.0)
    };
    tick.motor_erpm.abs() > warning_erpm
}

fn prepare_tick(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    system_time_ticks: SystemInstant,
    elapsed: VescSeconds,
) -> ControlTick {
    let mut ride_state = state.all_data_payloads.ride_state();
    let startup_became_ready =
        ride_state.run_state() == FloatOutBoyRunState::Startup && imu.is_ready;
    let mut beep_reason = state.all_data_payloads.beep_reason();
    let mut beeper_alert = None;
    if startup_became_ready {
        ride_state = ride_state.with_run_state(FloatOutBoyRunState::Ready);
        let (startup_reason, startup_alert) = startup_ready_beep(state);
        beep_reason = startup_reason.unwrap_or(beep_reason);
        beeper_alert = Some(startup_alert);
    } else if ride_state.run_state() == FloatOutBoyRunState::Running {
        state.refresh_running_epochs(system_time_ticks);
    }

    let attitude = state.flywheel.offsets().select_control_attitude(
        ride_state.mode(),
        imu.pitch,
        imu.roll,
        || state.all_data_payloads.balance_pitch,
    );
    state.ride_modifiers.aggregate_yaw(imu.yaw, elapsed);
    let (ride_state, darkride_alert) = state.darkride.refresh_state(
        ride_state,
        state.config.faults().darkride_enabled(),
        attitude.roll.abs(),
        state.disengage_ticks,
        system_time_ticks,
    );

    ControlTick {
        ride_state,
        beep_reason,
        beeper_alert: darkride_alert.or(beeper_alert),
        startup_became_ready,
        balance_pitch: attitude.balance_pitch,
        imu_pitch: attitude.pitch,
        imu_roll: attitude.roll,
        motor_erpm: state.all_data_payloads.electrical_speed().rpm(),
        footpad: state.all_data_payloads.footpad().state(),
    }
}

fn decide_transition(
    state: &mut FloatOutBoyPackageState,
    telemetry: &MotorRuntimeSnapshot,
    phase: &ControlTick,
    system_time_ticks: SystemInstant,
    elapsed: VescSeconds,
) -> FloatOutBoyStateTransition {
    let ride_state = phase.ride_state;
    match ride_state.run_state() {
        FloatOutBoyRunState::Running => {
            if ride_state.setpoint_adjustment() != FloatOutBoySetpointAdjustment::Centering {
                state.reverse_stop.update(
                    telemetry.signed_trip_distance.distance(),
                    phase.motor_erpm,
                    state.runtime_board_setpoint,
                    system_time_ticks,
                    state.config.faults().reversestop_enabled(),
                    elapsed,
                );
            }
            evaluate_running_faults(state, system_time_ticks, phase)
        }
        FloatOutBoyRunState::Ready => {
            if ride_state.mode() == FloatOutBoyMode::Flywheel
                && state.flywheel.should_stop(!phase.footpad.is_clear())
            {
                state.prepare_flywheel_restore();
                FloatOutBoyStateTransition::RestoreFlywheel
            } else if !phase.startup_became_ready
                && phase
                    .settled(state, system_time_ticks)
                    .is_some_and(|tick| evaluate_ready_engagement(state, &tick))
            {
                FloatOutBoyStateTransition::Engage
            } else {
                FloatOutBoyStateTransition::Hold
            }
        }
        FloatOutBoyRunState::Disabled | FloatOutBoyRunState::Startup => {
            FloatOutBoyStateTransition::Hold
        }
    }
}

fn directional_angle(angle: Angle, positive: bool) -> Angle {
    if positive { angle } else { -angle }
}

#[derive(Clone, Copy)]
struct VoltageStatus {
    high_voltage_threshold: Voltage,
    battery_voltage: Voltage,
    bms_faults: BmsFaults,
}

fn exceeds_low_voltage_sag_ratio(voltage_delta: Voltage, motor_current: Current) -> bool {
    // Preserve upstream C operation order (`(v_diff * 20.0f / current) > 1.0f`)
    // rather than multiplying current by inexact `0.05_f32` ohms.
    voltage_delta.as_volts() * 20.0 / motor_current.as_amps() > 1.0
}

struct ProtectiveSetpoint {
    adjustment: FloatOutBoySetpointAdjustment,
    target: Angle,
    reason: FloatOutBoyBeepReason,
    alert: Option<FloatOutBoyBeeperAlert>,
}

impl ProtectiveSetpoint {
    fn alert(
        reason: FloatOutBoyBeepReason,
        alert: FloatOutBoyBeeperAlert,
        (adjustment, target): (FloatOutBoySetpointAdjustment, Angle),
    ) -> Self {
        Self {
            adjustment,
            target,
            reason,
            alert: Some(alert),
        }
    }

    fn apply(self, phase: &mut ControlTick) -> Angle {
        phase.set_adjustment(self.adjustment);
        phase.beep_reason = self.reason;
        phase.beeper_alert = self.alert;
        self.target
    }
}

fn temperature_protection(
    state: &FloatOutBoyPackageState,
    telemetry: &MotorRuntimeSnapshot,
    bms_faults: BmsFaults,
) -> Option<(FloatOutBoyBeepReason, bool)> {
    use FloatOutBoyBeepReason as Reason;
    let warning_margin = Temperature::from_degrees_celsius(3.0);
    let tiltback_margin = Temperature::from_degrees_celsius(1.0);
    let mosfet_warn = state
        .motor_config
        .mosfet_temperature_limit_start
        .temperature()
        - warning_margin;
    let motor_warn = state
        .motor_config
        .motor_temperature_limit_start
        .temperature()
        - warning_margin;
    let mosfet_temp = telemetry.mosfet_temperature.temperature();
    let motor_temp = telemetry.motor_temperature.temperature();

    if mosfet_temp > mosfet_warn {
        Some((Reason::TempFet, mosfet_temp > mosfet_warn + tiltback_margin))
    } else if motor_temp > motor_warn {
        Some((Reason::TempMotor, motor_temp > motor_warn + tiltback_margin))
    } else if bms_faults.contains(BmsFaults::CELL_OVER_TEMPERATURE) {
        Some((Reason::TempCellOver, true))
    } else if bms_faults.contains(BmsFaults::CELL_UNDER_TEMPERATURE) {
        Some((Reason::TempCellUnder, true))
    } else if bms_faults.contains(BmsFaults::BMS_OVER_TEMPERATURE) {
        Some((Reason::BmsTempOver, true))
    } else {
        None
    }
}

fn low_voltage_protection(
    state: &FloatOutBoyPackageState,
    voltage: VoltageStatus,
    phase: &ControlTick,
) -> Option<ProtectiveSetpoint> {
    use FloatOutBoyBeepReason as Reason;
    use FloatOutBoySetpointAdjustment as Adjustment;

    let cell_low = voltage.bms_faults.contains(BmsFaults::CELL_UNDER_VOLTAGE);
    let threshold = pack_voltage_threshold(
        state.config.low_voltage_threshold(),
        state.motor_config.battery_cell_count,
    );
    (cell_low || voltage.battery_voltage < threshold).then(|| {
        let delta = threshold - voltage.battery_voltage;
        let current = state
            .all_data_payloads
            .directional_motor_current()
            .current()
            .abs();
        let tiltback = cell_low
            || delta > Voltage::from_volts(2.0)
            || current < Current::from_amps(5.0)
            || exceeds_low_voltage_sag_ratio(delta, current);
        let reason = if cell_low {
            Reason::CellLowVoltage
        } else {
            Reason::LowVoltage
        };
        // Sag warnings unwind the board angle. Heat and high voltage hold it.
        let response = if tiltback {
            (
                Adjustment::PushbackLowVoltage,
                directional_angle(
                    state.config.low_voltage_pushback_angle(),
                    phase.motor_erpm.is_positive(),
                ),
            )
        } else {
            (Adjustment::None, Angle::ZERO)
        };
        ProtectiveSetpoint::alert(reason, FloatOutBoyBeeperAlert::Short(3), response)
    })
}

fn protective_setpoint(
    state: &FloatOutBoyPackageState,
    telemetry: &MotorRuntimeSnapshot,
    phase: &ControlTick,
    now: SystemInstant,
    voltage: VoltageStatus,
) -> ProtectiveSetpoint {
    use FloatOutBoyBeepReason as Reason;
    use FloatOutBoyBeeperAlert as Alert;
    use FloatOutBoySetpointAdjustment as Adjustment;
    let duty = state.all_data_payloads.duty_cycle().ratio().as_ratio();
    let VoltageStatus {
        bms_faults,
        battery_voltage,
        high_voltage_threshold,
    } = voltage;
    let directed = |angle| directional_angle(angle, phase.motor_erpm.is_positive());
    let previous = phase.ride_state.setpoint_adjustment();
    let clear = ProtectiveSetpoint {
        adjustment: if crate::protocol::is_pushback(previous) {
            Adjustment::None
        } else {
            previous
        },
        target: Angle::ZERO,
        reason: phase.beep_reason,
        alert: phase.beeper_alert,
    };
    if duty > state.runtime_duty_pushback_threshold().as_ratio() {
        return ProtectiveSetpoint {
            adjustment: if phase.ride_state.mode() == FloatOutBoyMode::Flywheel {
                previous
            } else {
                Adjustment::PushbackDuty
            },
            target: directed(state.runtime_duty_pushback_angle()),
            ..clear
        };
    }

    let above_min_duty = duty > 0.05;
    let cell_high = bms_faults.contains(BmsFaults::CELL_OVER_VOLTAGE);
    if above_min_duty && (cell_high || battery_voltage > high_voltage_threshold) {
        let tiltback = cell_high
            || now.wrapping_duration_since(state.high_voltage_ticks)
                > TickDuration::saturating_from_millis(500)
            || battery_voltage > high_voltage_threshold + Voltage::from_volts(1.0);
        let reason = if cell_high {
            Reason::CellHighVoltage
        } else {
            Reason::HighVoltage
        };
        let response = if tiltback {
            (
                Adjustment::PushbackHighVoltage,
                directed(state.config.high_voltage_pushback_angle()),
            )
        } else {
            (Adjustment::None, state.runtime_board_setpoint)
        };
        return ProtectiveSetpoint::alert(reason, Alert::Short(3), response);
    }
    if bms_faults.contains(BmsFaults::CONNECTION) {
        return ProtectiveSetpoint::alert(
            Reason::BmsConnection,
            Alert::Long(3),
            (
                Adjustment::PushbackError,
                directed(state.config.high_voltage_pushback_angle()),
            ),
        );
    }
    if let Some((reason, tiltback)) = temperature_protection(state, telemetry, bms_faults) {
        let response = if tiltback {
            (
                Adjustment::PushbackTemperature,
                directed(state.config.low_voltage_pushback_angle()),
            )
        } else {
            (Adjustment::None, state.runtime_board_setpoint)
        };
        return ProtectiveSetpoint::alert(reason, Alert::Long(3), response);
    }
    if above_min_duty && let Some(low) = low_voltage_protection(state, voltage, phase) {
        return low;
    }
    let speed = state.all_data_payloads.vehicle_speed().speed();
    let speed_threshold = state.config.speed_pushback_threshold();
    if speed_threshold.is_positive() && speed.abs() > speed_threshold {
        ProtectiveSetpoint {
            adjustment: Adjustment::PushbackSpeed,
            target: directional_angle(state.runtime_duty_pushback_angle(), speed.is_positive()),
            reason: Reason::Speed,
            ..clear
        }
    } else {
        clear
    }
}

fn adjustment_step(
    state: &FloatOutBoyPackageState,
    adjustment: FloatOutBoySetpointAdjustment,
    elapsed: VescSeconds,
) -> Angle {
    use FloatOutBoySetpointAdjustment as Adjustment;
    let speed = match adjustment {
        Adjustment::None => return state.runtime_tiltback_return_step_elapsed(elapsed),
        Adjustment::PushbackSpeed | Adjustment::PushbackDuty => {
            return state.runtime_duty_pushback_step_elapsed(elapsed);
        }
        Adjustment::ReverseStop => return Angle::from_degrees(100.0 * elapsed.as_seconds()),
        Adjustment::Centering => state.config.startup().startup_speed(),
        Adjustment::PushbackHighVoltage
        | Adjustment::PushbackTemperature
        | Adjustment::PushbackError => state.config.high_voltage_pushback_speed(),
        Adjustment::PushbackLowVoltage => state.config.low_voltage_pushback_speed(),
    };
    vesc_units::numeric::angle_step(speed, elapsed)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TractionStep {
    /// Traction loss was detected or active slip was updated (including on the clearing tick).
    Handled,
    /// Slip was neither detected nor active; caller may evaluate protective setpoints.
    Inactive,
}

fn step_traction_control(
    state: &mut FloatOutBoyPackageState,
    phase: &mut ControlTick,
    acceleration: RpmPerSecond,
    above_duty_limit: bool,
    now: SystemInstant,
) -> TractionStep {
    let accel_abs = acceleration.abs();
    let detected = phase.ride_state.mode() != FloatOutBoyMode::Flywheel
        && accel_abs > TRACTION_ACCEL_DETECT
        && acceleration.is_negative() == phase.motor_erpm.is_negative()
        && state.all_data_payloads.duty_cycle().ratio() > TRACTION_DUTY
        && phase.motor_erpm.abs() > TRACTION_ERPM;
    if detected {
        phase.ride_state = phase
            .ride_state
            .with_wheelslip(FloatOutBoyWheelSlipState::Detected)
            .with_setpoint_adjustment(FloatOutBoySetpointAdjustment::None);
        state.wheelslip_ticks = now;
        if phase.ride_state.darkride().is_active() {
            state.traction_control = true;
        }
        return TractionStep::Handled;
    }
    match phase.ride_state.wheelslip() {
        FloatOutBoyWheelSlipState::Detected => {
            if accel_abs < TRACTION_ACCEL_CLEAR {
                state.traction_control = false;
            }
            if above_duty_limit {
                state.wheelslip_ticks = now;
            } else if now.wrapping_duration_since(state.wheelslip_ticks) > TRACTION_CLEAR_DELAY
                && state.motor_duty_raw < TRACTION_RAW_DUTY_CLEAR
            {
                state.traction_control = false;
                phase.ride_state = phase
                    .ride_state
                    .with_wheelslip(FloatOutBoyWheelSlipState::None);
            }
            TractionStep::Handled
        }
        FloatOutBoyWheelSlipState::None => TractionStep::Inactive,
    }
}

fn select_running_board_target(
    state: &mut FloatOutBoyPackageState,
    telemetry: &MotorRuntimeSnapshot,
    system_time_ticks: SystemInstant,
    phase: &mut ControlTick,
    acceleration: RpmPerSecond,
    above_duty_limit: bool,
    voltage: VoltageStatus,
) -> Angle {
    let darkride = phase.ride_state.darkride();
    // Warning-only and slip paths hold the current angle. Continuing toward a
    // previous fault's target could add tilt after its trigger has cleared.
    let mut target = state.runtime_board_setpoint;
    match phase.ride_state.setpoint_adjustment() {
        FloatOutBoySetpointAdjustment::Centering => {
            if state.runtime_board_setpoint.is_zero() {
                phase.set_adjustment(FloatOutBoySetpointAdjustment::None);
            }
            target = Angle::ZERO;
        }
        FloatOutBoySetpointAdjustment::ReverseStop => {
            if state.reverse_stop.active() {
                target = state.reverse_stop.setpoint();
            } else {
                phase.set_adjustment(FloatOutBoySetpointAdjustment::None);
            }
        }
        FloatOutBoySetpointAdjustment::None
        | FloatOutBoySetpointAdjustment::PushbackSpeed
        | FloatOutBoySetpointAdjustment::PushbackDuty
        | FloatOutBoySetpointAdjustment::PushbackError
        | FloatOutBoySetpointAdjustment::PushbackHighVoltage
        | FloatOutBoySetpointAdjustment::PushbackLowVoltage
        | FloatOutBoySetpointAdjustment::PushbackTemperature => {
            if !darkride.is_active()
                && state
                    .reverse_stop
                    .should_enter(state.config.faults().reversestop_enabled())
            {
                target = state.reverse_stop.setpoint();
                phase.set_adjustment(FloatOutBoySetpointAdjustment::ReverseStop);
            } else if step_traction_control(
                state,
                phase,
                acceleration,
                above_duty_limit,
                system_time_ticks,
            ) == TractionStep::Inactive
            {
                target = protective_setpoint(state, telemetry, phase, system_time_ticks, voltage)
                    .apply(phase);
            }
        }
    }
    if phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected && above_duty_limit {
        Angle::ZERO
    } else {
        target
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn advance_running_control(
    state: &mut FloatOutBoyPackageState,
    telemetry: &MotorRuntimeSnapshot,
    system_time_ticks: SystemInstant,
    phase: &mut ControlTick,
    elapsed: VescSeconds,
) {
    let acceleration = state.motor_kinematics.motion.average();
    let voltage = VoltageStatus {
        high_voltage_threshold: pack_voltage_threshold(
            state.config.high_voltage_threshold(),
            state.motor_config.battery_cell_count,
        ),
        battery_voltage: state.all_data_payloads.motor_battery_voltage().voltage(),
        bms_faults: state.bms.faults(),
    };
    if voltage.battery_voltage < voltage.high_voltage_threshold
        && !voltage.bms_faults.contains(BmsFaults::CELL_OVER_VOLTAGE)
    {
        state.high_voltage_ticks = system_time_ticks;
    }
    let above_duty_limit = state.all_data_payloads.duty_cycle().magnitude()
        > state.motor_config.duty_max_with_margin.ratio();
    let darkride = phase.ride_state.darkride();
    let target = select_running_board_target(
        state,
        telemetry,
        system_time_ticks,
        phase,
        acceleration,
        above_duty_limit,
        voltage,
    );
    let step = adjustment_step(state, phase.ride_state.setpoint_adjustment(), elapsed);
    let board_setpoint =
        vesc_units::numeric::slew_toward(state.runtime_board_setpoint, target, step);
    state.runtime_board_setpoint = board_setpoint;
    let remote_setpoint = state.remote_control.update_input_tilt_elapsed(
        darkride.apply_sign(state.config.input_tilt_angle_limit()),
        elapsed,
    );
    if darkride.is_active() {
        state.ride_modifiers.frozen_setpoints_into(
            board_setpoint,
            remote_setpoint,
            &mut state.all_data_payloads.setpoints,
        );
    } else {
        let filtered_torque = state
            .motor_torque_constant()
            .torque_from_current(state.all_data_payloads.filtered_motor_current().current());
        state.ride_modifiers.advance_elapsed_into(
            &state.config,
            &RideModifierInput {
                base_setpoint: board_setpoint,
                remote_setpoint,
                balance_pitch: phase.balance_pitch,
                motor_erpm: phase.motor_erpm,
                filtered_torque,
                motor_current: state.all_data_payloads.motor_current(),
                acceleration,
                wheelslip: phase.ride_state.wheelslip(),
            },
            elapsed,
            &mut state.all_data_payloads.setpoints,
        );
    }
}

/// Float Out Boy runtime refresh of IMU-derived state and control-loop faults.
///
/// C map: upstream `check_faults`, READY engage, startup reset, and traction
/// handling live in `third_party/float-out-boy/src/main.c:263-509`,
/// `third_party/float-out-boy/src/main.c:551-574`, `third_party/float-out-boy/src/main.c:760-775`,
/// `third_party/float-out-boy/src/main.c:833-838`, and `third_party/float-out-boy/src/main.c:957-1067`.
#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn refresh(
    state: &mut FloatOutBoyPackageState,
    telemetry: &MotorRuntimeSnapshot,
    imu: &ImuRuntimeSnapshot,
    system_time_ticks: SystemInstant,
    elapsed: VescSeconds,
) -> (
    Option<super::RestoreKind>,
    Option<super::DataRecorderTrigger>,
) {
    let mut phase = prepare_tick(state, imu, system_time_ticks, elapsed);
    let mut continuous_beep = footpad_warning(state, &phase);
    if continuous_beep {
        phase.beep_reason = FloatOutBoyBeepReason::Sensors;
    }
    let decision = decide_transition(state, telemetry, &phase, system_time_ticks, elapsed);
    // This tick runs the control or alert branch for the state it started in.
    let ride_state = phase.ride_state;
    let run_state = ride_state.run_state();
    let darkride_active = ride_state.darkride().is_active();
    let recorder_trigger = match decision {
        FloatOutBoyStateTransition::Stop(cause) => {
            Some(state.record_fault_stop(system_time_ticks, cause, darkride_active))
        }
        FloatOutBoyStateTransition::Engage => Some(state.record_engage(system_time_ticks)),
        FloatOutBoyStateTransition::ContinueRunning => {
            state
                .darkride
                .note_running_tick(ride_state.darkride(), system_time_ticks);
            None
        }
        FloatOutBoyStateTransition::Hold | FloatOutBoyStateTransition::RestoreFlywheel => None,
    };
    phase.ride_state = apply_float_out_boy_transition(ride_state, decision);

    if phase.startup_became_ready || decision == FloatOutBoyStateTransition::Engage {
        // Upstream `reset_runtime_vars` clears control-loop history and seeds only
        // the board setpoint from the current balance pitch.
        state.reset_balance_loop();
        state
            .reverse_stop
            .reset(telemetry.signed_trip_distance.distance());
        state.motor_kinematics.motion.reset_acceleration();
        state.motor_current_filter.reset();
        state.traction_control = false;
        state.remote_control.reset_runtime_vars();
        state.ride_modifiers.reset();
        let balance_pitch = phase.balance_pitch;
        state.runtime_board_setpoint = balance_pitch;
        state.all_data_payloads.setpoints =
            super::FloatOutBoyRealtimeRuntimeSetpoints::default().with_board(balance_pitch);
        state.all_data_payloads.duty_cycle = super::DutyCycle::default();
    } else if decision == FloatOutBoyStateTransition::ContinueRunning {
        advance_running_control(state, telemetry, system_time_ticks, &mut phase, elapsed);
        if phase.ride_state.mode() != FloatOutBoyMode::Flywheel
            && phase.ride_state.setpoint_adjustment() == FloatOutBoySetpointAdjustment::PushbackDuty
            && (state.config.duty_beep_enabled() || state.config.duty_pushback_angle().is_zero())
        {
            continuous_beep = true;
            phase.beep_reason = FloatOutBoyBeepReason::Duty;
        }
    }

    if continuous_beep {
        state.beeper.on(true);
    } else if decision != FloatOutBoyStateTransition::RestoreFlywheel {
        state.beeper.off(false);
    }

    if run_state == FloatOutBoyRunState::Ready
        && !phase.startup_became_ready
        && decision != FloatOutBoyStateTransition::RestoreFlywheel
        && let Some((reason, alert)) = refresh_ready_alert(state, system_time_ticks)
    {
        phase.beep_reason = reason;
        phase.beeper_alert = Some(alert);
    }

    if let Some(alert) = phase.beeper_alert {
        state.beeper.alert(alert);
    }

    // C publishes the just-refreshed `imu.balance_pitch` through app-data;
    // normal mode comes from the balance filter at `third_party/float-out-boy/src/imu.c:35-41`,
    // while FLYWHEEL mirrors raw pitch at `third_party/float-out-boy/src/imu.c:56-58`.
    let beep_reason = state.resolve_alert_beep_reason(phase.beep_reason);
    let ride = &mut state.all_data_payloads;
    ride.balance_pitch = phase.balance_pitch;
    ride.roll = phase.imu_roll;
    ride.pitch = phase.imu_pitch;
    ride.ride_state = phase.ride_state;
    ride.beep_reason = beep_reason;
    if matches!(decision, FloatOutBoyStateTransition::Stop(_)) {
        super::config_storage::refresh_disabled_state(state);
    }
    (
        (decision == FloatOutBoyStateTransition::RestoreFlywheel)
            .then_some(super::RestoreKind::Flywheel),
        recorder_trigger,
    )
}

#[cfg(test)]
#[path = "transition/tests.rs"]
mod transition_unit_tests;

#[cfg(test)]
mod tests {
    use super::exceeds_low_voltage_sag_ratio;
    use vescpkg_rs::{Current, Voltage};

    #[test]
    fn refloat_adjustment_rates_scale_with_time_and_select_the_right_setting() {
        use super::{FloatOutBoyPackageState, FloatOutBoySetpointAdjustment as Adjustment};
        use crate::config::FloatOutBoyConfigImage as Field;
        use vescpkg_rs::{AngularVelocity, VescSeconds};
        let mut state = FloatOutBoyPackageState::default();
        state.config.edit_via_wire(|editor| {
            assert!(editor.set(
                Field::HIGH_VOLTAGE_PUSHBACK_SPEED_FIELD,
                AngularVelocity::from_degrees_per_second(2.5)
            ));
            assert!(editor.set(
                Field::LOW_VOLTAGE_PUSHBACK_SPEED_FIELD,
                AngularVelocity::from_degrees_per_second(4.0)
            ));
        });
        for (mode, speed) in [
            (Adjustment::PushbackHighVoltage, 2.5),
            (Adjustment::PushbackLowVoltage, 4.0),
            (Adjustment::PushbackTemperature, 2.5),
            (Adjustment::PushbackError, 2.5),
            (Adjustment::ReverseStop, 100.0),
        ] {
            for hz in [250.0_f32, 500.0, 720.0, 1000.0] {
                let dt = VescSeconds::from_seconds(hz.recip());
                let step = super::adjustment_step(&state, mode, dt);
                assert!((step.as_degrees() * hz - speed).abs() < 1e-5);
            }
        }
    }

    #[test]
    fn low_voltage_sag_ratio_preserves_f32_division_rounding_at_threshold() {
        let current = Current::from_amps(37.705_772);
        assert!(!exceeds_low_voltage_sag_ratio(
            Voltage::from_volts(1.885_288_7),
            current
        ));
        assert!(exceeds_low_voltage_sag_ratio(
            Voltage::from_volts(1.885_289),
            current
        ));
    }
}
