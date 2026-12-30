use super::darkride::DarkRide;
use super::motor_runtime::MotorRuntimeSnapshot;
use super::reverse_stop::ReverseStop;
use super::{
    Angle, Current, FloatOutBoyBeeperAlert, FloatOutBoyChargingState, FloatOutBoyFootpadState,
    FloatOutBoyMode, FloatOutBoyPackageState, FloatOutBoyRunState, FloatOutBoySetpointAdjustment,
    FloatOutBoyStopCondition, FloatOutBoyWheelSlipState, Imu, MainLoopLocalState,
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
    None,
    RestoreFlywheel,
    Stop(FloatOutBoyStopCondition),
    FlywheelFootpadStop,
    Engage,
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
        FloatOutBoyStateTransition::None => ride,
        FloatOutBoyStateTransition::RestoreFlywheel => ride.with_mode(FloatOutBoyMode::Normal),
        FloatOutBoyStateTransition::Stop(condition) => ride
            .with_run_state(FloatOutBoyRunState::Ready)
            .with_stop_condition(condition)
            .with_wheelslip(FloatOutBoyWheelSlipState::None),
        FloatOutBoyStateTransition::FlywheelFootpadStop => ride
            .with_run_state(FloatOutBoyRunState::Ready)
            .with_wheelslip(FloatOutBoyWheelSlipState::None),
        FloatOutBoyStateTransition::Engage => ride
            .with_run_state(FloatOutBoyRunState::Running)
            .with_setpoint_adjustment(FloatOutBoySetpointAdjustment::Centering)
            .with_stop_condition(FloatOutBoyStopCondition::None),
    }
}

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

pub(super) fn startup_ready_beep_count(warning_threshold: Voltage, battery_voltage: Voltage) -> u8 {
    let deficit = (warning_threshold - battery_voltage).as_volts();
    saturating_trunc_f32_to_u8(deficit).min(6).saturating_add(1)
}

fn refresh_ready_alert(
    state: &mut FloatOutBoyPackageState,
    local: &mut MainLoopLocalState,
    system_time_ticks: SystemInstant,
) -> Option<(FloatOutBoyBeepReason, FloatOutBoyBeeperAlert)> {
    let mut alert = state
        .bms
        .take_ready_alert_reason(system_time_ticks, state.disengage_ticks)
        .map(|reason| (reason, FloatOutBoyBeeperAlert::Short(4)));

    // READY nags after 30 idle minutes, at most once per minute, and suppresses
    // the alert while pack voltage rises.
    if state.idle_ticks != local.last_idle_ticks {
        local.last_idle_ticks = state.idle_ticks;
        local.idle_voltage = vescpkg_rs::BatteryVoltage::default();
    }
    if system_time_ticks.wrapping_duration_since(state.idle_ticks)
        <= TickDuration::saturating_from_secs(1_800)
    {
        local.nag_ticks = system_time_ticks;
    } else if system_time_ticks.wrapping_duration_since(local.nag_ticks)
        > TickDuration::saturating_from_secs(60)
    {
        local.nag_ticks = system_time_ticks;
        let voltage = state.all_data_payloads.motor_battery_voltage();
        if voltage > local.idle_voltage {
            local.idle_voltage = voltage;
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

impl ControlTick {
    fn set_adjustment(&mut self, adjustment: FloatOutBoySetpointAdjustment) {
        self.ride_state = self.ride_state.with_setpoint_adjustment(adjustment);
    }
}

fn evaluate_can_engage(
    state: &FloatOutBoyPackageState,
    local: &MainLoopLocalState,
    phase: &ControlTick,
    system_time_ticks: SystemInstant,
) -> bool {
    if phase.ride_state.charging() == FloatOutBoyChargingState::Charging
        || !state.imu_timeout.data_settled(system_time_ticks)
    {
        return false;
    }
    if phase.ride_state.mode() == FloatOutBoyMode::Flywheel {
        return true;
    }
    match phase.footpad {
        FloatOutBoyFootpadState::Both => true,
        FloatOutBoyFootpadState::None => false,
        FloatOutBoyFootpadState::Left | FloatOutBoyFootpadState::Right => {
            state.serialized_config.faults().dual_switch()
                || (state.serialized_config.startup().simplestart_enabled()
                    && (system_time_ticks.wrapping_duration_since(state.disengage_ticks)
                        > TickDuration::saturating_from_secs(2)
                        || system_time_ticks.wrapping_duration_since(local.engage_ticks)
                            <= TickDuration::saturating_from_secs(1)))
        }
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn evaluate_upright_faults(
    state: &FloatOutBoyPackageState,
    local: &mut MainLoopLocalState,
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
    let faults = state.serialized_config.faults();
    let flywheel = ride_state.mode() == FloatOutBoyMode::Flywheel;
    let half_erpm = faults.adc_half_erpm().rpm();

    let switch_open = phase.footpad.is_clear() && !flywheel;
    if switch_open {
        let switch_faults_disabled = faults.moving_faults_disabled()
            && motor_erpm > half_erpm * 2.0
            && roll_abs < MOVING_FAULT_ROLL;
        if !switch_faults_disabled
            && (system_time_ticks.wrapping_duration_since(local.faults.switch)
                > faults.switch_full_delay().saturating_to_ticks()
                || (motor_erpm.abs() < half_erpm * 6.0
                    && system_time_ticks.wrapping_duration_since(local.faults.switch)
                        > faults.switch_half_delay().saturating_to_ticks()))
        {
            return Some(FloatOutBoyStateTransition::Stop(
                FloatOutBoyStopCondition::SwitchFull,
            ));
        }
    } else {
        local.faults.switch = system_time_ticks;
    }

    if switch_open
        && faults.quickstop_enabled()
        && motor_erpm.abs() < QUICK_STOP_ERPM
        && pitch_abs > QUICK_STOP_PITCH
        && remote_setpoint_abs < REMOTE_SETPOINT_FAULT_ANGLE
        && (pitch >= Angle::ZERO) == (motor_erpm >= Rpm::ZERO)
    {
        return Some(FloatOutBoyStateTransition::Stop(
            FloatOutBoyStopCondition::Quickstop,
        ));
    }

    if ride_state.setpoint_adjustment() == FloatOutBoySetpointAdjustment::ReverseStop
        && let Some(stop_condition) = local
            .reverse_stop
            .check_fault(!phase.footpad.is_clear(), system_time_ticks)
    {
        return Some(FloatOutBoyStateTransition::Stop(stop_condition));
    }

    if !faults.dual_switch() && !can_engage && motor_erpm.abs() < half_erpm {
        if system_time_ticks.wrapping_duration_since(local.faults.switch_half)
            > faults.switch_half_delay().saturating_to_ticks()
        {
            return Some(FloatOutBoyStateTransition::Stop(
                FloatOutBoyStopCondition::SwitchHalf,
            ));
        }
    } else {
        local.faults.switch_half = system_time_ticks;
    }

    // Check flywheel footpad abort ahead of roll faults so releasing the pad
    // after a simultaneous roll expiry still restores normal mode on READY.
    if flywheel && !phase.footpad.is_clear() {
        return Some(FloatOutBoyStateTransition::FlywheelFootpadStop);
    }

    if roll_abs > faults.roll_angle() {
        if system_time_ticks.wrapping_duration_since(local.faults.angle_roll)
            > faults.roll_delay().saturating_to_ticks()
        {
            return Some(FloatOutBoyStateTransition::Stop(
                FloatOutBoyStopCondition::Roll,
            ));
        }
    } else {
        local.faults.angle_roll = system_time_ticks;
    }
    // Preserve Float Out Boy's immediate 100..135 deg upright roll stop even when
    // `roll_angle` is configured below 100 deg; C Refloat (`src/main.c:434-443`)
    // places this band check inside the `else` branch above.
    if DarkRide::upright_roll_fault(faults.darkride_enabled(), roll_abs) {
        return Some(FloatOutBoyStateTransition::Stop(
            FloatOutBoyStopCondition::Roll,
        ));
    }

    None
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn evaluate_running_faults(
    state: &FloatOutBoyPackageState,
    local: &mut MainLoopLocalState,
    system_time_ticks: SystemInstant,
    phase: &ControlTick,
    can_engage: bool,
) -> FloatOutBoyStateTransition {
    let ride_state = phase.ride_state;
    let pitch_abs = phase.imu_pitch.abs();
    let motor_erpm = phase.motor_erpm;
    let remote_setpoint_abs = state.all_data_payloads.setpoints().remote().abs();
    if ride_state.darkride().is_active() {
        // Restart the upright half-switch timer while darkride is active so
        // returning upright does not trip a stale immediate half-switch stop
        // (C Refloat `src/main.c:331-362` leaves `fault_switch_half_timer` untouched).
        local.faults.switch_half = system_time_ticks;
        if let Some(stop_condition) = local.darkride.evaluate_active_fault(
            motor_erpm,
            ride_state.wheelslip(),
            can_engage,
            system_time_ticks,
            &mut local.faults.switch,
            &mut local.faults.angle_roll,
        ) {
            return FloatOutBoyStateTransition::Stop(stop_condition);
        }
    } else if let Some(outcome) = evaluate_upright_faults(
        state,
        local,
        system_time_ticks,
        phase,
        remote_setpoint_abs,
        can_engage,
    ) {
        return outcome;
    }

    let faults = state.serialized_config.faults();
    if pitch_abs > faults.pitch_angle() && remote_setpoint_abs < REMOTE_SETPOINT_FAULT_ANGLE {
        if system_time_ticks.wrapping_duration_since(local.faults.angle_pitch)
            > faults.pitch_delay().saturating_to_ticks()
        {
            return FloatOutBoyStateTransition::Stop(FloatOutBoyStopCondition::Pitch);
        }
    } else {
        local.faults.angle_pitch = system_time_ticks;
    }

    FloatOutBoyStateTransition::None
}

const DIRTY_LANDING_PITCH_MARGIN_DEGREES: u8 = 10;

fn startup_ready_beep(
    state: &FloatOutBoyPackageState,
) -> (Option<FloatOutBoyBeepReason>, FloatOutBoyBeeperAlert) {
    let warning_threshold = pack_voltage_threshold(
        state.serialized_config.low_voltage_threshold(),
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
    local: &MainLoopLocalState,
    phase: &ControlTick,
    system_time_ticks: SystemInstant,
) -> bool {
    let ride_state = phase.ride_state;
    let roll_abs = phase.imu_roll.abs();
    let motor_erpm = phase.motor_erpm;
    let faults = state.serialized_config.faults();
    let startup = state.serialized_config.startup();
    let dirty_landing_margin = ride_state.mode() != FloatOutBoyMode::Flywheel
        && startup.dirty_landings_enabled()
        && local
            .faults
            .dirty_landing_window_open(system_time_ticks, ride_state.stop_condition());
    let pitch_tolerance = startup.pitch_tolerance()
        + Angle::from_degrees(f32::from(
            u8::from(dirty_landing_margin).saturating_mul(DIRTY_LANDING_PITCH_MARGIN_DEGREES),
        ));
    let roll_tolerance = startup.roll_tolerance();
    let balance_pitch_abs = phase.balance_pitch.abs();
    let can_engage = evaluate_can_engage(state, local, phase, system_time_ticks);

    let ready_engage =
        can_engage && balance_pitch_abs < pitch_tolerance && roll_abs < roll_tolerance;
    let ready_darkride = DarkRide::can_engage_ready(
        ride_state,
        state.imu_timeout.data_settled(system_time_ticks),
        balance_pitch_abs,
        pitch_tolerance,
        roll_abs,
        roll_tolerance,
        state.disengage_ticks,
        system_time_ticks,
    );
    let ready_push_start = startup.pushstart_enabled()
        && motor_erpm.abs() > PUSH_START_ERPM_MIN
        && can_engage
        && balance_pitch_abs < PUSH_START_ANGLE
        && roll_abs < PUSH_START_ANGLE
        && !ReverseStop::blocks_push_start(faults.reversestop_enabled(), motor_erpm);
    ready_engage || ready_darkride || ready_push_start
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct ImuRuntimeSnapshot {
    pub(super) is_ready: bool,
    pub(super) pitch: Angle,
    pub(super) roll: Angle,
    pub(super) yaw: Angle,
}

impl ImuRuntimeSnapshot {
    pub(in crate::package) fn sample(imu: &impl Imu) -> Self {
        Self {
            is_ready: imu.is_ready(),
            pitch: imu.pitch(),
            roll: imu.roll(),
            yaw: imu.yaw(),
        }
    }
}

fn footpad_warning(state: &FloatOutBoyPackageState, tick: &ControlTick) -> bool {
    let warning_erpm = if state.serialized_config.foot_beep_enabled() {
        Rpm::from_revolutions_per_minute(2_000.0)
    } else {
        Rpm::from_revolutions_per_minute(100_000.0)
    };
    tick.ride_state.run_state() == FloatOutBoyRunState::Running
        && tick.ride_state.mode() != FloatOutBoyMode::Flywheel
        && tick.footpad.is_clear()
        && tick.motor_erpm.abs() > warning_erpm
}

fn prepare_tick(
    state: &mut FloatOutBoyPackageState,
    local: &mut MainLoopLocalState,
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

    let (imu_pitch, imu_roll, balance_pitch) =
        state.control_attitude(ride_state.mode(), imu.pitch, imu.roll);
    local.ride_modifiers.aggregate_yaw(imu.yaw, elapsed);
    let (ride_state, darkride_alert) = local.darkride.refresh_state(
        ride_state,
        state.serialized_config.faults().darkride_enabled(),
        imu_roll.abs(),
        state.disengage_ticks,
        system_time_ticks,
    );

    ControlTick {
        ride_state,
        beep_reason,
        beeper_alert: darkride_alert.or(beeper_alert),
        startup_became_ready,
        balance_pitch,
        imu_pitch,
        imu_roll,
        motor_erpm: state.all_data_payloads.electrical_speed().rpm(),
        footpad: state.all_data_payloads.footpad().state(),
    }
}

fn decide_transition(
    state: &mut FloatOutBoyPackageState,
    local: &mut MainLoopLocalState,
    telemetry: &MotorRuntimeSnapshot,
    phase: &ControlTick,
    system_time_ticks: SystemInstant,
    elapsed: VescSeconds,
) -> FloatOutBoyStateTransition {
    let ride_state = phase.ride_state;
    let run_state = ride_state.run_state();
    if run_state == FloatOutBoyRunState::Ready
        && ride_state.mode() == FloatOutBoyMode::Flywheel
        && state.flywheel.should_stop(!phase.footpad.is_clear())
    {
        state.prepare_flywheel_restore();
        return FloatOutBoyStateTransition::RestoreFlywheel;
    }
    if run_state == FloatOutBoyRunState::Running
        && ride_state.setpoint_adjustment() != FloatOutBoySetpointAdjustment::Centering
    {
        local.reverse_stop.update(
            telemetry.signed_trip_distance.distance(),
            phase.motor_erpm,
            local.runtime_board_setpoint,
            system_time_ticks,
            state.serialized_config.faults().reversestop_enabled(),
            elapsed,
        );
    }
    if run_state == FloatOutBoyRunState::Running {
        let can_engage = evaluate_can_engage(state, local, phase, system_time_ticks);
        evaluate_running_faults(state, local, system_time_ticks, phase, can_engage)
    } else if run_state == FloatOutBoyRunState::Ready
        && !phase.startup_became_ready
        && evaluate_ready_engagement(state, local, phase, system_time_ticks)
    {
        FloatOutBoyStateTransition::Engage
    } else {
        FloatOutBoyStateTransition::None
    }
}

fn directional_angle(angle: Angle, motor_erpm: Rpm) -> Angle {
    if motor_erpm.is_positive() {
        angle
    } else {
        -angle
    }
}

fn exceeds_low_voltage_sag_ratio(voltage_delta: Voltage, motor_current: Current) -> bool {
    // Preserve upstream C operation order (`(v_diff * 20.0f / current) > 1.0f`)
    // rather than multiplying current by inexact `0.05_f32` ohms.
    voltage_delta.as_volts() * 20.0 / motor_current.as_amps() > 1.0
}

fn apply_temperature_protection(
    state: &FloatOutBoyPackageState,
    telemetry: &MotorRuntimeSnapshot,
    bms_faults: BmsFaults,
    phase: &mut ControlTick,
    target: &mut Angle,
) -> bool {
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

    let (tiltback, reason) = if mosfet_temp > mosfet_warn + tiltback_margin {
        (true, FloatOutBoyBeepReason::TempFet)
    } else if mosfet_temp > mosfet_warn {
        (false, FloatOutBoyBeepReason::TempFet)
    } else if motor_temp > motor_warn + tiltback_margin {
        (true, FloatOutBoyBeepReason::TempMotor)
    } else if motor_temp > motor_warn {
        (false, FloatOutBoyBeepReason::TempMotor)
    } else if bms_faults.contains(BmsFaults::CELL_OVER_TEMPERATURE) {
        (true, FloatOutBoyBeepReason::TempCellOver)
    } else if bms_faults.contains(BmsFaults::CELL_UNDER_TEMPERATURE) {
        (true, FloatOutBoyBeepReason::TempCellUnder)
    } else if bms_faults.contains(BmsFaults::BMS_OVER_TEMPERATURE) {
        (true, FloatOutBoyBeepReason::BmsTempOver)
    } else {
        return false;
    };

    if tiltback {
        phase.set_adjustment(FloatOutBoySetpointAdjustment::PushbackTemperature);
        *target = directional_angle(
            state.serialized_config.low_voltage_pushback_angle(),
            phase.motor_erpm,
        );
    } else {
        phase.set_adjustment(FloatOutBoySetpointAdjustment::None);
    }
    phase.beep_reason = reason;
    phase.beeper_alert = Some(FloatOutBoyBeeperAlert::Long(3));
    true
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn apply_protective_setpoint(
    state: &FloatOutBoyPackageState,
    local: &MainLoopLocalState,
    telemetry: &MotorRuntimeSnapshot,
    phase: &mut ControlTick,
    system_time_ticks: SystemInstant,
    target: &mut Angle,
) {
    let high_voltage_threshold = pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    );
    let battery_voltage = state.all_data_payloads.motor_battery_voltage().voltage();
    let bms_faults = state.bms.faults();
    let duty = state.all_data_payloads.duty_cycle().ratio().as_ratio();
    let cell_high = bms_faults.contains(BmsFaults::CELL_OVER_VOLTAGE);
    let cell_low = bms_faults.contains(BmsFaults::CELL_UNDER_VOLTAGE);
    let low_voltage_threshold = pack_voltage_threshold(
        state.serialized_config.low_voltage_threshold(),
        state.motor_config.battery_cell_count,
    );
    let speed = state.all_data_payloads.vehicle_speed().speed();
    let speed_threshold = state.serialized_config.speed_pushback_threshold();

    if duty > state.runtime_duty_pushback_threshold().as_ratio() {
        *target = directional_angle(state.runtime_duty_pushback_angle(), phase.motor_erpm);
        match phase.ride_state.mode() {
            FloatOutBoyMode::Flywheel => {}
            FloatOutBoyMode::Normal | FloatOutBoyMode::Handtest => {
                phase.set_adjustment(FloatOutBoySetpointAdjustment::PushbackDuty);
            }
        }
    } else if duty > 0.05 && (cell_high || battery_voltage > high_voltage_threshold) {
        let tiltback = cell_high
            || system_time_ticks.wrapping_duration_since(local.high_voltage_ticks)
                > TickDuration::saturating_from_millis(500)
            || battery_voltage > high_voltage_threshold + Voltage::from_volts(1.0);
        phase.beep_reason = if cell_high {
            FloatOutBoyBeepReason::CellHighVoltage
        } else {
            FloatOutBoyBeepReason::HighVoltage
        };
        phase.beeper_alert = Some(FloatOutBoyBeeperAlert::Short(3));
        if tiltback {
            phase.set_adjustment(FloatOutBoySetpointAdjustment::PushbackHighVoltage);
            *target = directional_angle(
                state.serialized_config.high_voltage_pushback_angle(),
                phase.motor_erpm,
            );
        } else {
            phase.set_adjustment(FloatOutBoySetpointAdjustment::None);
        }
    } else if bms_faults.contains(BmsFaults::CONNECTION) {
        phase.set_adjustment(FloatOutBoySetpointAdjustment::PushbackError);
        *target = directional_angle(
            state.serialized_config.high_voltage_pushback_angle(),
            phase.motor_erpm,
        );
        phase.beep_reason = FloatOutBoyBeepReason::BmsConnection;
        phase.beeper_alert = Some(FloatOutBoyBeeperAlert::Long(3));
    } else if apply_temperature_protection(state, telemetry, bms_faults, phase, target) {
    } else if duty > 0.05 && (cell_low || battery_voltage < low_voltage_threshold) {
        let voltage_delta = low_voltage_threshold - battery_voltage;
        let motor_current = state
            .all_data_payloads
            .directional_motor_current()
            .current()
            .abs();
        let tiltback = voltage_delta > Voltage::from_volts(2.0)
            || motor_current < Current::from_amps(5.0)
            || exceeds_low_voltage_sag_ratio(voltage_delta, motor_current)
            || cell_low;
        if tiltback {
            phase.set_adjustment(FloatOutBoySetpointAdjustment::PushbackLowVoltage);
            *target = directional_angle(
                state.serialized_config.low_voltage_pushback_angle(),
                phase.motor_erpm,
            );
        } else {
            phase.set_adjustment(FloatOutBoySetpointAdjustment::None);
            *target = Angle::ZERO;
        }
        phase.beep_reason = if cell_low {
            FloatOutBoyBeepReason::CellLowVoltage
        } else {
            FloatOutBoyBeepReason::LowVoltage
        };
        phase.beeper_alert = Some(FloatOutBoyBeeperAlert::Short(3));
    } else if speed_threshold.is_positive() && speed.abs() > speed_threshold {
        phase.set_adjustment(FloatOutBoySetpointAdjustment::PushbackSpeed);
        *target = if speed.is_positive() {
            state.runtime_duty_pushback_angle()
        } else {
            -state.runtime_duty_pushback_angle()
        };
        phase.beep_reason = FloatOutBoyBeepReason::Speed;
    } else {
        if crate::protocol::is_pushback(phase.ride_state.setpoint_adjustment()) {
            phase.set_adjustment(FloatOutBoySetpointAdjustment::None);
        }
        *target = Angle::ZERO;
    }
}

fn adjustment_step(
    state: &FloatOutBoyPackageState,
    adjustment: FloatOutBoySetpointAdjustment,
    elapsed: VescSeconds,
) -> Angle {
    use FloatOutBoySetpointAdjustment as Adjustment;
    match adjustment {
        Adjustment::None => state.runtime_tiltback_return_step_elapsed(elapsed),
        Adjustment::Centering => vescpkg_rs_units::numeric::angle_step(
            state.serialized_config.startup().startup_speed(),
            elapsed,
        ),
        Adjustment::ReverseStop => Angle::from_degrees(100.0 * elapsed.as_seconds()),
        Adjustment::PushbackSpeed | Adjustment::PushbackDuty => {
            state.runtime_duty_pushback_step_elapsed(elapsed)
        }
        Adjustment::PushbackHighVoltage
        | Adjustment::PushbackTemperature
        | Adjustment::PushbackError => vescpkg_rs_units::numeric::angle_step(
            state.serialized_config.high_voltage_pushback_speed(),
            elapsed,
        ),
        Adjustment::PushbackLowVoltage => vescpkg_rs_units::numeric::angle_step(
            state.serialized_config.low_voltage_pushback_speed(),
            elapsed,
        ),
    }
}

fn select_running_board_target(
    state: &mut FloatOutBoyPackageState,
    local: &mut MainLoopLocalState,
    telemetry: &MotorRuntimeSnapshot,
    system_time_ticks: SystemInstant,
    phase: &mut ControlTick,
    acceleration: vescpkg_rs::RpmPerSecond,
    above_duty_limit: bool,
) -> Angle {
    let darkride = phase.ride_state.darkride();
    // Warning-only and slip paths hold the current angle. Continuing toward a
    // previous fault's target could add tilt after its trigger has cleared.
    let mut target = local.runtime_board_setpoint;
    match phase.ride_state.setpoint_adjustment() {
        FloatOutBoySetpointAdjustment::Centering => {
            if local.runtime_board_setpoint.is_zero() {
                phase.set_adjustment(FloatOutBoySetpointAdjustment::None);
            }
            target = Angle::ZERO;
        }
        FloatOutBoySetpointAdjustment::ReverseStop => {
            if local.reverse_stop.active() {
                target = local.reverse_stop.setpoint();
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
                && local
                    .reverse_stop
                    .should_enter(state.serialized_config.faults().reversestop_enabled())
            {
                target = local.reverse_stop.setpoint();
                phase.set_adjustment(FloatOutBoySetpointAdjustment::ReverseStop);
            } else if phase.ride_state.mode() != FloatOutBoyMode::Flywheel
                && acceleration.abs() > TRACTION_ACCEL_DETECT
                && acceleration.is_negative() == phase.motor_erpm.is_negative()
                && state.all_data_payloads.duty_cycle().ratio() > TRACTION_DUTY
                && phase.motor_erpm.abs() > TRACTION_ERPM
            {
                phase.ride_state = phase
                    .ride_state
                    .with_wheelslip(FloatOutBoyWheelSlipState::Detected)
                    .with_setpoint_adjustment(FloatOutBoySetpointAdjustment::None);
                local.wheelslip_ticks = system_time_ticks;
                if darkride.is_active() {
                    state.traction_control = true;
                }
            } else if phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected {
                if acceleration.abs() < TRACTION_ACCEL_CLEAR {
                    state.traction_control = false;
                }
                if above_duty_limit {
                    local.wheelslip_ticks = system_time_ticks;
                } else if system_time_ticks.wrapping_duration_since(local.wheelslip_ticks)
                    > TRACTION_CLEAR_DELAY
                    && state.motor_duty_raw < TRACTION_RAW_DUTY_CLEAR
                {
                    state.traction_control = false;
                    phase.ride_state = phase
                        .ride_state
                        .with_wheelslip(FloatOutBoyWheelSlipState::None);
                }
            } else {
                apply_protective_setpoint(
                    state,
                    local,
                    telemetry,
                    phase,
                    system_time_ticks,
                    &mut target,
                );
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
    local: &mut MainLoopLocalState,
    telemetry: &MotorRuntimeSnapshot,
    system_time_ticks: SystemInstant,
    phase: &mut ControlTick,
    elapsed: VescSeconds,
) {
    let acceleration = local.motor_kinematics.motion.average();
    let high_voltage_threshold = pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    );
    let battery_voltage = state.all_data_payloads.motor_battery_voltage().voltage();
    let bms_faults = state.bms.faults();
    if battery_voltage < high_voltage_threshold
        && !bms_faults.contains(BmsFaults::CELL_OVER_VOLTAGE)
    {
        local.high_voltage_ticks = system_time_ticks;
    }
    let above_duty_limit = state.all_data_payloads.duty_cycle().magnitude()
        > state.motor_config.duty_max_with_margin.ratio();
    let darkride = phase.ride_state.darkride();
    let target = select_running_board_target(
        state,
        local,
        telemetry,
        system_time_ticks,
        phase,
        acceleration,
        above_duty_limit,
    );
    let step = adjustment_step(state, phase.ride_state.setpoint_adjustment(), elapsed);
    let board_setpoint =
        vescpkg_rs_units::numeric::slew_toward(local.runtime_board_setpoint, target, step);
    local.runtime_board_setpoint = board_setpoint;
    let remote_setpoint = state.remote_control.update_input_tilt_elapsed(
        darkride.apply_sign(state.serialized_config.input_tilt_angle_limit()),
        elapsed,
    );
    let setpoints = if darkride.is_active() {
        local
            .ride_modifiers
            .frozen_setpoints(board_setpoint, remote_setpoint)
    } else {
        local.ride_modifiers.advance_elapsed(
            &state.serialized_config,
            RideModifierInput {
                base_setpoint: board_setpoint,
                remote_setpoint,
                balance_pitch: phase.balance_pitch,
                motor_erpm: phase.motor_erpm,
                filtered_torque: state.motor_torque_constant().torque_from_current(
                    state.all_data_payloads.filtered_motor_current().current(),
                ),
                motor_current: state.all_data_payloads.motor_current(),
                acceleration,
                wheelslip: phase.ride_state.wheelslip(),
            },
            elapsed,
        )
    };
    state.atr = local.ride_modifiers.results();
    state.all_data_payloads.setpoints = setpoints;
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
    local: &mut MainLoopLocalState,
    telemetry: &MotorRuntimeSnapshot,
    imu: &ImuRuntimeSnapshot,
    system_time_ticks: SystemInstant,
    elapsed: VescSeconds,
) -> (bool, Option<super::DataRecorderTrigger>) {
    let mut phase = prepare_tick(state, local, imu, system_time_ticks, elapsed);
    let mut continuous_beep = footpad_warning(state, &phase);
    if continuous_beep {
        phase.beep_reason = FloatOutBoyBeepReason::Sensors;
    }
    let transition = decide_transition(state, local, telemetry, &phase, system_time_ticks, elapsed);
    // This tick runs the control or alert branch for the state it started in.
    let ride_state = phase.ride_state;
    let run_state = ride_state.run_state();
    let darkride_active = ride_state.darkride().is_active();
    let recorder_trigger = match transition {
        FloatOutBoyStateTransition::Stop(condition) => Some(state.record_fault_stop(
            local,
            system_time_ticks,
            Some(condition),
            darkride_active,
            false,
        )),
        FloatOutBoyStateTransition::FlywheelFootpadStop => {
            Some(state.record_fault_stop(local, system_time_ticks, None, darkride_active, true))
        }
        FloatOutBoyStateTransition::Engage => Some(state.record_engage(local, system_time_ticks)),
        FloatOutBoyStateTransition::None if run_state == FloatOutBoyRunState::Running => {
            local
                .darkride
                .note_running_tick(ride_state.darkride(), system_time_ticks);
            None
        }
        FloatOutBoyStateTransition::None | FloatOutBoyStateTransition::RestoreFlywheel => None,
    };
    phase.ride_state = apply_float_out_boy_transition(ride_state, transition);

    let reset_runtime =
        phase.startup_became_ready || transition == FloatOutBoyStateTransition::Engage;
    if reset_runtime {
        // Upstream `reset_runtime_vars` clears control-loop history and seeds only
        // the board setpoint from the current balance pitch.
        state.set_balance_loop(super::LoopState::default());
        local
            .reverse_stop
            .reset(telemetry.signed_trip_distance.distance());
        local.motor_kinematics.motion.reset_acceleration();
        local.motor_current_filter.reset();
        state.traction_control = false;
        state.remote_control.reset_runtime_vars();
        local.ride_modifiers.reset();
        state.atr = local.ride_modifiers.results();
        let balance_pitch = phase.balance_pitch;
        local.runtime_board_setpoint = balance_pitch;
        state.all_data_payloads.setpoints =
            super::FloatOutBoyRealtimeRuntimeSetpoints::default().with_board(balance_pitch);
        state.all_data_payloads.duty_cycle = super::DutyCycle::default();
    }

    if run_state == FloatOutBoyRunState::Running && transition == FloatOutBoyStateTransition::None {
        advance_running_control(
            state,
            local,
            telemetry,
            system_time_ticks,
            &mut phase,
            elapsed,
        );
        if phase.ride_state.mode() != FloatOutBoyMode::Flywheel
            && phase.ride_state.setpoint_adjustment() == FloatOutBoySetpointAdjustment::PushbackDuty
            && (state.serialized_config.duty_beep_enabled()
                || state.serialized_config.duty_pushback_angle().is_zero())
        {
            continuous_beep = true;
            phase.beep_reason = FloatOutBoyBeepReason::Duty;
        }
    }

    if continuous_beep {
        state.force_beeper_on();
    } else if transition != FloatOutBoyStateTransition::RestoreFlywheel {
        state.release_beeper();
    }

    if run_state == FloatOutBoyRunState::Ready
        && !phase.startup_became_ready
        && transition != FloatOutBoyStateTransition::RestoreFlywheel
        && let Some((reason, alert)) = refresh_ready_alert(state, local, system_time_ticks)
    {
        phase.beep_reason = reason;
        phase.beeper_alert = Some(alert);
    }
    if let Some(alert) = phase.beeper_alert {
        state.alert_beeper(alert);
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
    if matches!(
        transition,
        FloatOutBoyStateTransition::Stop(_) | FloatOutBoyStateTransition::FlywheelFootpadStop
    ) {
        super::config_storage::refresh_disabled_state(state);
    }
    (
        transition == FloatOutBoyStateTransition::RestoreFlywheel,
        recorder_trigger,
    )
}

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
        let mut editor = state.serialized_config.editor();
        assert!(editor.set(
            Field::HIGH_VOLTAGE_PUSHBACK_SPEED_FIELD,
            AngularVelocity::from_degrees_per_second(2.5)
        ));
        assert!(editor.set(
            Field::LOW_VOLTAGE_PUSHBACK_SPEED_FIELD,
            AngularVelocity::from_degrees_per_second(4.0)
        ));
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
