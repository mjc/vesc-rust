use crate::balance::{BalanceFilter, LoopConfig, LoopState};
use crate::beeper::{FloatOutBoyBeeper, FloatOutBoyBeeperAlert, FloatOutBoyBeeperLevel};
use crate::config::{FLOAT_OUT_BOY_CONFIG_LEN, FloatOutBoyConfigImage};
use crate::motor_torque::{MotorTorqueConstant, REFLOAT_COMPAT_TORQUE_CONSTANT};
#[cfg(test)]
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use crate::protocol::{
    FloatOutBoyBeepReason, FloatOutBoyChargingState, FloatOutBoyFootpadSample,
    FloatOutBoyFootpadState, FloatOutBoyMode, FloatOutBoyRealtimeMotorCurrents,
    FloatOutBoyRealtimeRuntimeSetpoints, FloatOutBoyRideState, FloatOutBoyRunState,
    FloatOutBoySetpointAdjustment, FloatOutBoyStopCondition, FloatOutBoyWheelSlipState,
};
use vescpkg_rs::{
    AdcVoltage, Angle, BatteryCurrent, BatteryVoltage, BmsSample, Current, DirectionalMotorCurrent,
    DutyCycle, ElectricalSpeed, MotorCurrent, MotorTorque, Ratio, Rpm, SystemInstant, TickDuration,
    VehicleSpeed, VescSeconds,
};
use vescpkg_rs::{Imu, MotorOutput, MotorTelemetry};
#[cfg(test)]
use vescpkg_rs::{ImuReadSample, SignedRatio};

pub(in crate::package) mod alerts;
#[cfg(test)]
mod balance_tests;
#[cfg(test)]
pub(in crate::package) mod bms_runtime;
#[cfg(not(test))]
mod bms_runtime;
mod charging;
mod config_storage;
pub(in crate::package) use config_storage::RestoreKind;
mod darkride;
mod data_recorder;
#[cfg(test)]
mod data_recorder_tests;
mod flywheel;
mod footpad_runtime;
pub(in crate::package) mod frequency_tracker;
#[cfg(test)]
mod frequency_tracker_tests;
mod handtest;
mod haptic_feedback;
mod imu_runtime;
mod internal_leds;
mod konami;
pub(in crate::package) mod lcm;
mod limits;
mod motor_kinematics;
mod motor_runtime;
#[cfg(test)]
mod motor_telemetry_tests;
pub(in crate::package) mod packet_response;
pub(in crate::package) mod remote_control;
mod reverse_stop;
#[cfg(test)]
mod reverse_stop_tests;
mod ride_modifiers;
#[cfg(test)]
mod runtime_tests;
#[cfg(test)]
mod transition;
#[cfg(test)]
mod transition_tests;
mod tuning;
#[cfg(test)]
mod tuning_tests;

pub(in crate::package) use config_storage::ModeCommandOutcome;
use config_storage::ParkedConfigPersistence;
pub(in crate::package) use config_storage::{
    FloatOutBoyConfigLoadOutcome, load_persisted_config_into, migrate_legacy_firmware_imu_settings,
    sanitize_custom_config_candidate, validate_custom_config_candidate,
};
#[cfg(test)]
pub(in crate::package) use config_storage::{load_persisted_config, store_persisted_config};
use darkride::DarkRide;
use data_recorder::DataRecorderDomain;
pub(in crate::package) use data_recorder::{
    DataRecorderTrigger, RecorderConsTag, RecorderProdTag, RecorderSampleFrame,
};
pub(in crate::package) use flywheel::{FloatOutBoyFlywheelOffsets, is_armed_flywheel_payload};
use flywheel::{FloatOutBoyFlywheelRequest, FloatOutBoyFlywheelRuntime};
pub(in crate::package) use haptic_feedback::HapticAudioCommand as FloatOutBoyHapticAudioCommand;
use haptic_feedback::{HapticAudioCommand, HapticFeedbackState};
use imu_runtime::ImuRuntimeSnapshot;
pub(in crate::package) use internal_leds::{
    FloatOutBoyInternalLedOwner, InternalLedFrameSnapshot, InternalLedStepOutcome,
    InternalLedStepSnapshot, LedCommand,
};
use konami::FloatOutBoyKonami;
pub(in crate::package) use lcm::encode_lights_control_response;
use motor_kinematics::MotorKinematicsTracker;
pub(in crate::package) use motor_runtime::{
    MotorConfigSnapshot, MotorRuntimeSnapshot, snapshot_motor_config, snapshot_motor_runtime,
};
use remote_control::RemoteControlState;
pub(in crate::package) use remote_control::{ControllerInputSnapshot, ControllerInputSource};
use reverse_stop::ReverseStop;
use ride_modifiers::{AtrReadings, RideModifierInput, RideModifierState};

/// Inputs sampled before taking the shared state lock.
pub(super) struct MainSample {
    pub(super) telemetry: MotorRuntimeSnapshot,
    pub(super) footpads: (AdcVoltage, AdcVoltage),
    pub(super) elapsed: VescSeconds,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct LedRuntimeOverrides {
    enabled: Option<bool>,
    headlights_enabled: Option<bool>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct KonamiRuntime {
    flywheel: FloatOutBoyKonami,
    headlights_on: FloatOutBoyKonami,
    headlights_off: FloatOutBoyKonami,
}

impl Default for KonamiRuntime {
    fn default() -> Self {
        Self {
            flywheel: FloatOutBoyKonami::flywheel(),
            headlights_on: FloatOutBoyKonami::headlights_on(),
            headlights_off: FloatOutBoyKonami::headlights_off(),
        }
    }
}

/// Delay timers gating RUNNING stop conditions and post-stop dirty landings.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(super) struct FaultTimers {
    pub(super) switch: SystemInstant,
    pub(super) switch_half: SystemInstant,
    pub(super) angle_pitch: SystemInstant,
    pub(super) angle_roll: SystemInstant,
}

impl FaultTimers {
    /// Restart all fault delay timers together when engaging RUNNING.
    pub(super) fn reset_on_engage(&mut self, now: SystemInstant) {
        self.switch = now;
        self.switch_half = now;
        self.angle_pitch = now;
        self.angle_roll = now;
    }

    /// Refresh the dirty-landing pitch window when stopping upright on full switch.
    pub(super) fn record_stop(
        &mut self,
        now: SystemInstant,
        stop_condition: Option<FloatOutBoyStopCondition>,
        darkride_active: bool,
    ) {
        if stop_condition == Some(FloatOutBoyStopCondition::SwitchFull) && !darkride_active {
            self.angle_pitch = now;
        }
    }

    /// Return whether an upright full-switch stop is still within the 1 s dirty-landing window.
    pub(super) fn dirty_landing_window_open(
        self,
        now: SystemInstant,
        stop_condition: FloatOutBoyStopCondition,
    ) -> bool {
        stop_condition == FloatOutBoyStopCondition::SwitchFull
            && now.wrapping_duration_since(self.angle_pitch)
                <= TickDuration::saturating_from_secs(1)
    }
}

const IMU_TIMEOUT: vescpkg_rs::VescSeconds = vescpkg_rs::VescSeconds::from_seconds(0.1);
const IMU_RECOVERY_GRACE: TickDuration = TickDuration::saturating_from_millis(200);

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(super) enum ImuTimeoutTracker {
    #[default]
    Disabled,
    Grace {
        last_sample: SystemInstant,
        grace_start: SystemInstant,
    },
    Settled {
        last_sample: SystemInstant,
    },
    TimedOut {
        last_sample: SystemInstant,
        last_timeout: SystemInstant,
    },
}

impl ImuTimeoutTracker {
    pub(super) fn init(&mut self, now: SystemInstant) {
        *self = Self::Grace {
            last_sample: now,
            grace_start: now,
        };
    }

    pub(super) fn record_sample(&mut self, now: SystemInstant) {
        match self {
            Self::Disabled => {
                *self = Self::Grace {
                    last_sample: now,
                    grace_start: now,
                };
            }
            // Only the main loop can clear a timeout after checking sample age.
            Self::Grace { last_sample, .. }
            | Self::Settled { last_sample }
            | Self::TimedOut { last_sample, .. } => {
                *last_sample = now;
            }
        }
    }

    pub(super) fn check(&mut self, now: SystemInstant) -> bool {
        let (last_sample, next_grace) = match *self {
            Self::Disabled => return false,
            Self::Grace {
                last_sample,
                grace_start,
            } => (last_sample, Some(grace_start)),
            Self::Settled { last_sample } => (last_sample, None),
            Self::TimedOut {
                last_sample,
                last_timeout,
            } => (last_sample, Some(last_timeout)),
        };
        if now.wrapping_duration_since(last_sample) > IMU_TIMEOUT.saturating_to_ticks() {
            *self = Self::TimedOut {
                last_sample,
                last_timeout: now,
            };
            true
        } else {
            *self = match next_grace {
                Some(grace_start)
                    if now.wrapping_duration_since(grace_start) <= IMU_RECOVERY_GRACE =>
                {
                    Self::Grace {
                        last_sample,
                        grace_start,
                    }
                }
                _ => Self::Settled { last_sample },
            };
            false
        }
    }

    pub(super) fn data_settled(self, now: SystemInstant) -> bool {
        match self {
            Self::Disabled | Self::Settled { .. } => true,
            Self::Grace { grace_start, .. } => {
                now.wrapping_duration_since(grace_start) > IMU_RECOVERY_GRACE
            }
            Self::TimedOut { .. } => false,
        }
    }
}

#[test]
fn imu_recovery_requires_a_fresh_check_and_grace_after_the_last_timeout() {
    let mut tracker = ImuTimeoutTracker::default();
    let at = SystemInstant::from_ticks;
    assert!(tracker.data_settled(at(0)));
    tracker.init(at(100));
    assert!(!tracker.check(at(1_100)));
    assert!(tracker.check(at(1_101)));
    assert!(tracker.check(at(2_000)));
    tracker.record_sample(at(4_000));
    assert!(!tracker.check(at(4_000)));
    assert!(!tracker.data_settled(at(4_000)));
    assert!(tracker.data_settled(at(4_001)));

    assert!(tracker.check(at(5_001)));
    tracker.record_sample(at(7_002));
    assert!(!tracker.data_settled(at(7_002)));
    assert!(!tracker.check(at(7_002)));
    assert!(matches!(tracker, ImuTimeoutTracker::Settled { .. }));
    assert!(tracker.data_settled(at(7_002)));
    // Once settled, wrapping the 32-bit tick counter cannot reopen grace.
    assert!(tracker.data_settled(at(7_002_u32.wrapping_add(u32::MAX / 2 + 1))));

    let mut from_disabled = ImuTimeoutTracker::default();
    from_disabled.record_sample(at(5_000));
    assert!(matches!(
        from_disabled,
        ImuTimeoutTracker::Grace {
            last_sample,
            grace_start,
        } if last_sample == at(5_000) && grace_start == at(5_000)
    ));
    assert!(!from_disabled.data_settled(at(5_000)));
}

#[cfg(test)]
#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct TestDiagnostics {
    config_load_outcome: FloatOutBoyConfigLoadOutcome,
}

#[cfg(not(test))]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
struct TestDiagnostics;

#[cfg(test)]
impl TestDiagnostics {
    fn new() -> Self {
        Self {
            config_load_outcome: FloatOutBoyConfigLoadOutcome::default(),
        }
    }
}

#[cfg(not(test))]
impl TestDiagnostics {
    const fn new() -> Self {
        Self
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StartupConfig {
    Unloaded,
    Seeded,
    Configured,
}

/// Optional semaphore wakeup hint from main startup to aux startup.
///
/// Falls back to a 1 ms sleep when firmware semaphore allocation is unavailable.
/// Equality ignores this transient synchronization handle in tests.
#[derive(Default)]
pub(crate) struct StartupSignal(Option<vescpkg_rs::FallibleArc<vescpkg_rs::FirmwareSemaphore>>);

impl StartupSignal {
    pub(crate) fn try_new() -> Self {
        Self(
            vescpkg_rs::FirmwareSemaphore::new()
                .and_then(|semaphore| vescpkg_rs::FallibleArc::try_new(semaphore).ok()),
        )
    }

    pub(crate) fn clone_handle(&self) -> Self {
        Self(self.0.as_ref().and_then(vescpkg_rs::FallibleArc::try_clone))
    }

    #[cfg(test)]
    pub(crate) const fn is_present(&self) -> bool {
        self.0.is_some()
    }

    pub(crate) fn signal(&self) {
        if let Some(semaphore) = &self.0 {
            semaphore.signal();
        }
    }

    pub(crate) fn wait_until(
        self,
        threads: &impl vescpkg_rs::FirmwareThreads,
        timeout: vescpkg_rs::TickDuration,
        mut is_ready: impl FnMut() -> Option<bool>,
    ) -> Option<bool> {
        while !threads.should_terminate() {
            if let Some(semaphore) = &self.0 {
                let _ = semaphore.wait_timeout(timeout);
            } else {
                threads.sleep_for(core::time::Duration::from_millis(1));
            }
            if threads.should_terminate() {
                return Some(false);
            }
            if is_ready()? {
                return Some(true);
            }
        }
        Some(false)
    }
}

impl core::fmt::Debug for StartupSignal {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_tuple("StartupSignal")
            .field(&self.0.is_some())
            .finish()
    }
}

#[cfg(test)]
impl Clone for StartupSignal {
    fn clone(&self) -> Self {
        Self(self.0.as_ref().and_then(vescpkg_rs::FallibleArc::try_clone))
    }
}

#[cfg(test)]
impl PartialEq for StartupSignal {
    fn eq(&self, _other: &Self) -> bool {
        true
    }
}

vescpkg_rs::typed_field_groups! {
    attributes { #[derive(Debug, Default, Clone, Copy, PartialEq, vescpkg_rs::SeqlockField)] }
    /// Ride readings and control outputs copied by app-data requests.
    pub(crate) struct RideData {
        balance_current: MotorCurrent => balance_current => with_balance_current,
        booster_torque: MotorTorque => booster_torque => with_booster_torque,
        balance_pitch: Angle => balance_pitch => with_balance_pitch,
        roll: Angle => roll => with_roll,
        pitch: Angle => pitch => with_pitch,
        ride_state: FloatOutBoyRideState => ride_state => with_ride_state,
        #[seqlock(
            via = u8,
            encode = FloatOutBoyBeepReason::id,
            decode = decode_beep_reason,
        )]
        beep_reason: FloatOutBoyBeepReason => beep_reason => with_beep_reason,
        footpad: FloatOutBoyFootpadSample => footpad => with_footpad,
        setpoints: FloatOutBoyRealtimeRuntimeSetpoints => setpoints => with_setpoints,
        motor_battery_voltage: BatteryVoltage => motor_battery_voltage => with_motor_battery_voltage,
        electrical_speed: ElectricalSpeed => electrical_speed => with_electrical_speed,
        vehicle_speed: VehicleSpeed => vehicle_speed => with_vehicle_speed,
        currents: FloatOutBoyRealtimeMotorCurrents => currents => with_currents,
        duty_cycle: DutyCycle => duty_cycle => with_duty_cycle,
        charging_current: BatteryCurrent => charging_current => with_charging_current,
        charging_voltage: BatteryVoltage => charging_voltage => with_charging_voltage,
    }
}

fn decode_beep_reason(raw: u8) -> FloatOutBoyBeepReason {
    FloatOutBoyBeepReason::from_wire_id(raw).unwrap_or(FloatOutBoyBeepReason::None)
}

const CONTROLLER_SOURCE_SHIFT: u32 = 0;
const CONTROLLER_SOURCE_MASK: u32 = 0b11;
const LED_MODE_SHIFT: u32 = 2;
const LED_MODE_MASK: u32 = 0b1111;
const INTERNAL_LEDS_CAPABLE_BIT: u32 = 1 << 6;
const EXTERNAL_LEDS_ENABLED_BIT: u32 = 1 << 7;
const IS_RUNNING_BIT: u32 = 1 << 8;
const STARTUP_CONFIGURED_BIT: u32 = 1 << 9;
const BMS_ENABLED_BIT: u32 = 1 << 10;
const MODE_SHIFT: u32 = 11;
const MODE_MASK: u32 = 0b11;
const LIGHTS_ENABLED_BIT: u32 = 1 << 13;
const HEADLIGHTS_ENABLED_BIT: u32 = 1 << 14;
const LIGHTS_CMD_ACK_SHIFT: u32 = 15;
const LIGHTS_CMD_ACK_MASK: u32 = 0x3f;

/// Packed snapshot of state-derived boolean and small enum runtime flags.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
pub(crate) struct RuntimeFlagsSnapshot(u32);

impl RuntimeFlagsSnapshot {
    #[inline]
    pub(in crate::package) const fn new() -> Self {
        Self(0)
    }

    #[inline]
    pub(in crate::package) const fn from_bits(bits: u32) -> Self {
        Self(bits)
    }

    #[inline]
    pub(in crate::package) const fn bits(self) -> u32 {
        self.0
    }

    #[inline]
    const fn with_flag(self, mask: u32, enabled: bool) -> Self {
        if enabled {
            Self(self.0 | mask)
        } else {
            Self(self.0 & !mask)
        }
    }

    #[inline]
    pub(in crate::package) const fn with_controller_input_source(
        self,
        source: ControllerInputSource,
    ) -> Self {
        let bits = match source {
            ControllerInputSource::Disabled => 0_u32,
            ControllerInputSource::Remote => 1_u32,
            ControllerInputSource::Ppm => 2_u32,
        };
        Self(
            (self.0 & !(CONTROLLER_SOURCE_MASK << CONTROLLER_SOURCE_SHIFT))
                | (bits << CONTROLLER_SOURCE_SHIFT),
        )
    }

    #[inline]
    pub(in crate::package) const fn with_hardware_led_mode_id(self, id: u8) -> Self {
        let bits = u32::from_le_bytes([id, 0, 0, 0]) & LED_MODE_MASK;
        Self((self.0 & !(LED_MODE_MASK << LED_MODE_SHIFT)) | (bits << LED_MODE_SHIFT))
    }

    #[inline]
    pub(in crate::package) const fn with_lights_cmd_ack(self, ack: u8) -> Self {
        let bits = u32::from_le_bytes([ack, 0, 0, 0]) & LIGHTS_CMD_ACK_MASK;
        Self(
            (self.0 & !(LIGHTS_CMD_ACK_MASK << LIGHTS_CMD_ACK_SHIFT))
                | (bits << LIGHTS_CMD_ACK_SHIFT),
        )
    }

    #[inline]
    pub(in crate::package) const fn with_mode(self, mode: FloatOutBoyMode) -> Self {
        let bits = match mode {
            FloatOutBoyMode::Normal => 0_u32,
            FloatOutBoyMode::Handtest => 1_u32,
            FloatOutBoyMode::Flywheel => 2_u32,
        };
        Self((self.0 & !(MODE_MASK << MODE_SHIFT)) | (bits << MODE_SHIFT))
    }

    #[inline]
    pub(in crate::package) const fn with_internal_leds_capable(self, enabled: bool) -> Self {
        self.with_flag(INTERNAL_LEDS_CAPABLE_BIT, enabled)
    }

    #[inline]
    pub(in crate::package) const fn with_external_leds_enabled(self, enabled: bool) -> Self {
        self.with_flag(EXTERNAL_LEDS_ENABLED_BIT, enabled)
    }

    #[inline]
    pub(in crate::package) const fn with_lights_enabled(self, enabled: bool) -> Self {
        self.with_flag(LIGHTS_ENABLED_BIT, enabled)
    }

    #[inline]
    pub(in crate::package) const fn with_headlights_enabled(self, enabled: bool) -> Self {
        self.with_flag(HEADLIGHTS_ENABLED_BIT, enabled)
    }

    #[inline]
    pub(in crate::package) const fn with_running(self, enabled: bool) -> Self {
        self.with_flag(IS_RUNNING_BIT, enabled)
    }

    #[inline]
    pub(in crate::package) const fn with_startup_configured(self, enabled: bool) -> Self {
        self.with_flag(STARTUP_CONFIGURED_BIT, enabled)
    }

    #[inline]
    pub(in crate::package) const fn with_bms_enabled(self, enabled: bool) -> Self {
        self.with_flag(BMS_ENABLED_BIT, enabled)
    }

    #[inline]
    pub(in crate::package) const fn controller_input_source(self) -> ControllerInputSource {
        match (self.0 >> CONTROLLER_SOURCE_SHIFT) & CONTROLLER_SOURCE_MASK {
            1 => ControllerInputSource::Remote,
            2 => ControllerInputSource::Ppm,
            _ => ControllerInputSource::Disabled,
        }
    }

    #[inline]
    pub(in crate::package) const fn hardware_led_mode_id(self) -> u8 {
        ((self.0 >> LED_MODE_SHIFT) & LED_MODE_MASK).to_le_bytes()[0]
    }

    #[inline]
    pub(in crate::package) const fn internal_leds_capable(self) -> bool {
        self.0 & INTERNAL_LEDS_CAPABLE_BIT != 0
    }

    #[inline]
    pub(in crate::package) const fn external_leds_enabled(self) -> bool {
        self.0 & EXTERNAL_LEDS_ENABLED_BIT != 0
    }

    #[inline]
    pub(in crate::package) const fn lights_enabled(self) -> bool {
        self.0 & LIGHTS_ENABLED_BIT != 0
    }

    #[inline]
    pub(in crate::package) const fn headlights_enabled(self) -> bool {
        self.0 & HEADLIGHTS_ENABLED_BIT != 0
    }

    #[inline]
    pub(in crate::package) const fn lights_cmd_ack(self) -> u8 {
        ((self.0 >> LIGHTS_CMD_ACK_SHIFT) & LIGHTS_CMD_ACK_MASK).to_le_bytes()[0]
    }

    #[inline]
    pub(in crate::package) const fn mode(self) -> FloatOutBoyMode {
        match (self.0 >> MODE_SHIFT) & MODE_MASK {
            1 => FloatOutBoyMode::Handtest,
            2 => FloatOutBoyMode::Flywheel,
            _ => FloatOutBoyMode::Normal,
        }
    }

    #[inline]
    pub(in crate::package) const fn is_running(self) -> bool {
        self.0 & IS_RUNNING_BIT != 0
    }

    #[inline]
    pub(crate) const fn startup_configured(self) -> bool {
        self.0 & STARTUP_CONFIGURED_BIT != 0
    }

    #[inline]
    pub(crate) const fn bms_enabled(self) -> bool {
        self.0 & BMS_ENABLED_BIT != 0
    }
}

impl RideData {
    vescpkg_rs::const_forward_getters! {
        /// Return motor current.
        pub fn motor_current -> MotorCurrent = currents.motor();
        /// Return directional motor current.
        pub fn directional_motor_current -> DirectionalMotorCurrent = currents.directional();
        /// Return Float Out Boy's filtered directional motor current.
        pub fn filtered_motor_current -> DirectionalMotorCurrent = currents.filtered();
        /// Return battery current.
        pub fn battery_current -> BatteryCurrent = currents.battery();
    }

    /// Update the ride state in place.
    pub fn set_ride_state(&mut self, ride_state: FloatOutBoyRideState) {
        self.ride_state = ride_state;
    }

    /// Update the footpad sample in place.
    pub fn set_footpad(&mut self, footpad: FloatOutBoyFootpadSample) {
        self.footpad = footpad;
    }

    /// Update the duty cycle in place.
    pub fn set_duty_cycle(&mut self, duty_cycle: DutyCycle) {
        self.duty_cycle = duty_cycle;
    }
}

/// State owned exclusively by `FloatOutBoyMainWorker` outside the package lock.
#[derive(Debug, Default)]
#[cfg_attr(test, derive(Clone, PartialEq))]
pub(in crate::package) struct MainLoopLocalState {
    konami: KonamiRuntime,
    haptic_feedback: HapticFeedbackState,
    beeper_pin_configured: bool,
    reverse_stop: ReverseStop,
    runtime_board_setpoint: vescpkg_rs::Angle,
    engage_ticks: SystemInstant,
    nag_ticks: SystemInstant,
    faults: FaultTimers,
    high_voltage_ticks: SystemInstant,
    wheelslip_ticks: SystemInstant,
    darkride: DarkRide,
    motor_kinematics: MotorKinematicsTracker,
    motor_current_filter: vescpkg_rs::BiquadLowPass,
    idle_voltage: BatteryVoltage,
    last_idle_ticks: SystemInstant,
    ride_modifiers: RideModifierState,
}

impl MainLoopLocalState {
    pub(in crate::package) fn from_startup(
        engage_ticks: SystemInstant,
        beeper_pin_configured: bool,
    ) -> Self {
        Self {
            konami: KonamiRuntime::default(),
            haptic_feedback: HapticFeedbackState::default(),
            beeper_pin_configured,
            reverse_stop: ReverseStop::default(),
            runtime_board_setpoint: Angle::default(),
            engage_ticks,
            nag_ticks: SystemInstant::default(),
            faults: FaultTimers::default(),
            high_voltage_ticks: SystemInstant::default(),
            wheelslip_ticks: SystemInstant::default(),
            darkride: DarkRide::default(),
            motor_kinematics: MotorKinematicsTracker::default(),
            motor_current_filter: vescpkg_rs::BiquadLowPass::default(),
            idle_voltage: BatteryVoltage::default(),
            last_idle_ticks: engage_ticks,
            ride_modifiers: RideModifierState::default(),
        }
    }

    pub(in crate::package) const fn beeper_pin_configured(&self) -> bool {
        self.beeper_pin_configured
    }

    fn configure_if_needed(&mut self, state: &mut FloatOutBoyPackageState) {
        if matches!(
            core::mem::replace(&mut state.main_filters_state, MainFiltersState::Clean),
            MainFiltersState::Dirty
        ) {
            let frequency = state.main_frequency_tracker.filter_frequency();
            self.motor_kinematics.configure(frequency);
            motor_runtime::reconfigure_filters(state, &mut self.motor_current_filter, frequency);
            self.ride_modifiers
                .configure_smooth_setpoints(state.serialized_config.balance(), frequency);
        }
    }

    #[cfg(test)]
    pub(in crate::package) fn for_state(state: &FloatOutBoyPackageState) -> Self {
        let mut local = Self {
            runtime_board_setpoint: state.all_data_payloads.setpoints().board(),
            last_idle_ticks: state.idle_ticks,
            ..Self::default()
        };
        let frequency = state.main_frequency_tracker.filter_frequency();
        local.motor_kinematics.configure(frequency);
        motor_runtime::reconfigure_filters(state, &mut local.motor_current_filter, frequency);
        local
            .ride_modifiers
            .configure_smooth_setpoints(state.serialized_config.balance(), frequency);
        local
    }
}

/// Zero-sized capability tag for the `Main`-owned `FloatOutBoyPackageState` cell
/// (`OwnerCell<FloatOutBoyPackageState, MainStateTag>` + `OwnerPerm<MainStateTag>`).
pub(in crate::package) struct MainStateTag;

/// Zero-sized capability tag for all seqlocks written exclusively by `Main`.
pub(in crate::package) struct MainWriterTag;

/// Zero-sized capability tag for all SPSC queues consumed exclusively by `Main`.
pub(in crate::package) struct MainConsumerTag;

/// Zero-sized publish/consume permissions owned alongside `OwnerPerm<MainStateTag>`
/// by `FloatOutBoyMainWorker`.
pub(in crate::package) struct MainPublishPerms {
    pub(in crate::package) tx: vescpkg_rs::WriterPerm<MainWriterTag>,
    pub(in crate::package) rx: vescpkg_rs::ConsumerPerm<MainConsumerTag>,
}

const _: () = assert!(core::mem::size_of::<MainPublishPerms>() == 0);

/// Zero-sized capability bundle handed exclusively to `FloatOutBoyMainWorker`.
pub struct MainWorkerSeed {
    pub(in crate::package) main_state: vescpkg_rs::OwnerPerm<MainStateTag>,
    pub(in crate::package) tx: MainPublishPerms,
}

const _: () = assert!(core::mem::size_of::<MainWorkerSeed>() == 0);

/// Zero-sized capability bundle handed exclusively to `FloatOutBoyAuxWorker`.
pub struct AuxWorkerSeed {
    pub(in crate::package) aux_event_tx: vescpkg_rs::ProducerPerm<super::threads::AuxEventProdTag>,
}

const _: () = assert!(core::mem::size_of::<AuxWorkerSeed>() == 0);

/// Zero-sized startup tokens transferred from `VescPackage::init_payload` to `start`.
pub struct FloatOutBoyStartTokens {
    pub(in crate::package) main_seed: MainWorkerSeed,
    pub(in crate::package) aux_seed: AuxWorkerSeed,
}

const _: () = assert!(core::mem::size_of::<FloatOutBoyStartTokens>() == 0);

/// Zero-sized write/producer permissions transferred to `FloatOutBoyAppData`.
pub(in crate::package) struct AppDataChannelPerms {
    pub(in crate::package) main_cmd_tx: vescpkg_rs::ProducerPerm<super::callbacks::MainCmdProdTag>,
    pub(in crate::package) rt_tune_full_tx: vescpkg_rs::WriterPerm<super::callbacks::RtTuneFullTag>,
}

const _: () = assert!(core::mem::size_of::<AppDataChannelPerms>() == 0);

/// Compact stack staging slot collecting zero-sized channel permissions during
/// in-place `FloatOutBoyShared` initialization.
#[derive(Default)]
pub(in crate::package) struct InitPermStaging {
    main_state: core::cell::Cell<Option<vescpkg_rs::OwnerPerm<MainStateTag>>>,
    main_tx: core::cell::Cell<Option<vescpkg_rs::WriterPerm<MainWriterTag>>>,
    main_rx: core::cell::Cell<Option<vescpkg_rs::ConsumerPerm<MainConsumerTag>>>,
    imu_tx: core::cell::Cell<Option<vescpkg_rs::WriterPerm<super::imu_callback::ImuToMainTag>>>,
    aux_event_tx:
        core::cell::Cell<Option<vescpkg_rs::ProducerPerm<super::threads::AuxEventProdTag>>>,
    rt_tune_full_tx:
        core::cell::Cell<Option<vescpkg_rs::WriterPerm<super::callbacks::RtTuneFullTag>>>,
    main_cmd_tx:
        core::cell::Cell<Option<vescpkg_rs::ProducerPerm<super::callbacks::MainCmdProdTag>>>,
    recorder_tx: core::cell::Cell<Option<vescpkg_rs::ProducerPerm<RecorderProdTag>>>,
    recorder_rx: core::cell::Cell<Option<vescpkg_rs::ConsumerPerm<RecorderConsTag>>>,
}

impl InitPermStaging {
    pub(in crate::package) fn take_all(
        self,
    ) -> (
        FloatOutBoyStartTokens,
        super::imu_callback::ImuChannelPerms,
        AppDataChannelPerms,
    ) {
        let tokens = FloatOutBoyStartTokens {
            main_seed: MainWorkerSeed {
                main_state: self
                    .main_state
                    .take()
                    .unwrap_or_else(|| vescpkg_rs::OwnerCell::<(), MainStateTag>::new_pair(()).1),
                tx: MainPublishPerms {
                    tx: self.main_tx.take().unwrap_or_else(|| {
                        vescpkg_rs::Seqlock::<u32, MainWriterTag>::new_pair(0).1
                    }),
                    rx: self.main_rx.take().unwrap_or_else(|| {
                        vescpkg_rs::SpscQueue::<
                            u8,
                            1,
                            super::callbacks::MainCmdProdTag,
                            MainConsumerTag,
                        >::new_parts()
                        .2
                    }),
                },
            },
            aux_seed: AuxWorkerSeed {
                aux_event_tx: self.aux_event_tx.take().unwrap_or_else(|| {
                    vescpkg_rs::SpscQueue::<
                        u8,
                        1,
                        super::threads::AuxEventProdTag,
                        MainConsumerTag,
                    >::new_parts()
                    .1
                }),
            },
        };
        let imu_perms = super::imu_callback::ImuChannelPerms {
            imu_tx: self.imu_tx.take().unwrap_or_else(|| {
                vescpkg_rs::Seqlock::<u32, super::imu_callback::ImuToMainTag>::new_pair(0).1
            }),
            recorder_tx: self.recorder_tx.take().unwrap_or_else(|| {
                vescpkg_rs::SpscQueue::<u8, 1, RecorderProdTag, RecorderConsTag>::new_parts().1
            }),
        };
        let app_perms = AppDataChannelPerms {
            main_cmd_tx: self.main_cmd_tx.take().unwrap_or_else(|| {
                vescpkg_rs::SpscQueue::<
                    u8,
                    1,
                    super::callbacks::MainCmdProdTag,
                    MainConsumerTag,
                >::new_parts()
                .1
            }),
            rt_tune_full_tx: self.rt_tune_full_tx.take().unwrap_or_else(|| {
                vescpkg_rs::Seqlock::<u32, super::callbacks::RtTuneFullTag>::new_pair(0).1
            }),
        };
        (tokens, imu_perms, app_perms)
    }
}

#[cold]
#[cfg_attr(target_arch = "arm", inline(never))]
fn fallback_recorder_rx() -> vescpkg_rs::ConsumerPerm<RecorderConsTag> {
    vescpkg_rs::SpscQueue::<u8, 1, RecorderProdTag, RecorderConsTag>::new_parts().2
}

#[cfg(test)]
struct TestStaging {
    main_seed: std::sync::Mutex<Option<MainWorkerSeed>>,
    aux_seed: std::sync::Mutex<Option<AuxWorkerSeed>>,
}

#[cfg(test)]
impl TestStaging {
    fn new() -> Self {
        Self {
            main_seed: std::sync::Mutex::new(None),
            aux_seed: std::sync::Mutex::new(None),
        }
    }
}

#[cfg(not(test))]
struct TestStaging;

#[cfg(not(test))]
impl TestStaging {
    const fn new() -> Self {
        Self
    }
}

/// Package-owned shared domain for Float Out Boy.
///
/// Zero state mutexes: `main_state` is exclusively owned by
/// `FloatOutBoyMainWorker` via `OwnerCell` + `OwnerPerm`, every cross-thread
/// handoff uses wait-free seqlocks, atomic words, or SPSC queues, and only the
/// cold `data_recorder` keeps a `PackageMutex`.
pub struct FloatOutBoyShared {
    pub(super) main_state: vescpkg_rs::OwnerCell<FloatOutBoyPackageState, MainStateTag>,
    startup_signal: StartupSignal,
    data_recorder: vescpkg_rs::PackageMutex<DataRecorderDomain>,
    pub(super) main_to_imu: vescpkg_rs::Seqlock<super::imu_callback::MainToImuFast, MainWriterTag>,
    pub(super) main_to_imu_cfg:
        vescpkg_rs::Seqlock<super::imu_callback::MainToImuConfig, MainWriterTag>,
    pub(super) main_to_imu_events:
        vescpkg_rs::Seqlock<super::imu_callback::MainToImuEvents, MainWriterTag>,
    pub(super) imu_to_main: vescpkg_rs::Seqlock<
        super::imu_callback::ImuToMainTelemetry,
        super::imu_callback::ImuToMainTag,
    >,
    pub(super) ride_telemetry:
        vescpkg_rs::Seqlock<packet_response::RideTelemetrySnapshot, MainWriterTag>,
    pub(super) active_config:
        vescpkg_rs::Seqlock<[u32; super::custom_config::CONFIG_SEQLOCK_WORDS], MainWriterTag>,
    pub(super) pending_config: vescpkg_rs::Seqlock<
        [u32; super::custom_config::CONFIG_SEQLOCK_WORDS],
        vescpkg_rs::SharedWriter,
    >,
    pub(super) pending_config_gen: core::sync::atomic::AtomicU32,
    pub(super) alerts_history:
        vescpkg_rs::Seqlock<vescpkg_rs::FirmwareFaultHistory<20>, MainWriterTag>,
    pub(crate) bms_sample: vescpkg_rs::Seqlock<vescpkg_rs::BmsSample, vescpkg_rs::SharedWriter>,
    pub(super) aux_events: vescpkg_rs::SpscQueue<
        super::threads::AuxEvent,
        8,
        super::threads::AuxEventProdTag,
        MainConsumerTag,
    >,
    pub(super) main_to_aux: vescpkg_rs::Seqlock<super::threads::AuxLedState, MainWriterTag>,
    pub(super) rt_tune_full: vescpkg_rs::Seqlock<
        [u32; super::callbacks::RT_TUNE_FULL_WORDS],
        super::callbacks::RtTuneFullTag,
    >,
    pub(super) main_cmd_queue: vescpkg_rs::SpscQueue<
        super::callbacks::MainCommand,
        16,
        super::callbacks::MainCmdProdTag,
        MainConsumerTag,
    >,
    pub(super) recorder_queue:
        vescpkg_rs::SpscQueue<RecorderSampleFrame, 16, RecorderProdTag, RecorderConsTag>,
    pub(super) runtime_flags: core::sync::atomic::AtomicU32,
    pub(super) lcm_sync: lcm::LcmSyncWord,
    pub(super) recorder_capable: vescpkg_rs::AtomicFlag,
    pub(super) recorder_active: vescpkg_rs::AtomicFlag,
    test_staging: TestStaging,
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn init_main_state_cell(
    staging: &InitPermStaging,
) -> impl vescpkg_rs::pin_init::Init<
    vescpkg_rs::OwnerCell<FloatOutBoyPackageState, MainStateTag>,
    core::convert::Infallible,
> {
    let (init, perm) =
        vescpkg_rs::OwnerCell::init_in_place(FloatOutBoyPackageState::default_in_place());
    staging.main_state.set(Some(perm));
    init
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn init_main_cmd_queue(
    staging: &InitPermStaging,
) -> impl vescpkg_rs::pin_init::Init<
    vescpkg_rs::SpscQueue<
        super::callbacks::MainCommand,
        16,
        super::callbacks::MainCmdProdTag,
        MainConsumerTag,
    >,
    core::convert::Infallible,
> {
    let (init, tx, rx) = vescpkg_rs::SpscQueue::init_in_place();
    staging.main_cmd_tx.set(Some(tx));
    staging.main_rx.set(Some(rx));
    init
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn init_aux_events_queue(
    staging: &InitPermStaging,
) -> impl vescpkg_rs::pin_init::Init<
    vescpkg_rs::SpscQueue<
        super::threads::AuxEvent,
        8,
        super::threads::AuxEventProdTag,
        MainConsumerTag,
    >,
    core::convert::Infallible,
> {
    let (init, tx, rx) = vescpkg_rs::SpscQueue::init_in_place();
    staging.aux_event_tx.set(Some(tx));
    staging.main_rx.set(Some(rx));
    init
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn init_recorder_queue(
    staging: &InitPermStaging,
) -> impl vescpkg_rs::pin_init::Init<
    vescpkg_rs::SpscQueue<RecorderSampleFrame, 16, RecorderProdTag, RecorderConsTag>,
    core::convert::Infallible,
> {
    let (init, tx, rx) = vescpkg_rs::SpscQueue::init_in_place();
    staging.recorder_tx.set(Some(tx));
    staging.recorder_rx.set(Some(rx));
    init
}

#[cfg(test)]
type TestMainToImuChannels = (
    vescpkg_rs::Seqlock<super::imu_callback::MainToImuFast, MainWriterTag>,
    vescpkg_rs::WriterPerm<MainWriterTag>,
    vescpkg_rs::Seqlock<super::imu_callback::MainToImuConfig, MainWriterTag>,
    vescpkg_rs::Seqlock<super::imu_callback::MainToImuEvents, MainWriterTag>,
);

#[cfg(test)]
fn init_test_main_to_imu_channels(state: &mut FloatOutBoyPackageState) -> TestMainToImuChannels {
    let cfg_payload = state.main_to_imu_cfg_payload();
    state.imu_cfg_gen = 1;
    let cfg = super::imu_callback::MainToImuConfig {
        cfg_gen: 1,
        payload: cfg_payload,
    };
    let (main_to_imu_cfg, _) = vescpkg_rs::Seqlock::new_pair(cfg);
    state.imu_events_gen = 1;
    state.imu_sync_dirty = 0;
    let events = super::imu_callback::MainToImuEvents {
        events_gen: 1,
        payload: state.imu_events,
    };
    let (main_to_imu_events, _) = vescpkg_rs::Seqlock::new_pair(events);
    let fast = state.main_to_imu_fast();
    let (main_to_imu, mut main_tx) = vescpkg_rs::Seqlock::new_pair(fast);
    main_to_imu_cfg.write_ref(&mut main_tx, &cfg);
    main_to_imu_events.write_ref(&mut main_tx, &events);
    main_to_imu.write_ref(&mut main_tx, &fast);
    (main_to_imu, main_tx, main_to_imu_cfg, main_to_imu_events)
}

#[cfg(test)]
type TestTelemetryChannels = (
    vescpkg_rs::Seqlock<super::imu_callback::ImuToMainTelemetry, super::imu_callback::ImuToMainTag>,
    vescpkg_rs::WriterPerm<super::imu_callback::ImuToMainTag>,
    vescpkg_rs::Seqlock<packet_response::RideTelemetrySnapshot, MainWriterTag>,
);

#[cfg(test)]
fn init_test_telemetry_channels(
    state: &FloatOutBoyPackageState,
    main_tx: &mut vescpkg_rs::WriterPerm<MainWriterTag>,
) -> TestTelemetryChannels {
    let (imu_to_main, imu_tx) =
        vescpkg_rs::Seqlock::new_pair(super::imu_callback::ImuToMainTelemetry::default());
    let ride = state.ride_telemetry_snapshot();
    let (ride_telemetry, _) = vescpkg_rs::Seqlock::new_pair(ride);
    ride_telemetry.write_ref(main_tx, &ride);
    (imu_to_main, imu_tx, ride_telemetry)
}

#[cfg(test)]
type TestImuPublishCache = (u32, u32, u8);

impl FloatOutBoyShared {
    /// Initialize shared package state directly in heap payload storage without
    /// staging `FloatOutBoyPackageState` or all channels simultaneously on the
    /// startup call stack.
    pub(in crate::package) fn init_in_place(
        staging: &InitPermStaging,
    ) -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_in_place!(FloatOutBoyShared {
            main_to_imu: vescpkg_rs::Seqlock::init_in_place_unwritten_on_perm(|perm| {
                staging.main_tx.set(Some(perm));
            }),
            main_to_imu_cfg: vescpkg_rs::Seqlock::init_in_place_unwritten_on_perm(|_| ()),
            main_to_imu_events: vescpkg_rs::Seqlock::init_in_place_unwritten_on_perm(|_| ()),
            imu_to_main: vescpkg_rs::Seqlock::init_in_place_zeroed_on_perm(|perm| {
                staging.imu_tx.set(Some(perm));
            }),
            ride_telemetry: vescpkg_rs::Seqlock::init_in_place_unwritten_on_perm(|_| ()),
            active_config: vescpkg_rs::Seqlock::init_in_place(
                super::custom_config::pack_default_config_words,
                |_| (),
            ),
            pending_config: vescpkg_rs::Seqlock::init_in_place_zeroed_shared(),
            pending_config_gen: core::sync::atomic::AtomicU32::new(0),
            alerts_history: vescpkg_rs::Seqlock::init_in_place_zeroed_on_perm(|_| ()),
            bms_sample: vescpkg_rs::Seqlock::init_in_place_zeroed_shared(),
            aux_events: init_aux_events_queue(staging),
            main_to_aux: vescpkg_rs::Seqlock::init_in_place_zeroed_on_perm(|_| ()),
            rt_tune_full: vescpkg_rs::Seqlock::init_in_place_zeroed_on_perm(|perm| {
                staging.rt_tune_full_tx.set(Some(perm));
            }),
            main_cmd_queue: init_main_cmd_queue(staging),
            recorder_queue: init_recorder_queue(staging),
            main_state: init_main_state_cell(staging),
            startup_signal: StartupSignal::try_new(),
            data_recorder: {
                let rx = staging
                    .recorder_rx
                    .take()
                    .unwrap_or_else(fallback_recorder_rx);
                vescpkg_rs::PackageMutex::new(data_recorder::default_data_recorder_domain(rx))
            },
            runtime_flags: core::sync::atomic::AtomicU32::new(0),
            lcm_sync: lcm::LcmSyncWord::new(),
            recorder_capable: vescpkg_rs::AtomicFlag::new(false),
            recorder_active: vescpkg_rs::AtomicFlag::new(false),
            test_staging: TestStaging::new(),
        })
    }

    #[cfg(test)]
    pub(in crate::package) fn stage_test_seeds(&self, tokens: FloatOutBoyStartTokens) {
        *self.test_staging.main_seed.lock().unwrap() = Some(tokens.main_seed);
        *self.test_staging.aux_seed.lock().unwrap() = Some(tokens.aux_seed);
    }

    #[cfg(test)]
    pub(in crate::package) fn take_test_main_seed(&self) -> MainWorkerSeed {
        self.test_staging
            .main_seed
            .lock()
            .unwrap()
            .take()
            .unwrap_or_else(|| super::test_support::dummy_start_tokens().main_seed)
    }

    #[cfg(test)]
    pub(in crate::package) fn take_test_aux_seed(&self) -> AuxWorkerSeed {
        self.test_staging
            .aux_seed
            .lock()
            .unwrap()
            .take()
            .unwrap_or_else(|| super::test_support::dummy_start_tokens().aux_seed)
    }

    /// Construct shared package state around an existing `FloatOutBoyPackageState`.
    #[must_use]
    #[cfg(test)]
    pub(crate) fn from_state_for_test(state: FloatOutBoyPackageState) -> Self {
        Self::from_state_with_perms_for_test(state).0
    }

    /// Construct shared package state and return paired IMU channel permissions.
    #[must_use]
    #[cfg(test)]
    pub(in crate::package) fn from_state_with_imu_perms_for_test(
        state: FloatOutBoyPackageState,
    ) -> (Self, super::imu_callback::ImuChannelPerms) {
        let (shared, imu_perms, _app_perms, _tokens) = Self::from_state_with_perms_for_test(state);
        (shared, imu_perms)
    }

    /// Construct shared package state and return all paired permissions and tokens.
    #[must_use]
    #[cfg(test)]
    pub(in crate::package) fn from_state_with_perms_for_test(
        mut state: FloatOutBoyPackageState,
    ) -> (
        Self,
        super::imu_callback::ImuChannelPerms,
        AppDataChannelPerms,
        FloatOutBoyStartTokens,
    ) {
        let (main_to_imu, mut main_tx, main_to_imu_cfg, main_to_imu_events) =
            init_test_main_to_imu_channels(&mut state);
        let (imu_to_main, imu_tx, ride_telemetry) =
            init_test_telemetry_channels(&state, &mut main_tx);
        let mut cfg_words = [0_u32; super::custom_config::CONFIG_SEQLOCK_WORDS];
        super::custom_config::pack_config_words(
            state.last_applied_pending_config_gen,
            state.serialized_config(),
            &mut cfg_words,
        );
        let (active_config, _) = vescpkg_rs::Seqlock::new_pair(cfg_words);
        let pending_config =
            vescpkg_rs::Seqlock::new_shared([0_u32; super::custom_config::CONFIG_SEQLOCK_WORDS]);
        let (alerts_history, _) = vescpkg_rs::Seqlock::new_pair(state.alert_tracker);
        let bms_sample = vescpkg_rs::Seqlock::new_shared(vescpkg_rs::BmsSample::default());
        let (aux_events, aux_event_tx, _aux_event_rx) = vescpkg_rs::SpscQueue::new_parts();
        let (main_to_aux, _) =
            vescpkg_rs::Seqlock::new_pair(super::threads::AuxLedState::default());
        let (rt_tune_full, rt_tune_full_tx) =
            vescpkg_rs::Seqlock::new_pair([0_u32; super::callbacks::RT_TUNE_FULL_WORDS]);
        let (main_cmd_queue, main_cmd_tx, main_cmd_rx) = vescpkg_rs::SpscQueue::new_parts();
        let (recorder_queue, recorder_tx, recorder_rx) = vescpkg_rs::SpscQueue::new_parts();
        let runtime_flags =
            core::sync::atomic::AtomicU32::new(state.runtime_flags_snapshot().bits());
        let lcm_sync = lcm::LcmSyncWord::from_snapshot(state.lcm_sync_snapshot());
        active_config.write_ref(&mut main_tx, &cfg_words);
        let (main_state, main_state_perm) = vescpkg_rs::OwnerCell::new_pair(state);
        let shared = Self {
            main_state,
            startup_signal: StartupSignal::try_new(),
            data_recorder: vescpkg_rs::PackageMutex::new(
                data_recorder::default_data_recorder_domain(recorder_rx),
            ),
            main_to_imu,
            main_to_imu_cfg,
            main_to_imu_events,
            imu_to_main,
            ride_telemetry,
            active_config,
            pending_config,
            pending_config_gen: core::sync::atomic::AtomicU32::new(0),
            alerts_history,
            bms_sample,
            aux_events,
            main_to_aux,
            rt_tune_full,
            main_cmd_queue,
            recorder_queue,
            runtime_flags,
            lcm_sync,
            recorder_capable: vescpkg_rs::AtomicFlag::new(cfg!(test)),
            recorder_active: vescpkg_rs::AtomicFlag::new(false),
            test_staging: TestStaging::new(),
        };
        let tokens = FloatOutBoyStartTokens {
            main_seed: MainWorkerSeed {
                main_state: main_state_perm,
                tx: MainPublishPerms {
                    tx: main_tx,
                    rx: main_cmd_rx,
                },
            },
            aux_seed: AuxWorkerSeed { aux_event_tx },
        };
        (
            shared,
            super::imu_callback::ImuChannelPerms {
                imu_tx,
                recorder_tx,
            },
            AppDataChannelPerms {
                main_cmd_tx,
                rt_tune_full_tx,
            },
            tokens,
        )
    }

    /// Read the latest IMU telemetry wait-free.
    #[inline]
    pub(in crate::package) fn read_imu_telemetry(
        &self,
    ) -> Option<super::imu_callback::ImuToMainTelemetry> {
        self.imu_to_main.read()
    }

    /// Read the latest packed runtime flags wait-free.
    #[inline]
    pub(crate) fn runtime_flags(&self) -> RuntimeFlagsSnapshot {
        RuntimeFlagsSnapshot::from_bits(
            self.runtime_flags
                .load(core::sync::atomic::Ordering::Acquire),
        )
    }

    /// Store packed runtime flags with release ordering.
    #[inline]
    pub(in crate::package) fn store_runtime_flags(&self, snapshot: RuntimeFlagsSnapshot) {
        self.runtime_flags
            .store(snapshot.bits(), core::sync::atomic::Ordering::Release);
    }

    /// Publish snapshots readable before `FloatOutBoyMainWorker::start` wakes `Aux`.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn publish_pre_worker_snapshots(
        &self,
        state: &mut FloatOutBoyPackageState,
        tx: &mut MainPublishPerms,
    ) {
        self.publish_main_to_imu(state, tx);
        self.publish_ride_telemetry(state, &mut tx.tx);
        self.publish_active_config(state, &mut tx.tx);
        self.publish_alerts_history(state, &mut tx.tx);
        self.store_runtime_flags(state.runtime_flags_snapshot());
        self.lcm_sync.store(state.lcm_sync_snapshot());
    }

    /// Publish all lock-free snapshots owned by `Main`.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn publish_all_main_snapshots(
        &self,
        state: &mut FloatOutBoyPackageState,
        tx: &mut MainPublishPerms,
        system_time_ticks: SystemInstant,
    ) {
        self.publish_main_to_imu(state, tx);
        self.publish_ride_telemetry(state, &mut tx.tx);
        self.publish_active_config(state, &mut tx.tx);
        self.publish_alerts_history(state, &mut tx.tx);
        self.store_runtime_flags(state.runtime_flags_snapshot());
        self.publish_main_to_aux(state, &mut tx.tx, Some(system_time_ticks));
        self.lcm_sync.store(state.lcm_sync_snapshot());
    }

    /// Publish only snapshots relevant on steady-state 500 Hz `Main` ticks.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn publish_main_tick_snapshots(
        &self,
        state: &mut FloatOutBoyPackageState,
        tx: &mut MainPublishPerms,
        system_time_ticks: SystemInstant,
    ) {
        self.publish_main_to_imu(state, tx);
        self.publish_ride_telemetry(state, &mut tx.tx);
        if state.active_config_dirty {
            self.publish_active_config(state, &mut tx.tx);
        }
        if state.alerts_publish == AlertsPublishState::Dirty {
            self.publish_alerts_history(state, &mut tx.tx);
        }
        self.store_runtime_flags(state.runtime_flags_snapshot());
        if state.should_publish_main_to_aux() {
            self.publish_main_to_aux(state, &mut tx.tx, Some(system_time_ticks));
        }
        self.lcm_sync.store(state.lcm_sync_snapshot());
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn publish_main_to_imu(
        &self,
        state: &mut FloatOutBoyPackageState,
        tx: &mut MainPublishPerms,
    ) {
        if state.imu_cfg_gen == 0 || (state.imu_sync_dirty & IMU_SYNC_CFG_DIRTY) != 0 {
            state.imu_cfg_gen = state.imu_cfg_gen.wrapping_add(1);
            state.imu_sync_dirty &= !IMU_SYNC_CFG_DIRTY;
            let cfg = super::imu_callback::MainToImuConfig {
                cfg_gen: state.imu_cfg_gen,
                payload: state.main_to_imu_cfg_payload(),
            };
            self.main_to_imu_cfg.write_ref(&mut tx.tx, &cfg);
        }
        if state.imu_events_gen == 0 || (state.imu_sync_dirty & IMU_SYNC_EVENTS_DIRTY) != 0 {
            state.imu_events_gen = state.imu_events_gen.wrapping_add(1);
            state.imu_sync_dirty &= !IMU_SYNC_EVENTS_DIRTY;
            let events = super::imu_callback::MainToImuEvents {
                events_gen: state.imu_events_gen,
                payload: state.imu_events,
            };
            self.main_to_imu_events.write_ref(&mut tx.tx, &events);
        }
        let fast = state.main_to_imu_fast();
        self.main_to_imu.write_ref(&mut tx.tx, &fast);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn publish_ride_telemetry(
        &self,
        state: &FloatOutBoyPackageState,
        perm: &mut vescpkg_rs::WriterPerm<MainWriterTag>,
    ) {
        let snapshot = state.ride_telemetry_snapshot();
        self.ride_telemetry.write_ref(perm, &snapshot);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn publish_active_config(
        &self,
        state: &mut FloatOutBoyPackageState,
        perm: &mut vescpkg_rs::WriterPerm<MainWriterTag>,
    ) {
        let mut words = [0_u32; super::custom_config::CONFIG_SEQLOCK_WORDS];
        super::custom_config::pack_config_words(
            state.last_applied_pending_config_gen,
            state.serialized_config(),
            &mut words,
        );
        self.active_config.write_ref(perm, &words);
        state.active_config_dirty = false;
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn publish_alerts_history(
        &self,
        state: &mut FloatOutBoyPackageState,
        perm: &mut vescpkg_rs::WriterPerm<MainWriterTag>,
    ) {
        self.alerts_history.write_ref(perm, &state.alert_tracker);
        state.alerts_publish = AlertsPublishState::Clean;
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn publish_main_to_aux(
        &self,
        state: &mut FloatOutBoyPackageState,
        perm: &mut vescpkg_rs::WriterPerm<MainWriterTag>,
        system_time_ticks: Option<SystemInstant>,
    ) {
        let led_state = state.prepare_aux_led_state(system_time_ticks);
        self.main_to_aux.write_ref(perm, &led_state);
        state.main_to_aux_publish = AuxPublishState::Published;
    }

    /// Borrow `main_state` immutably in host tests without a production state mutex.
    #[cfg(test)]
    pub(crate) fn with_state<R>(&self, f: impl FnOnce(&FloatOutBoyPackageState) -> R) -> R {
        let mut seed = super::test_support::dummy_start_tokens().main_seed;
        self.main_state
            .with_mut(&mut seed.main_state, |state| f(state))
            .expect("test main_state borrow must not reenter")
    }

    /// Borrow `main_state` mutably in host tests and publish all lock-free snapshots.
    #[cfg(test)]
    pub(crate) fn with_state_mut<R>(&self, f: impl FnOnce(&mut FloatOutBoyPackageState) -> R) -> R {
        let mut seed = super::test_support::dummy_start_tokens().main_seed;
        self.main_state
            .with_mut(&mut seed.main_state, |state| {
                let out = f(state);
                let prev_dirty = state.active_config_dirty;
                let prev_alerts_publish = state.alerts_publish;
                let prev_published = state.main_to_aux_publish;
                self.publish_main_to_imu(state, &mut seed.tx);
                self.publish_ride_telemetry(state, &mut seed.tx.tx);
                self.publish_active_config(state, &mut seed.tx.tx);
                self.publish_alerts_history(state, &mut seed.tx.tx);
                self.store_runtime_flags(state.runtime_flags_snapshot());
                self.publish_main_to_aux(state, &mut seed.tx.tx, None);
                state.active_config_dirty = prev_dirty;
                state.alerts_publish = prev_alerts_publish;
                state.main_to_aux_publish = prev_published;
                self.lcm_sync.store(state.lcm_sync_snapshot());
                out
            })
            .expect("test main_state borrow must not reenter")
    }

    /// Access package state directly when holding exclusive ownership.
    pub(crate) fn state_mut(&mut self) -> &mut FloatOutBoyPackageState {
        self.main_state.get_mut()
    }

    /// Borrow the optional startup wakeup signal.
    pub(crate) const fn startup_signal(&self) -> &StartupSignal {
        &self.startup_signal
    }

    pub(crate) fn signal_startup(&self) {
        self.startup_signal.signal();
    }

    #[cfg(test)]
    pub(crate) fn clone_startup_signal(&self) -> StartupSignal {
        self.startup_signal.clone_handle()
    }

    #[cfg(test)]
    pub(crate) fn sync_imu_into_state(&self) {
        if let Some(tel) = self.read_imu_telemetry() {
            self.with_state_mut(|state| state.ingest_imu_telemetry(tel));
        }
    }
}

#[cfg(test)]
type TestImuSlot = super::imu_callback::ImuCore;

#[cfg(not(test))]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
struct TestImuSlot;

#[cfg(test)]
fn default_test_imu_slot() -> TestImuSlot {
    super::imu_callback::ImuCore::new()
}

#[cfg(not(test))]
const fn default_test_imu_slot() -> TestImuSlot {
    TestImuSlot
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MainFiltersState {
    Dirty,
    Clean,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum AuxPublishState {
    Pending,
    Published,
}

const IMU_SYNC_CFG_DIRTY: u8 = 1 << 0;
const IMU_SYNC_EVENTS_DIRTY: u8 = 1 << 1;
const IMU_SYNC_ALL_DIRTY: u8 = IMU_SYNC_CFG_DIRTY | IMU_SYNC_EVENTS_DIRTY;

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum AlertsPublishState {
    Clean,
    #[default]
    Dirty,
}

/// Float Out Boy package state.
#[derive(Debug)]
#[cfg_attr(test, derive(Clone, PartialEq))]
pub struct FloatOutBoyPackageState {
    all_data_payloads: RideData,
    serialized_config: FloatOutBoyConfigImage,
    parked_persistence: ParkedConfigPersistence,
    startup: StartupConfig,
    alert_tracker: vescpkg_rs::FirmwareFaultHistory<20>,
    lcm_config_gen: u8,
    lcm_external_brightness: [u8; 3],
    lights_cmd_ack: u8,
    led_runtime_overrides: LedRuntimeOverrides,
    beeper: FloatOutBoyBeeper,
    bms: bms_runtime::BmsRuntimeState,
    flywheel: FloatOutBoyFlywheelRuntime,
    traction_control: bool,
    active_balance_loop_config: LoopConfig,
    imu_timeout: ImuTimeoutTracker,
    main_frequency_tracker: frequency_tracker::FrequencyTracker,
    // Synced from `ImuToMainTelemetry` (and seeded on startup/test init):
    imu_elapsed: VescSeconds,
    imu_frequency: vescpkg_rs::SampleRate,
    imu_filter_frequency: vescpkg_rs::SampleRate,
    last_imu_filter_frequency: vescpkg_rs::SampleRate,
    latency_excess_ms: f32,
    last_imu_sample_seq: u32,
    // Epoch commands published to `FloatOutBoyImuRead` via `MainToImuControl`:
    imu_events: super::imu_callback::MainToImuEventsPayload,
    motor_config: MotorConfigSnapshot,
    remote_control: RemoteControlState,
    atr: AtrReadings,
    smoothed_motor_erpm: Rpm,
    main_filters_state: MainFiltersState,
    charging_ticks: SystemInstant,
    disengage_ticks: SystemInstant,
    idle_brake: super::motor_control::IdleBrakeState,
    pub(in crate::package) idle_ticks: SystemInstant,
    motor_duty_raw: Ratio,
    internal_leds: internal_leds::InternalLedSharedState,
    main_to_aux_replace_seq: u32,
    main_to_aux_replace_open: bool,
    main_to_aux_effects_seq: u32,
    main_to_aux_confirm_seq: u32,
    main_to_aux_confirm_ticks: u32,
    main_to_aux_publish: AuxPublishState,
    last_pending_config_seq: u32,
    last_applied_pending_config_gen: u32,
    last_rt_tune_full_gen: u32,
    last_bms_sample_seq: u32,
    active_config_dirty: bool,
    alerts_publish: AlertsPublishState,
    imu_cfg_gen: u32,
    imu_events_gen: u32,
    imu_sync_dirty: u8,
    diagnostics: TestDiagnostics,
    test_imu: TestImuSlot,
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn stage_startup_config_payload(&mut self, payload: &[u8]) -> bool {
        self.serialized_config.write_payload_bytes(
            crate::config::FLOAT_OUT_BOY_CONFIG_SIGNATURE_BYTES.len(),
            payload,
        )
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn finalize_startup_config(&mut self) {
        if let Some(config) = self.serialized_config.parse_runtime_settings() {
            self.startup = StartupConfig::Seeded;
            self.bms.configure(config);
        } else {
            self.startup = StartupConfig::Unloaded;
            self.serialized_config.reset_to_defaults_in_place();
        }
        self.refresh_runtime_balance_loop_config();
        self.active_config_dirty = true;
    }

    #[cfg(test)]
    pub(in crate::package) fn seed_startup_config(&mut self, bytes: &[u8]) {
        if self.serialized_config.parse_into_staging(bytes).is_some() {
            self.finalize_startup_config();
        } else {
            self.startup = StartupConfig::Unloaded;
            self.serialized_config.reset_to_defaults_in_place();
            self.refresh_runtime_balance_loop_config();
            self.active_config_dirty = true;
        }
    }

    pub(in crate::package) fn startup_config_seeded(&self) -> bool {
        self.startup == StartupConfig::Seeded
    }
    #[cfg(test)]
    fn default_test_value() -> Self {
        use pin_init::PtrPinWith;
        *core::pin::Pin::into_inner(
            Box::pin_with(Self::default_in_place()).expect("infallible initializer"),
        )
    }

    pub(crate) fn default_in_place()
    -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_in_place!(FloatOutBoyPackageState {
            all_data_payloads: RideData::default(),
            serialized_config: FloatOutBoyConfigImage::default(),
            parked_persistence: ParkedConfigPersistence::default(),
            startup: StartupConfig::Unloaded,
            alert_tracker: vescpkg_rs::FirmwareFaultHistory::default(),
            lcm_config_gen: 0,
            lcm_external_brightness: [0; 3],
            lights_cmd_ack: 0,
            led_runtime_overrides: LedRuntimeOverrides::default(),
            beeper: FloatOutBoyBeeper::default(),
            bms: bms_runtime::BmsRuntimeState::default(),
            flywheel: FloatOutBoyFlywheelRuntime::default(),
            traction_control: false,
            active_balance_loop_config: FloatOutBoyConfigImage::default().balance_loop_config(),
            imu_timeout: ImuTimeoutTracker::default(),
            main_frequency_tracker: frequency_tracker::FrequencyTracker::new(
                crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE,
                SystemInstant::from_ticks(0),
                frequency_tracker::TRACKING_POLICY,
            ),
            imu_elapsed: VescSeconds::ZERO,
            imu_frequency: vescpkg_rs::SampleRate::from_hertz(620.0),
            imu_filter_frequency: vescpkg_rs::SampleRate::from_hertz(620.0),
            last_imu_filter_frequency: vescpkg_rs::SampleRate::from_hertz(620.0),
            latency_excess_ms: 0.0,
            last_imu_sample_seq: 0,
            imu_events: super::imu_callback::MainToImuEventsPayload::default(),
            motor_config: MotorConfigSnapshot::default(),
            remote_control: RemoteControlState::default(),
            atr: AtrReadings::default(),
            smoothed_motor_erpm: Rpm::ZERO,
            main_filters_state: MainFiltersState::Dirty,
            charging_ticks: SystemInstant::default(),
            disengage_ticks: SystemInstant::default(),
            idle_brake: super::motor_control::IdleBrakeState::default(),
            idle_ticks: SystemInstant::default(),
            motor_duty_raw: Ratio::default(),
            internal_leds: internal_leds::InternalLedSharedState::default(),
            main_to_aux_replace_seq: 0,
            main_to_aux_replace_open: false,
            main_to_aux_effects_seq: 0,
            main_to_aux_confirm_seq: 0,
            main_to_aux_confirm_ticks: 0,
            main_to_aux_publish: AuxPublishState::Pending,
            last_pending_config_seq: 0,
            last_applied_pending_config_gen: 0,
            last_rt_tune_full_gen: 0,
            last_bms_sample_seq: 0,
            active_config_dirty: true,
            alerts_publish: AlertsPublishState::Dirty,
            imu_cfg_gen: 0,
            imu_events_gen: 0,
            imu_sync_dirty: IMU_SYNC_ALL_DIRTY,
            diagnostics: TestDiagnostics::new(),
            test_imu: default_test_imu_slot(),
        })
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn main_to_imu_fast(&self) -> super::imu_callback::MainToImuFast {
        let motor_control = self.serialized_config.motor_control();
        let setpoints = self.all_data_payloads.setpoints();
        super::imu_callback::MainToImuFast {
            cfg_gen: self.imu_cfg_gen,
            events_gen: self.imu_events_gen,
            brake_current: motor_control.brake_current(),
            setpoint_board: setpoints.board(),
            setpoint_brake_tilt: setpoints.brake_tilt(),
            electrical_speed: self.all_data_payloads.electrical_speed(),
            motor_current: self.all_data_payloads.motor_current(),
            vehicle_speed: self.all_data_payloads.vehicle_speed().speed(),
            smoothed_motor_erpm: self.smoothed_motor_erpm,
            motor_current_limits: self.motor_config.motor_current_limits,
            motor_torque_constant: self.motor_torque_constant(),
            move_target: self.remote_control.move_target(),
            ride_state: self.all_data_payloads.ride_state(),
            parking_brake_mode: motor_control.parking_brake_mode(),
            traction_control: self.traction_control,
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn main_to_imu_cfg_payload(
        &self,
    ) -> super::imu_callback::MainToImuConfigPayload {
        let filter = self.serialized_config.filter();
        super::imu_callback::MainToImuConfigPayload {
            active_balance_loop_config: self.active_balance_loop_config,
            mahony_kp: filter.mahony_kp(),
            mahony_kp_roll: filter.mahony_kp_roll(),
            flywheel_offsets: self.flywheel.offsets(),
        }
    }

    #[cfg(test)]
    pub(in crate::package) fn main_to_imu_control(&self) -> super::imu_callback::MainToImuControl {
        super::imu_callback::MainToImuControl {
            fast: self.main_to_imu_fast(),
            cfg: self.main_to_imu_cfg_payload(),
            events: self.imu_events,
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn ride_telemetry_snapshot(
        &self,
    ) -> packet_response::RideTelemetrySnapshot {
        packet_response::RideTelemetrySnapshot {
            ride_data: self.all_data_payloads,
            motor_duty_raw: self.motor_duty_raw,
            remote_input: self.remote_control.input(),
            atr_accel_diff: self.atr.accel_diff,
            atr_speed_boost: self.atr.speed_boost,
            atr_transition_boost: self.atr.transition_boost,
            firmware_fault_code: self.alert_tracker.firmware_fault_code(),
            fatal_error: self.alert_tracker.fatal_error(),
            active_alert_mask: self.alert_tracker.active_alert_mask(),
            balance_reset_epoch: self.imu_events.balance_reset_epoch,
            beeper_enabled: self.serialized_config.beeper_enabled(),
        }
    }

    pub(in crate::package) fn runtime_flags_snapshot(&self) -> RuntimeFlagsSnapshot {
        let led_status = self.led_runtime_status();
        let hardware_led_mode = self.serialized_config.hardware_led_mode();
        RuntimeFlagsSnapshot::new()
            .with_controller_input_source(self.controller_input_source())
            .with_hardware_led_mode_id(hardware_led_mode.id())
            .with_internal_leds_capable(self.internal_leds_capable())
            .with_external_leds_enabled(hardware_led_mode.uses_external_leds())
            .with_lights_enabled(led_status.enabled)
            .with_headlights_enabled(led_status.headlights_enabled)
            .with_lights_cmd_ack(self.lights_cmd_ack)
            .with_running(self.is_running())
            .with_startup_configured(self.startup_configured())
            .with_bms_enabled(self.bms_enabled())
            .with_mode(self.all_data_payloads.ride_state().mode())
    }

    pub(in crate::package) fn should_publish_main_to_aux(&self) -> bool {
        self.main_to_aux_publish == AuxPublishState::Pending
            || self.has_pending_main_to_aux_command()
            || self
                .serialized_config
                .hardware_led_mode()
                .uses_internal_leds()
            || self.internal_leds.operational_is_some()
    }

    pub(in crate::package) fn ingest_aux_event(&mut self, event: super::threads::AuxEvent) {
        match event {
            super::threads::AuxEvent::MotorConfig(config) => {
                self.refresh_aux_motor_config(config);
            }
            super::threads::AuxEvent::ImuRate { rate, at } => {
                self.recalibrate_imu_frequency(rate, at);
            }
            super::threads::AuxEvent::LedHardware {
                operational,
                uses_b6,
                retry_refresh,
                confirmation_ticks,
            } => {
                self.finish_internal_led_step(InternalLedStepOutcome {
                    confirmation: confirmation_ticks.map(SystemInstant::from_ticks),
                    retry_refresh,
                    operational,
                    driver_uses_b6: uses_b6,
                });
            }
        }
    }

    #[cfg(test)]
    pub(in crate::package) fn imu_publish_cache_for_test(&self) -> TestImuPublishCache {
        (self.imu_cfg_gen, self.imu_events_gen, self.imu_sync_dirty)
    }

    #[cfg(test)]
    pub(in crate::package) fn restore_imu_publish_cache_for_test(
        &mut self,
        cache: TestImuPublishCache,
    ) {
        self.imu_cfg_gen = cache.0;
        self.imu_events_gen = cache.1;
        self.imu_sync_dirty = cache.2;
    }

    #[cfg(test)]
    pub(in crate::package) fn reset_mailbox_cursors_for_test(&mut self) {
        self.last_pending_config_seq = 0;
        self.last_applied_pending_config_gen = 0;
        self.last_rt_tune_full_gen = 0;
        self.last_bms_sample_seq = 0;
        self.main_to_aux_publish = AuxPublishState::Pending;
    }

    pub(in crate::package) fn last_pending_config_seq(&self) -> u32 {
        self.last_pending_config_seq
    }

    pub(in crate::package) fn last_applied_pending_config_gen(&self) -> u32 {
        self.last_applied_pending_config_gen
    }

    pub(in crate::package) fn record_pending_config_seq(&mut self, seq: u32) {
        self.last_pending_config_seq = seq;
    }

    pub(in crate::package) fn record_pending_config_seen(&mut self, seq: u32, generation: u32) {
        self.last_pending_config_seq = seq;
        self.last_applied_pending_config_gen = generation;
        self.active_config_dirty = true;
    }

    pub(in crate::package) fn last_rt_tune_full_gen(&self) -> u32 {
        self.last_rt_tune_full_gen
    }

    pub(in crate::package) fn record_rt_tune_full_gen(&mut self, generation: u32) {
        self.last_rt_tune_full_gen = generation;
    }

    pub(in crate::package) fn mark_alerts_dirty(&mut self) {
        self.alerts_publish = AlertsPublishState::Dirty;
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn apply_pending_config_bytes(
        &mut self,
        raw: &[u8; FLOAT_OUT_BOY_CONFIG_LEN],
        now: SystemInstant,
    ) {
        let mut candidate = FloatOutBoyConfigImage::from_raw_bytes([0; FLOAT_OUT_BOY_CONFIG_LEN]);
        if let Some(bms) = candidate.parse_into_staging(raw) {
            let _ = self.apply_pending_custom_config(&mut candidate, bms, now);
        }
    }

    pub(in crate::package) fn last_bms_sample_seq(&self) -> u32 {
        self.last_bms_sample_seq
    }

    pub(in crate::package) fn record_bms_sample_seq(&mut self, seq: u32) {
        self.last_bms_sample_seq = seq;
    }

    #[cfg(test)]
    pub(in crate::package) fn park_persistence_for_test(&mut self, now: SystemInstant) -> bool {
        self.parked_persistence
            .can_flush(self.config_can_persist_now(now, false))
    }

    pub(in crate::package) fn ingest_imu_telemetry(
        &mut self,
        tel: super::imu_callback::ImuToMainTelemetry,
    ) {
        if tel.sample_seq == 0 {
            return;
        }
        if tel.sample_seq != self.last_imu_sample_seq {
            self.last_imu_sample_seq = tel.sample_seq;
            self.imu_timeout.record_sample(tel.last_sample_ticks);
            self.all_data_payloads.balance_pitch = tel.balance_pitch;
            self.all_data_payloads.roll = tel.roll;
            self.all_data_payloads.pitch = tel.pitch;
        }
        if tel.applied_balance_reset_epoch == self.imu_events.balance_reset_epoch {
            self.all_data_payloads.balance_current = tel.balance_current;
            self.all_data_payloads.booster_torque = tel.booster_torque;
        }
        self.idle_brake
            .sync_from_imu(tel.brake_timer_ticks, tel.parking_brake_active);
        self.imu_elapsed = tel.imu_elapsed;
        self.imu_frequency = tel.imu_frequency;
        self.imu_filter_frequency = tel.imu_filter_frequency;
        self.latency_excess_ms = tel.latency_excess_ms;
    }

    pub(in crate::package) fn take_changed_imu_filter_frequency(
        &mut self,
    ) -> Option<vescpkg_rs::SampleRate> {
        if self.imu_filter_frequency == self.last_imu_filter_frequency {
            None
        } else {
            self.last_imu_filter_frequency = self.imu_filter_frequency;
            Some(self.imu_filter_frequency)
        }
    }

    pub(in crate::package) fn enqueue_tone_command(
        &mut self,
        cmd: super::imu_callback::ImuToneCommand,
    ) {
        self.imu_events.tone_seq = self.imu_events.tone_seq.wrapping_add(1);
        self.imu_events.tone_cmd = cmd;
        self.imu_sync_dirty |= IMU_SYNC_EVENTS_DIRTY;
        #[cfg(test)]
        match cmd.kind {
            super::imu_callback::ImuToneKind::None => {}
            super::imu_callback::ImuToneKind::Stop => self.test_imu.motor_control.stop_tone(),
            super::imu_callback::ImuToneKind::PlayTone => self.test_imu.motor_control.play_tone(
                cmd.frequency,
                cmd.intensity,
                self.imu_filter_frequency,
            ),
            super::imu_callback::ImuToneKind::PlayClick => self
                .test_imu
                .motor_control
                .play_click(cmd.click_current, self.imu_filter_frequency),
        }
    }

    fn motor_torque_constant(&self) -> MotorTorqueConstant {
        self.motor_config
            .motor_torque_constant
            .unwrap_or(REFLOAT_COMPAT_TORQUE_CONSTANT)
    }

    #[cfg(test)]
    pub(in crate::package) fn recorder_sample_frame_for_test(
        &self,
        timestamp: SystemInstant,
    ) -> RecorderSampleFrame {
        RecorderSampleFrame {
            timestamp,
            balance_current: self.all_data_payloads.balance_current(),
            balance_pitch: self.all_data_payloads.balance_pitch(),
            pitch: self.all_data_payloads.pitch(),
            imu_elapsed: self.imu_elapsed,
            imu_frequency: self.imu_frequency,
            latency_excess_ms: self.latency_excess_ms,
        }
    }

    /// Build app-data state from the current all-data payload snapshot.
    #[must_use]
    #[cfg(test)]
    pub(crate) fn new(all_data_payloads: RideData) -> Self {
        Self {
            all_data_payloads,
            ..Self::default()
        }
    }

    pub(in crate::package) fn refresh_controller_input(
        &mut self,
        sample: remote_control::ControllerInputSnapshot,
        now: SystemInstant,
        elapsed_since_sample: VescSeconds,
    ) {
        // C map: cutoff `remote_input` gives command input priority for 0.5 s,
        // selects UART/PPM, rejects samples at 0.5 s, then applies physical
        // deadband, move-idle, and tilt-inversion behavior.
        // A config change between source selection and this commit makes the
        // sample stale. Treat it as an unavailable physical input so the
        // previous source's input and move target are cleared. The remote
        // command priority check in `refresh_physical_input` still applies.
        // Advance input age from its high-resolution timer anchor through
        // this commit so lock wait time can expire the sample.
        let raw = if sample.source() == self.controller_input_source() {
            sample.raw_at(elapsed_since_sample)
        } else {
            None
        };
        self.remote_control.refresh_physical_input(
            raw,
            now,
            self.disengage_ticks,
            &self.serialized_config,
        );
    }

    pub(in crate::package) fn controller_input_source(
        &self,
    ) -> remote_control::ControllerInputSource {
        match self.serialized_config.input_tilt_remote_type() {
            1 => remote_control::ControllerInputSource::Remote,
            2 => remote_control::ControllerInputSource::Ppm,
            _ => remote_control::ControllerInputSource::Disabled,
        }
    }

    /// Build startup state and apply the config persisted by firmware.
    ///
    /// Upstream `data_init` reads EEPROM and falls back to generated defaults
    /// at `third_party/float-out-boy/src/main.c:1160-1185`.
    #[cfg(test)]
    pub(super) fn from_persisted_config(all_data_payloads: RideData) -> Self {
        let mut state = Self::new(all_data_payloads);
        let mut local = MainLoopLocalState::for_state(&state);
        let now = vescpkg_rs::test_support::with_firmware_effects(|effects| {
            effects.firmware().clock().now()
        });
        state.load_persisted_config_on_main_thread(&mut local, now);
        state.configure_loaded_config_on_main_thread();
        state
    }

    pub(in crate::package) fn refresh_aux_motor_config(&mut self, config: MotorConfigSnapshot) {
        self.motor_config = config;
    }

    pub(crate) fn record_bms_sample(&mut self, sample: BmsSample) {
        self.bms.record_sample(sample);
    }

    pub(crate) const fn bms_enabled(&self) -> bool {
        self.bms.enabled()
    }

    pub(crate) fn alert_beeper(&mut self, alert: FloatOutBoyBeeperAlert) {
        self.beeper.alert(alert);
    }

    pub(crate) fn force_beeper_on(&mut self) {
        self.beeper.on(true);
    }

    pub(crate) fn release_beeper(&mut self) {
        self.beeper.off(false);
    }

    pub(crate) fn tick_beeper_at(&mut self, now: SystemInstant) -> Option<FloatOutBoyBeeperLevel> {
        self.beeper.tick_at(now)
    }

    #[cfg(test)]
    pub(crate) fn tick_beeper(&mut self) -> Option<FloatOutBoyBeeperLevel> {
        self.beeper.tick()
    }

    pub(crate) fn take_beeper_level(&mut self) -> Option<FloatOutBoyBeeperLevel> {
        self.beeper.take_level()
    }

    pub(in crate::package) fn should_configure_beeper_on_startup(&self) -> bool {
        let uses_ppm_input = self.serialized_config.input_tilt_remote_type() == 2;
        !self.leds_reserve_ppm() && (!uses_ppm_input || self.serialized_config.beeper_enabled())
    }

    pub(in crate::package) fn take_beeper_configuration_request(
        &self,
        local: &mut MainLoopLocalState,
    ) -> bool {
        let uses_ppm_input = self.serialized_config.input_tilt_remote_type() == 2;
        // write_digital sets the mode on every edge, so suppress even a
        // pending low level while the LED timer owns the shared pad.
        if self.leds_reserve_ppm() {
            local.beeper_pin_configured = false;
            return false;
        }
        if local.beeper_pin_configured
            || (uses_ppm_input && !self.serialized_config.beeper_enabled())
        {
            return false;
        }
        local.beeper_pin_configured = true;
        true
    }

    /// Recompute the BMS fault mask before control-loop state selection.
    ///
    /// C map: `bms_update` runs immediately before state logic at
    /// `third_party/float-out-boy/src/main.c:824-831`.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(crate) fn refresh_bms_runtime_state(&mut self, system_time_ticks: SystemInstant) {
        self.bms.refresh(system_time_ticks);
    }

    #[cfg(test)]
    pub(crate) fn bms_sample_for_test(&self) -> BmsSample {
        self.bms.sample()
    }

    #[cfg(test)]
    pub(crate) fn bms_faults_for_test(&self) -> vescpkg_rs::BmsFaults {
        self.bms.faults()
    }

    pub(in crate::package) fn is_running(&self) -> bool {
        self.all_data_payloads.ride_state().run_state() == FloatOutBoyRunState::Running
    }

    #[cfg(test)]
    #[must_use]
    pub(crate) const fn all_data_payloads(&self) -> RideData {
        self.all_data_payloads
    }

    #[cfg(test)]
    pub(in crate::package) const fn remote_input_for_test(&self) -> SignedRatio {
        self.remote_control.input()
    }

    #[cfg(test)]
    pub(in crate::package) fn remote_move_target_for_test(&self) -> Option<vescpkg_rs::Speed> {
        self.remote_control.move_target_for_test()
    }

    #[cold]
    #[inline(never)]
    fn play_motor_click(&mut self) {
        let startup = self.serialized_config.startup();
        self.enqueue_tone_command(super::imu_callback::ImuToneCommand::play_click(
            startup.click_current(),
        ));
    }

    /// Apply motor control for the current run state.
    #[cfg(test)]
    pub fn apply_motor_control(
        &mut self,
        motor: &impl MotorOutput,
        run_state: FloatOutBoyRunState,
        system_time_ticks: SystemInstant,
        requested_current: Option<MotorCurrent>,
    ) -> bool {
        let config = self.serialized_config.motor_control();
        let applied = self.test_imu.motor_control.apply(
            motor,
            run_state,
            self.smoothed_motor_erpm,
            system_time_ticks,
            (config.parking_brake_mode(), config.brake_current()),
            requested_current,
        );
        self.idle_brake
            .set_brake_timer_ticks(self.test_imu.motor_control.brake_timer_ticks());
        applied
    }

    // Flywheel uses the calibrated pitch directly. Other modes use the balance filter pitch.
    fn control_attitude(
        &self,
        mode: FloatOutBoyMode,
        pitch: Angle,
        roll: Angle,
    ) -> (Angle, Angle, Angle) {
        if mode == FloatOutBoyMode::Flywheel {
            let (pitch, roll) = self.flywheel_attitude(mode, pitch, roll);
            (pitch, roll, pitch)
        } else {
            (pitch, roll, self.all_data_payloads.balance_pitch)
        }
    }

    #[cfg(test)]
    pub(in crate::package) fn handle_imu_callback_sample(
        &mut self,
        sample: ImuReadSample,
        imu_ready: bool,
        attitude: (Angle, Angle),
        sampled_at: vescpkg_rs::HighResInstant,
        clock: vescpkg_rs::FirmwareClock,
        motor: &impl MotorOutput,
    ) -> Option<(SystemInstant, RecorderSampleFrame)> {
        let control = self.main_to_imu_control();
        self.test_imu.apply_control(&control);
        let (accepted, now, frame) = self
            .test_imu
            .handle_callback_sample(sample, imu_ready, attitude, sampled_at, clock, motor);
        self.ingest_imu_telemetry(frame);
        accepted.then(|| (now, RecorderSampleFrame::from_imu(now, frame)))
    }

    pub(in crate::package) fn accept_imu_callback_sample(
        sample_age: vescpkg_rs::VescSeconds,
    ) -> bool {
        (0.0..IMU_TIMEOUT.as_seconds()).contains(&sample_age.as_seconds())
    }

    #[cfg(test)]
    pub(crate) fn handle_imu_control_sample(
        &mut self,
        sample: ImuReadSample,
        imu: &impl Imu,
        motor: &impl MotorOutput,
        now: SystemInstant,
    ) {
        self.handle_imu_control_sample_with_inputs(sample, imu.pitch(), imu.roll(), motor, now);
    }

    #[cfg(test)]
    fn balance_loop(&self) -> LoopState {
        self.test_imu.balance_loop()
    }

    fn set_balance_loop(&mut self, balance: LoopState) {
        self.all_data_payloads.balance_current = balance.balance_current;
        self.all_data_payloads.booster_torque = balance.booster_torque;
        if balance == LoopState::default() {
            self.imu_events.balance_reset_epoch =
                self.imu_events.balance_reset_epoch.wrapping_add(1);
            self.imu_sync_dirty |= IMU_SYNC_EVENTS_DIRTY;
        }
        #[cfg(test)]
        self.test_imu.set_balance_loop(balance);
    }

    #[cfg(test)]
    pub(in crate::package) fn handle_imu_control_sample_with_inputs(
        &mut self,
        sample: ImuReadSample,
        imu_pitch: Angle,
        imu_roll: Angle,
        motor: &impl MotorOutput,
        now: SystemInstant,
    ) {
        let control = self.main_to_imu_control();
        self.test_imu.apply_control(&control);
        let frame = self
            .test_imu
            .run_control_sample_cached(sample, imu_pitch, imu_roll, motor, now);
        self.ingest_imu_telemetry(frame);
    }

    pub(crate) fn initialize_frequency_tracking(
        &mut self,
        imu_frequency: vescpkg_rs::SampleRate,
        now: SystemInstant,
    ) -> vescpkg_rs::SampleRate {
        self.main_frequency_tracker = frequency_tracker::FrequencyTracker::new(
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE,
            now,
            frequency_tracker::TRACKING_POLICY,
        );
        let start = frequency_tracker::imu_start_frequency(imu_frequency);
        self.imu_events.configured_imu_rate = imu_frequency;
        self.imu_events.imu_rate_update = super::imu_callback::ImuRateUpdate::Initialize;
        self.imu_events.imu_rate_now = now;
        self.imu_events.imu_rate_epoch = self.imu_events.imu_rate_epoch.wrapping_add(1);
        self.imu_sync_dirty |= IMU_SYNC_EVENTS_DIRTY;
        self.imu_frequency = start;
        self.imu_filter_frequency = start;
        self.last_imu_filter_frequency = start;
        #[cfg(test)]
        {
            self.test_imu.imu_frequency = frequency_tracker::FrequencyTracker::new(
                start,
                now,
                frequency_tracker::TRACKING_POLICY,
            );
            self.test_imu.balance_filter_accel_smoothing =
                frequency_tracker::balance_filter_accel_smoothing(start);
        }
        start
    }

    pub(crate) fn recalibrate_imu_frequency(
        &mut self,
        configured: vescpkg_rs::SampleRate,
        now: SystemInstant,
    ) {
        if configured == self.imu_events.configured_imu_rate {
            return;
        }
        let start = frequency_tracker::imu_start_frequency(configured);
        self.imu_events.configured_imu_rate = configured;
        self.imu_events.imu_rate_update = super::imu_callback::ImuRateUpdate::Recalibrate;
        self.imu_events.imu_rate_now = now;
        self.imu_events.imu_rate_epoch = self.imu_events.imu_rate_epoch.wrapping_add(1);
        self.imu_sync_dirty |= IMU_SYNC_EVENTS_DIRTY;
        self.imu_frequency = start;
        self.imu_filter_frequency = start;
        #[cfg(test)]
        {
            self.test_imu.imu_frequency.recalibrate(start, now);
        }
    }

    pub(super) fn reconfigure_main_loop_filters(&mut self, frequency: vescpkg_rs::SampleRate) {
        self.main_filters_state = MainFiltersState::Dirty;
        self.remote_control.configure_input_tilt(
            self.serialized_config
                .balance()
                .remote_filter_time_constant(),
            frequency,
        );
    }

    pub(crate) fn check_frequency_tracking(
        &mut self,
        running: bool,
        now: SystemInstant,
    ) -> Option<vescpkg_rs::SampleRate> {
        if let Some(frequency) =
            self.main_frequency_tracker
                .check(running, now, frequency_tracker::TRACKING_POLICY)
        {
            self.reconfigure_main_loop_filters(frequency);
        }
        self.imu_events.imu_check_state = if running {
            super::imu_callback::ImuCheckState::Running
        } else {
            super::imu_callback::ImuCheckState::Stopped
        };
        self.imu_events.imu_check_now = now;
        self.imu_events.imu_check_epoch = self.imu_events.imu_check_epoch.wrapping_add(1);
        self.imu_sync_dirty |= IMU_SYNC_EVENTS_DIRTY;
        #[cfg(test)]
        {
            let imu_frequency =
                self.test_imu
                    .imu_frequency
                    .check(running, now, frequency_tracker::TRACKING_POLICY);
            if let Some(frequency) = imu_frequency {
                self.test_imu.balance_filter_accel_smoothing =
                    frequency_tracker::balance_filter_accel_smoothing(frequency);
                self.imu_filter_frequency = frequency;
                self.last_imu_filter_frequency = frequency;
            }
            self.imu_frequency = self.test_imu.imu_frequency.frequency();
            self.imu_elapsed = self.test_imu.imu_frequency.elapsed();
            imu_frequency
        }
        #[cfg(not(test))]
        {
            self.take_changed_imu_filter_frequency()
        }
    }

    pub(crate) fn initialize_imu_timeout(&mut self, now: SystemInstant) {
        self.imu_timeout.init(now);
    }

    pub(super) const fn resolve_alert_beep_reason(
        &self,
        fallback: crate::protocol::FloatOutBoyBeepReason,
    ) -> crate::protocol::FloatOutBoyBeepReason {
        if self.alert_tracker.firmware_fault_active() {
            crate::protocol::FloatOutBoyBeepReason::FirmwareFault
        } else if self
            .alert_tracker
            .is_alert_active(alerts::IMU_TIMEOUT_ALERT_ID)
        {
            crate::protocol::FloatOutBoyBeepReason::Error
        } else {
            fallback
        }
    }

    fn check_imu_timeout(
        &mut self,
        motor: &impl MotorOutput,
        now: SystemInstant,
    ) -> Option<DataRecorderTrigger> {
        let mut recorder_trigger = None;
        let timed_out = self.imu_timeout.check(now);
        if timed_out {
            let ride_state = self.all_data_payloads.ride_state();
            if ride_state.run_state() == FloatOutBoyRunState::Running {
                self.all_data_payloads.set_ride_state(
                    ride_state
                        .with_run_state(FloatOutBoyRunState::Ready)
                        .with_stop_condition(FloatOutBoyStopCondition::ImuTimeout)
                        .with_wheelslip(FloatOutBoyWheelSlipState::None),
                );
                self.disengage_ticks = now;
                recorder_trigger = Some(DataRecorderTrigger::Stop);
                config_storage::refresh_disabled_state(self);
            }
            let updated_ride_state = self.all_data_payloads.ride_state();
            if updated_ride_state.run_state() != FloatOutBoyRunState::Disabled {
                let motor_cfg = self.serialized_config.motor_control();
                let _ = self.idle_brake.apply(
                    motor,
                    self.smoothed_motor_erpm.abs(),
                    updated_ride_state.run_state(),
                    motor_cfg.parking_brake_mode(),
                    vescpkg_rs::BrakeCurrent::new(motor_cfg.brake_current().current()),
                    now,
                );
            }
        }
        let was_active = self
            .alert_tracker
            .is_alert_active(alerts::IMU_TIMEOUT_ALERT_ID);
        self.alert_tracker
            .record_alert(alerts::IMU_TIMEOUT_ALERT_ID, timed_out, now);
        if timed_out != was_active {
            self.alerts_publish = AlertsPublishState::Dirty;
        }
        recorder_trigger
    }

    pub(crate) fn initialize_balance_filter(&mut self, orientation: vescpkg_rs::ImuOrientation) {
        // C map: `data_init` initializes the Float Out Boy filter from VESC's live
        // quaternion through `balance_filter_init` before thread startup at
        // `third_party/float-out-boy/src/main.c:1168-1171` and
        // `third_party/float-out-boy/src/balance_filter.c:53-61`.
        self.imu_events.filter_init_orientation = orientation;
        self.imu_events.filter_init_epoch = self.imu_events.filter_init_epoch.wrapping_add(1);
        self.imu_sync_dirty |= IMU_SYNC_EVENTS_DIRTY;
        let filter_instance = BalanceFilter::from_orientation(orientation);
        self.all_data_payloads.balance_pitch = filter_instance.pitch();
        #[cfg(test)]
        {
            self.test_imu.balance_filter = filter_instance;
            let filter = self.serialized_config.filter();
            self.test_imu
                .balance_filter
                .configure(filter.mahony_kp(), filter.mahony_kp_roll());
            self.test_imu.balance_filter_accel_smoothing =
                frequency_tracker::balance_filter_accel_smoothing(
                    self.test_imu.imu_frequency.filter_frequency(),
                );
        }
    }

    #[cfg(test)]
    pub(in crate::package) fn test_imu_core_for_test(&self) -> super::imu_callback::ImuCore {
        self.test_imu.clone()
    }

    #[cfg(test)]
    pub(in crate::package) fn set_test_imu_core_for_test(
        &mut self,
        core: super::imu_callback::ImuCore,
    ) {
        self.test_imu = core;
    }

    #[cfg(test)]
    pub(crate) fn set_balance_filter_for_test(&mut self, balance_filter: BalanceFilter) {
        self.imu_events.filter_init_orientation = balance_filter.orientation();
        self.imu_events.filter_init_epoch = self.imu_events.filter_init_epoch.wrapping_add(1);
        self.imu_sync_dirty |= IMU_SYNC_EVENTS_DIRTY;
        self.all_data_payloads.balance_pitch = balance_filter.pitch();
        self.test_imu.balance_filter = balance_filter;
    }

    #[cfg(test)]
    pub(crate) const fn configured_mahony_gains_for_test(
        &self,
    ) -> (vescpkg_rs::MahonyPitchGain, vescpkg_rs::MahonyRollGain) {
        self.test_imu.balance_filter.configured_gains()
    }

    #[cfg(test)]
    pub(crate) fn lcm_hardware_mode_for_test(&self) -> crate::leds::FloatOutBoyLedMode {
        self.serialized_config.hardware_led_mode()
    }

    pub(super) fn refresh_idle_epoch(&mut self, now: SystemInstant) {
        self.idle_ticks = now;
    }

    pub(super) fn refresh_running_epochs(&mut self, now: SystemInstant) {
        self.parked_persistence.retry_failed();
        self.disengage_ticks = now;
        self.idle_ticks = now;
    }

    pub(super) fn initialize_shared_time_epochs(&mut self, now: SystemInstant) {
        // Refloat fixed its 1.2.1 tick/second mismatch in `f727e1d` so the
        // startup disengage epoch is actually one minute old.
        let one_minute_ago = now.wrapping_sub(TickDuration::saturating_from_secs(60));
        self.disengage_ticks = one_minute_ago;
        self.idle_brake.sync_from_imu(one_minute_ago, false);
        self.refresh_idle_epoch(now);
        self.bms.initialize_start_epoch(now);
        self.beeper.sync_clock(now);
    }

    #[cfg(test)]
    pub(super) fn initialize_time_epochs(
        &mut self,
        local: &mut MainLoopLocalState,
        now: SystemInstant,
    ) {
        local.engage_ticks = now;
        local.idle_voltage = BatteryVoltage::default();
        local.last_idle_ticks = now;
        self.initialize_shared_time_epochs(now);
    }

    pub(super) fn record_engage(
        &mut self,
        local: &mut MainLoopLocalState,
        now: SystemInstant,
    ) -> DataRecorderTrigger {
        self.play_motor_click();
        local.engage_ticks = now;
        local.idle_voltage = BatteryVoltage::default();
        local.last_idle_ticks = self.idle_ticks;
        local.faults.reset_on_engage(now);
        DataRecorderTrigger::Start
    }

    pub(super) fn record_fault_stop(
        &mut self,
        local: &mut MainLoopLocalState,
        now: SystemInstant,
        stop_condition: Option<FloatOutBoyStopCondition>,
        darkride_active: bool,
        flywheel_footpad_pressed: bool,
    ) -> DataRecorderTrigger {
        self.play_motor_click();
        self.disengage_ticks = now;
        local
            .faults
            .record_stop(now, stop_condition, darkride_active);
        self.flywheel.latch_abort(flywheel_footpad_pressed);
        DataRecorderTrigger::Stop
    }

    #[cfg(test)]
    pub(super) fn apply_config_runtime_state(&mut self) {
        self.bms
            .configure(self.serialized_config.bms().monitoring_config());
        config_storage::apply_beeper_and_disabled(self);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn refresh_led_config_runtime_state(&mut self) {
        config_storage::refresh_leds(self);
    }

    fn led_runtime_status(&self) -> crate::leds::FloatOutBoyLedRuntimeStatus {
        crate::leds::FloatOutBoyLedRuntimeStatus {
            enabled: self
                .led_runtime_overrides
                .enabled
                .unwrap_or_else(|| self.serialized_config.leds_enabled()),
            headlights_enabled: self
                .led_runtime_overrides
                .headlights_enabled
                .unwrap_or_else(|| self.serialized_config.headlights_enabled()),
        }
    }

    // Keep the large configuration copy out of the per-frame ARM path.
    #[cfg(test)]
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn effective_led_effects(&self) -> Option<crate::leds::FloatOutBoyLedsConfig> {
        let mut config = self.serialized_config.led_effects()?;
        let status = self.led_runtime_status();
        config.on = status.enabled;
        config.headlights_on = status.headlights_enabled;
        Some(config)
    }

    fn set_led_runtime_overrides(
        &mut self,
        enabled: Option<bool>,
        headlights_enabled: Option<bool>,
    ) {
        self.led_runtime_overrides.enabled = enabled.or(self.led_runtime_overrides.enabled);
        self.led_runtime_overrides.headlights_enabled =
            headlights_enabled.or(self.led_runtime_overrides.headlights_enabled);
        config_storage::refresh_led_effects(self);
    }

    /// Refresh the source-backed runtime slices that Float Out Boy updates near the
    /// top of `float_out_boy_thd`.
    ///
    /// C map: Float Out Boy v1.2.1 `imu_ref_callback` starts at `third_party/float-out-boy/src/main.c:760`.
    ///
    /// Upstream applies `configure(d)` before runtime work at
    /// `third_party/float-out-boy/src/main.c:184-191`, updates IMU at `third_party/float-out-boy/src/main.c:775`, motor data at
    /// `third_party/float-out-boy/src/main.c:796`, and performs the `STATE_STARTUP` -> `STATE_READY`
    /// gate at `third_party/float-out-boy/src/main.c:833-838`.
    fn update_alert_tracker(&mut self, fault: vescpkg_rs::FirmwareFault, now: SystemInstant) {
        let prev = (
            self.alert_tracker.active_alert_mask(),
            self.alert_tracker.firmware_fault_code(),
            self.alert_tracker.fatal_error(),
        );
        self.alert_tracker
            .update(fault, now, self.serialized_config.persistent_fatal_error());
        if (
            self.alert_tracker.active_alert_mask(),
            self.alert_tracker.firmware_fault_code(),
            self.alert_tracker.fatal_error(),
        ) != prev
        {
            self.alerts_publish = AlertsPublishState::Dirty;
        }
    }

    #[cfg(test)]
    pub(in crate::package) fn refresh_runtime_state(
        &mut self,
        local: &mut MainLoopLocalState,
        telemetry: &impl MotorTelemetry,
        imu: &impl Imu,
        system_time_ticks: SystemInstant,
    ) {
        self.apply_config_runtime_state();
        self.refresh_motor_runtime_state(local, telemetry);
        self.update_alert_tracker(telemetry.firmware_fault(), system_time_ticks);
        let _ = self.refresh_imu_runtime_state(local, telemetry, imu, system_time_ticks);
    }

    #[cfg(test)]
    #[expect(
        clippy::too_many_arguments,
        reason = "test entry point mirrors main-loop inputs plus worker-owned state"
    )]
    pub(in crate::package) fn refresh_main_loop_runtime_state(
        &mut self,
        local: &mut MainLoopLocalState,
        telemetry: &impl MotorTelemetry,
        imu: &impl Imu,
        motor: &impl MotorOutput,
        footpad_adc1: AdcVoltage,
        footpad_adc2: AdcVoltage,
        system_time_ticks: SystemInstant,
    ) -> Option<RestoreKind> {
        if !self.motor_config.initialized {
            let settings = vescpkg_rs::test_support::with_firmware_effects(|effects| {
                effects.firmware().settings()
            });
            self.refresh_motor_config_runtime_state(telemetry, settings);
        }
        let (restore_kind, foc_audio, _) = self.refresh_main_loop_runtime_state_elapsed(
            local,
            &MainSample {
                telemetry: motor_runtime::snapshot_motor_runtime(telemetry),
                footpads: (footpad_adc1, footpad_adc2),
                elapsed: crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
            },
            imu,
            motor,
            system_time_ticks,
        );
        if let Some(command) = foc_audio {
            vescpkg_rs::test_support::with_firmware_effects(|effects| {
                command.apply(effects.firmware().audio());
            });
        }
        restore_kind
    }

    pub(super) fn refresh_main_loop_runtime_state_elapsed(
        &mut self,
        local: &mut MainLoopLocalState,
        sample: &MainSample,
        imu: &impl Imu,
        motor: &impl MotorOutput,
        system_time_ticks: SystemInstant,
    ) -> (
        Option<RestoreKind>,
        Option<HapticAudioCommand>,
        Option<DataRecorderTrigger>,
    ) {
        let telemetry = &sample.telemetry;
        let elapsed = sample.elapsed;
        let footpads = sample.footpads;
        self.main_frequency_tracker.update(elapsed);
        local.configure_if_needed(self);
        // Keep the ARM refresh phases in separate frames so LTO cannot merge
        // their independent stack use inside VESC's fixed thread working area.
        motor_runtime::refresh(
            self,
            &mut local.motor_kinematics,
            &mut local.motor_current_filter,
            telemetry,
            elapsed,
        );
        let foc_audio = self.refresh_haptic_runtime_state(local, system_time_ticks);
        self.update_alert_tracker(telemetry.firmware_fault, system_time_ticks);
        let timeout_trigger = self.check_imu_timeout(motor, system_time_ticks);
        self.refresh_footpad_runtime_state(footpads.0, footpads.1);
        let imu_snapshot = ImuRuntimeSnapshot::sample(imu);
        let konami_restore = self.refresh_konami_runtime_state(
            local,
            imu_snapshot.pitch,
            imu_snapshot.roll,
            system_time_ticks,
        );
        self.refresh_charging_runtime_state(system_time_ticks);
        self.refresh_bms_runtime_state(system_time_ticks);
        let (imu_restore, imu_trigger) = imu_runtime::refresh(
            self,
            local,
            telemetry,
            &imu_snapshot,
            system_time_ticks,
            elapsed,
        );
        let restore_kind = konami_restore.or(imu_restore.then_some(RestoreKind::Flywheel));
        (restore_kind, foc_audio, imu_trigger.or(timeout_trigger))
    }

    fn refresh_konami_runtime_state(
        &mut self,
        local: &mut MainLoopLocalState,
        current_pitch: Angle,
        current_roll: Angle,
        system_time_ticks: SystemInstant,
    ) -> Option<RestoreKind> {
        let ride_state = self.all_data_payloads.ride_state();
        if ride_state.run_state() != FloatOutBoyRunState::Ready {
            return None;
        }
        // C refreshes `d->imu.pitch` before entering the READY Konami branch at
        // `third_party/float-out-boy/src/main.c:775,947-953`.
        let footpad = self.all_data_payloads.footpad().state();
        if ride_state.mode() == FloatOutBoyMode::Flywheel
            && self
                .flywheel
                .should_stop(footpad != FloatOutBoyFootpadState::None)
        {
            return None;
        }

        let restore_kind = if ride_state.mode() != FloatOutBoyMode::Flywheel
            && local
                .konami
                .flywheel
                .check_flywheel(current_pitch, footpad, system_time_ticks)
        {
            self.start_internal_led_confirmation(system_time_ticks);
            // C map: `main.c:85-89` and `main.c:945-949`; this is the same
            // armed default flywheel command used by the native handler.
            self.prepare_flywheel_request_at(
                FloatOutBoyFlywheelRequest::konami_start(),
                Some((current_pitch, current_roll)),
            )
        } else {
            None
        };

        if self.serialized_config.hardware_led_mode() == crate::leds::FloatOutBoyLedMode::Off {
            return restore_kind;
        }
        let status = self.led_runtime_status();
        if !status.headlights_enabled
            && local.konami.headlights_on.check(footpad, system_time_ticks)
        {
            self.start_internal_led_confirmation(system_time_ticks);
            self.set_led_runtime_overrides(None, Some(true));
        }
        if status.headlights_enabled
            && local
                .konami
                .headlights_off
                .check(footpad, system_time_ticks)
        {
            self.start_internal_led_confirmation(system_time_ticks);
            self.set_led_runtime_overrides(None, Some(false));
        }
        restore_kind
    }

    pub(super) fn handle_remote_command(&mut self, now: SystemInstant, payload: &[u8]) -> bool {
        self.remote_control.handle_command(
            now,
            self.disengage_ticks,
            self.serialized_config.remote().max_move_speed(),
            payload,
        )
    }

    pub(super) fn current_saturations(&self) -> (f32, f32) {
        let unbounded_saturation = |current: Current, limit: Current| -> f32 {
            let limit = limit.abs();
            if limit.is_positive() {
                (current.abs() / limit).max(0.0)
            } else {
                0.0
            }
        };
        let payloads = &self.all_data_payloads;
        let motor_config = &self.motor_config;
        let filtered_current = payloads.filtered_motor_current().current();
        let motor_limit = motor_config
            .motor_current_limits
            .for_current(payloads.motor_current().current());
        let motor_saturation = unbounded_saturation(filtered_current, motor_limit.current());
        let battery_current = payloads.battery_current().current();
        let battery_limit = motor_config
            .battery_current_limits
            .for_current(battery_current);
        let battery_saturation = unbounded_saturation(battery_current, battery_limit.current());
        (motor_saturation, battery_saturation)
    }

    #[cfg(test)]
    pub(in crate::package) fn refresh_motor_runtime_state(
        &mut self,
        local: &mut MainLoopLocalState,
        telemetry: &impl MotorTelemetry,
    ) {
        if !self.motor_config.initialized {
            let settings = vescpkg_rs::test_support::with_firmware_effects(|effects| {
                effects.firmware().settings()
            });
            self.refresh_motor_config_runtime_state(telemetry, settings);
        }
        let snapshot = motor_runtime::snapshot_motor_runtime(telemetry);
        self.refresh_motor_runtime_state_elapsed(
            local,
            &snapshot,
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
        );
    }

    #[cfg(test)]
    pub(in crate::package) fn refresh_motor_runtime_state_elapsed(
        &mut self,
        local: &mut MainLoopLocalState,
        telemetry: &MotorRuntimeSnapshot,
        elapsed: vescpkg_rs::VescSeconds,
    ) {
        local.configure_if_needed(self);
        motor_runtime::refresh(
            self,
            &mut local.motor_kinematics,
            &mut local.motor_current_filter,
            telemetry,
            elapsed,
        );
    }

    pub(crate) fn refresh_motor_config_runtime_state(
        &mut self,
        telemetry: &impl MotorTelemetry,
        settings: vescpkg_rs::FirmwareSettings,
    ) {
        motor_runtime::refresh_config(self, telemetry, settings);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(crate) fn refresh_footpad_runtime_state(&mut self, adc1: AdcVoltage, adc2: AdcVoltage) {
        footpad_runtime::refresh(self, adc1, adc2);
    }

    #[cfg(test)]
    fn refresh_imu_runtime_state(
        &mut self,
        local: &mut MainLoopLocalState,
        telemetry: &impl MotorTelemetry,
        imu: &impl Imu,
        system_time_ticks: SystemInstant,
    ) -> bool {
        let snapshot = motor_runtime::snapshot_motor_runtime(telemetry);
        imu_runtime::refresh(
            self,
            local,
            &snapshot,
            &ImuRuntimeSnapshot::sample(imu),
            system_time_ticks,
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
        )
        .0
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn refresh_charging_runtime_state(&mut self, system_time_ticks: SystemInstant) {
        charging::timeout(
            &mut self.all_data_payloads,
            system_time_ticks,
            self.charging_ticks,
        );
    }

    pub(super) fn handle_charging_state_command(
        &mut self,
        now: SystemInstant,
        payload: &[u8],
    ) -> bool {
        if charging::handle_command(&mut self.all_data_payloads, payload) {
            self.charging_ticks = now;
            true
        } else {
            false
        }
    }
}

#[cfg(test)]
impl Default for FloatOutBoyPackageState {
    fn default() -> Self {
        Self::default_test_value()
    }
}

#[cfg(test)]
mod config_tests;
#[cfg(test)]
mod flywheel_tests;
#[cfg(test)]
mod footpad_tests;
#[cfg(test)]
mod motor_control_tests;
#[cfg(test)]
mod ready_darkride_tests;
#[cfg(test)]
mod ready_tests;

#[cfg(test)]
mod fault_timer_tests {
    use super::*;

    #[test]
    fn fault_timers_reset_all_on_engage_and_gate_dirty_landing_window() {
        let mut timers = FaultTimers::default();
        let engage_at = SystemInstant::from_ticks(20_000);
        timers.reset_on_engage(engage_at);
        assert_eq!(timers.switch, engage_at);
        assert_eq!(timers.switch_half, engage_at);
        assert_eq!(timers.angle_pitch, engage_at);
        assert_eq!(timers.angle_roll, engage_at);

        let darkride_stop = SystemInstant::from_ticks(30_000);
        timers.record_stop(
            darkride_stop,
            Some(FloatOutBoyStopCondition::SwitchFull),
            true,
        );
        assert_eq!(timers.angle_pitch, engage_at);

        let upright_stop = SystemInstant::from_ticks(40_000);
        timers.record_stop(
            upright_stop,
            Some(FloatOutBoyStopCondition::SwitchFull),
            false,
        );
        assert_eq!(timers.angle_pitch, upright_stop);
        assert!(timers.dirty_landing_window_open(
            SystemInstant::from_ticks(50_000),
            FloatOutBoyStopCondition::SwitchFull,
        ));
        assert!(!timers.dirty_landing_window_open(
            SystemInstant::from_ticks(50_001),
            FloatOutBoyStopCondition::SwitchFull,
        ));
    }
}
