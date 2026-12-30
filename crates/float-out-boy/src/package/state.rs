use crate::balance::{BalanceFilter, LoopConfig, LoopInput, LoopState, PidState};
use crate::beeper::{FloatOutBoyBeeper, FloatOutBoyBeeperAlert, FloatOutBoyBeeperLevel};
use crate::config::FloatOutBoyConfigImage;
use crate::motor_torque::{MotorTorqueConstant, REFLOAT_COMPAT_TORQUE_CONSTANT};
#[cfg(test)]
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use crate::protocol::{
    FloatOutBoyBeepReason, FloatOutBoyChargingState, FloatOutBoyFootpadSample,
    FloatOutBoyFootpadState, FloatOutBoyMode, FloatOutBoyRealtimeAtrAccelerationDiff,
    FloatOutBoyRealtimeAtrSpeedBoost, FloatOutBoyRealtimeControlLatency,
    FloatOutBoyRealtimeLiveValues, FloatOutBoyRealtimeMotorCurrents,
    FloatOutBoyRealtimeRuntimeSetpoints, FloatOutBoyRideState, FloatOutBoyRunState,
    FloatOutBoySetpointAdjustment, FloatOutBoyStopCondition, FloatOutBoyWheelSlipState,
};
use vescpkg_rs::{
    AdcVoltage, Angle, BatteryCurrent, BatteryVoltage, BmsSample, Current, DirectionalMotorCurrent,
    DutyCycle, ElectricalSpeed, MotorCurrent, MotorTorque, OdometerMeters, Ratio, Rpm,
    SystemInstant, TickDuration, VehicleSpeed, VescSeconds,
};
use vescpkg_rs::{FirmwareMotorOutput, FirmwareMotorTelemetry, Imu, ImuReadSample, ReadToken};
#[cfg(test)]
use vescpkg_rs::{FirmwareVersion, SignedRatio};

mod alerts;
#[cfg(test)]
mod balance_tests;
#[cfg(test)]
pub(in crate::package) mod bms_runtime;
#[cfg(not(test))]
mod bms_runtime;
mod charging;
mod config_runtime;
mod config_storage;
pub(in crate::package) use config_storage::PreparedConfigRestore;
mod darkride;
mod data_recorder;
#[cfg(test)]
mod data_recorder_tests;
mod flywheel;
mod footpad_runtime;
mod frequency_tracker;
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
mod remote_control;
mod reverse_stop;
#[cfg(test)]
mod reverse_stop_tests;
mod ride_modifiers;
#[cfg(test)]
mod runtime_tests;
mod transition;
#[cfg(test)]
mod transition_tests;
mod tuning;
#[cfg(test)]
mod tuning_tests;

pub(in crate::package) use alerts::{ALERTS_RESPONSE_CAPACITY, encode_alerts_list};
use config_storage::DeferredConfigPersistence;
#[cfg(test)]
pub(in crate::package) use config_storage::load_persisted_config;
pub(in crate::package) use config_storage::{
    FloatOutBoyConfigLoadOutcome, load_persisted_config_into, migrate_legacy_firmware_imu_settings,
    store_persisted_config,
};
use darkride::DarkRide;
use data_recorder::FloatOutBoyDataRecorder;
pub(in crate::package) use data_recorder::{
    DATA_RESPONSE_CAPACITY, DATA_RESPONSE_HEADER_LEN, DataRecorderReplySnapshot,
    DataRecorderSampleSnapshot, DataRecorderTrigger,
};
use flywheel::{FloatOutBoyFlywheelRequest, FloatOutBoyFlywheelRuntime};
pub(in crate::package) use haptic_feedback::HapticAudioCommand as FloatOutBoyHapticAudioCommand;
use haptic_feedback::{HapticAudioCommand, HapticFeedbackState};
use imu_runtime::ImuRuntimeSnapshot;
pub(in crate::package) use internal_leds::{FloatOutBoyInternalLedOwner, InternalLedStepSnapshot};
use konami::FloatOutBoyKonami;
use lcm::LcmState;
pub(in crate::package) use lcm::encode_lights_control_response;
use motor_kinematics::MotorKinematicsTracker;
pub(in crate::package) use motor_runtime::{
    MotorConfigSnapshot, MotorRuntimeSnapshot, snapshot_motor_config, snapshot_motor_runtime,
};
use remote_control::RemoteControlState;
pub(in crate::package) use remote_control::{ControllerInputSnapshot, ControllerInputSource};
use reverse_stop::ReverseStop;
use ride_modifiers::{AtrReadings, RideModifierInput, RideModifierState};
use transition::{FloatOutBoyStateTransition, apply_float_out_boy_transition};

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
    Monitoring {
        last_sample: SystemInstant,
        grace_start: SystemInstant,
    },
    TimedOut {
        last_sample: SystemInstant,
        last_timeout: SystemInstant,
    },
}

impl ImuTimeoutTracker {
    pub(super) fn init(&mut self, now: SystemInstant) {
        *self = Self::Monitoring {
            last_sample: now,
            grace_start: now,
        };
    }

    pub(super) fn record_sample(&mut self, now: SystemInstant) {
        match self {
            Self::Disabled => {
                *self = Self::Monitoring {
                    last_sample: now,
                    grace_start: SystemInstant::from_ticks(0),
                };
            }
            // Only the main loop can clear a timeout after checking sample age.
            Self::Monitoring { last_sample, .. } | Self::TimedOut { last_sample, .. } => {
                *last_sample = now;
            }
        }
    }

    pub(super) fn check(&mut self, now: SystemInstant) -> bool {
        let (last_sample, grace_start) = match *self {
            Self::Disabled => return false,
            Self::Monitoring {
                last_sample,
                grace_start,
            } => (last_sample, grace_start),
            Self::TimedOut {
                last_sample,
                last_timeout,
            } => (last_sample, last_timeout),
        };
        if now.wrapping_duration_since(last_sample) > IMU_TIMEOUT.saturating_to_ticks() {
            *self = Self::TimedOut {
                last_sample,
                last_timeout: now,
            };
            true
        } else {
            *self = Self::Monitoring {
                last_sample,
                grace_start,
            };
            false
        }
    }

    pub(super) fn data_settled(self, now: SystemInstant) -> bool {
        match self {
            Self::Disabled => true,
            Self::Monitoring { grace_start, .. } => {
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
    assert!(tracker.data_settled(at(7_002)));
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct TestDiagnostics {
    #[cfg(test)]
    config_load_outcome: FloatOutBoyConfigLoadOutcome,
    #[cfg(test)]
    firmware_version: Option<FirmwareVersion>,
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
pub(in crate::package) struct StartupSignal(
    Option<vescpkg_rs::FallibleArc<vescpkg_rs::FirmwareSemaphore>>,
);

impl StartupSignal {
    pub(in crate::package) fn try_new() -> Self {
        Self(
            vescpkg_rs::FirmwareSemaphore::new()
                .and_then(|semaphore| vescpkg_rs::FallibleArc::try_new(semaphore).ok()),
        )
    }

    pub(in crate::package) fn clone_handle(&self) -> Self {
        Self(self.0.as_ref().and_then(vescpkg_rs::FallibleArc::try_clone))
    }

    #[cfg(test)]
    pub(in crate::package) const fn is_present(&self) -> bool {
        self.0.is_some()
    }

    pub(in crate::package) fn signal(&self) {
        if let Some(semaphore) = &self.0 {
            semaphore.signal();
        }
    }

    pub(in crate::package) fn wait_until(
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
    attributes { #[derive(Debug, Default, Clone, Copy, PartialEq)] }
    /// Ride readings and control outputs copied by app-data requests.
    pub(crate) struct RideData {
        balance_current: MotorCurrent => balance_current => with_balance_current,
        booster_torque: MotorTorque => booster_torque => with_booster_torque,
        balance_pitch: Angle => balance_pitch => with_balance_pitch,
        roll: Angle => roll => with_roll,
        pitch: Angle => pitch => with_pitch,
        ride_state: FloatOutBoyRideState => ride_state => with_ride_state,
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
            ride_modifiers: RideModifierState::default(),
        }
    }

    pub(in crate::package) const fn beeper_pin_configured(&self) -> bool {
        self.beeper_pin_configured
    }

    fn configure_if_needed(&mut self, state: &mut FloatOutBoyPackageState) {
        if core::mem::take(&mut state.main_filters_dirty) {
            let frequency = state.frequency_trackers.main.filter_frequency();
            self.motor_kinematics.configure(frequency);
            self.ride_modifiers
                .configure_smooth_setpoints(state.serialized_config.balance(), frequency);
        }
    }

    #[cfg(test)]
    pub(in crate::package) fn for_state(state: &FloatOutBoyPackageState) -> Self {
        let mut local = Self {
            runtime_board_setpoint: state.all_data_payloads.setpoints().board(),
            ..Self::default()
        };
        let frequency = state.frequency_trackers.main.filter_frequency();
        local.motor_kinematics.configure(frequency);
        local
            .ride_modifiers
            .configure_smooth_setpoints(state.serialized_config.balance(), frequency);
        local
    }
}

/// Lock-free shared domain handles for Float Out Boy.
///
/// Accessed via `with_shared_state` without acquiring `state_lock`. No code
/// path in `float-out-boy` holds `state_lock` and `data_recorder` at the same
/// time: callers build snapshots or decide transitions under `state_lock`,
/// release it, and then lock `data_recorder` (or signal `startup_signal`).
pub struct FloatOutBoySharedState {
    startup_signal: StartupSignal,
    data_recorder: Option<vescpkg_rs::FirmwareMutex<FloatOutBoyDataRecorder>>,
}

impl FloatOutBoySharedState {
    /// Allocate the startup wakeup hint and data-recorder mutex.
    ///
    /// Both fall back cleanly (1 ms startup sleep / unavailable recorder) if
    /// firmware allocation fails.
    #[must_use]
    pub(in crate::package) fn new() -> Self {
        Self {
            startup_signal: StartupSignal::try_new(),
            data_recorder: vescpkg_rs::FirmwareMutex::try_new(
                data_recorder::default_data_recorder(),
            ),
        }
    }

    pub(in crate::package) fn signal_startup(&self) {
        self.startup_signal.signal();
    }

    pub(in crate::package) fn clone_startup_signal(&self) -> StartupSignal {
        self.startup_signal.clone_handle()
    }
}

impl vescpkg_rs::SharedPackageRuntimeState for FloatOutBoyPackageState {
    type Shared = FloatOutBoySharedState;
}

/// Float Out Boy package state.
#[derive(Debug)]
#[cfg_attr(test, derive(Clone, PartialEq))]
pub struct FloatOutBoyPackageState {
    all_data_payloads: RideData,
    pid: PidState,
    softstart_pid_limit: MotorCurrent,
    serialized_config: FloatOutBoyConfigImage,
    deferred_config_persistence: DeferredConfigPersistence,
    startup: StartupConfig,
    alert_tracker: vescpkg_rs::FirmwareFaultHistory<20>,
    lcm: LcmState,
    led_runtime_overrides: LedRuntimeOverrides,
    beeper: FloatOutBoyBeeper,
    bms: bms_runtime::BmsRuntimeState,
    flywheel: FloatOutBoyFlywheelRuntime,
    traction_control: bool,
    motor_control: super::motor_control::MotorControl,
    active_balance_loop_config: LoopConfig,
    balance_filter: BalanceFilter,
    balance_filter_accel_smoothing: Ratio,
    imu_timeout: ImuTimeoutTracker,
    latency_tracker: frequency_tracker::LatencyTracker,
    frequency_trackers: frequency_tracker::FrequencyTrackers,
    motor_current_filter: vescpkg_rs::BiquadLowPass,
    motor_config: MotorConfigSnapshot,
    remote_control: RemoteControlState,
    atr: AtrReadings,
    smoothed_motor_erpm: Rpm,
    main_filters_dirty: bool,
    charging_ticks: SystemInstant,
    disengage_ticks: SystemInstant,
    pub(in crate::package) idle_ticks: SystemInstant,
    idle_voltage: BatteryVoltage,
    motor_duty_raw: Ratio,
    aux_initial_odometer: Option<OdometerMeters>,
    internal_leds: internal_leds::InternalLedSharedState,
    diagnostics: TestDiagnostics,
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn seed_startup_config(&mut self, bytes: &[u8]) {
        let bms = self.serialized_config.parse_into_staging(bytes);
        if let Some(config) = bms {
            self.startup = StartupConfig::Seeded;
            self.bms.configure(config);
        } else {
            self.startup = StartupConfig::Unloaded;
            self.serialized_config.reset_to_defaults_in_place();
        }
        self.refresh_runtime_balance_loop_config();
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
            pid: PidState::default(),
            softstart_pid_limit: MotorCurrent::ZERO,
            serialized_config: FloatOutBoyConfigImage::default(),
            deferred_config_persistence: DeferredConfigPersistence::default(),
            startup: StartupConfig::Unloaded,
            alert_tracker: vescpkg_rs::FirmwareFaultHistory::default(),
            lcm: LcmState::default(),
            led_runtime_overrides: LedRuntimeOverrides::default(),
            beeper: FloatOutBoyBeeper::default(),
            bms: bms_runtime::BmsRuntimeState::default(),
            flywheel: FloatOutBoyFlywheelRuntime::default(),
            traction_control: false,
            motor_control: super::motor_control::MotorControl::default(),
            active_balance_loop_config: FloatOutBoyConfigImage::default().balance_loop_config(),
            balance_filter: BalanceFilter::default(),
            balance_filter_accel_smoothing:
                frequency_tracker::default_balance_filter_accel_smoothing(),
            imu_timeout: ImuTimeoutTracker::default(),
            latency_tracker: frequency_tracker::LatencyTracker::default(),
            frequency_trackers: frequency_tracker::FrequencyTrackers::default(),
            motor_current_filter: vescpkg_rs::BiquadLowPass::default(),
            motor_config: MotorConfigSnapshot::default(),
            remote_control: RemoteControlState::default(),
            atr: AtrReadings::default(),
            smoothed_motor_erpm: Rpm::ZERO,
            main_filters_dirty: true,
            charging_ticks: SystemInstant::default(),
            disengage_ticks: SystemInstant::default(),
            idle_ticks: SystemInstant::default(),
            idle_voltage: BatteryVoltage::default(),
            motor_duty_raw: Ratio::default(),
            aux_initial_odometer: None,
            internal_leds: internal_leds::InternalLedSharedState::default(),
            diagnostics: TestDiagnostics::default(),
        })
    }

    fn motor_torque_constant(&self) -> MotorTorqueConstant {
        self.motor_config
            .motor_torque_constant
            .unwrap_or(REFLOAT_COMPAT_TORQUE_CONSTANT)
    }

    fn realtime_live_values(
        imu: &frequency_tracker::FrequencyTracker,
        latency: frequency_tracker::LatencyTracker,
        remote: &RemoteControlState,
        modifiers: AtrReadings,
    ) -> FloatOutBoyRealtimeLiveValues {
        FloatOutBoyRealtimeLiveValues::new(
            imu.elapsed(),
            imu.frequency(),
            FloatOutBoyRealtimeControlLatency::from_milliseconds(latency.excess_ms()),
            remote.input(),
            FloatOutBoyRealtimeAtrAccelerationDiff::from_erpm_delta(modifiers.accel_diff),
            FloatOutBoyRealtimeAtrSpeedBoost::from_units(modifiers.speed_boost),
            modifiers.transition_boost,
            crate::protocol::FloatOutBoyRealtimeMotorTemperatures::default(),
        )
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
        let config = &self.serialized_config;
        self.remote_control
            .refresh_physical_input(remote_control::PhysicalRemoteInput {
                raw,
                now,
                disengage_epoch: self.disengage_ticks,
                deadband: config.input_tilt_deadband(),
                inverted: config.input_tilt_inverted(),
                maximum_move_speed: config.remote().max_move_speed(),
                move_grace: config.remote().grace_period(),
            });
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

    /// Seed the auxiliary backup threshold from the firmware odometer at startup.
    pub(crate) fn initialize_aux_odometer(&mut self, odometer: OdometerMeters) {
        self.aux_initial_odometer = Some(odometer);
    }

    /// Give the pre-thread odometer sample to the auxiliary worker exactly once.
    pub(crate) fn take_aux_initial_odometer(&mut self) -> Option<OdometerMeters> {
        self.aux_initial_odometer.take()
    }

    pub(in crate::package) fn refresh_aux_motor_config(&mut self, config: MotorConfigSnapshot) {
        self.motor_config = config;
    }

    #[cfg(test)]
    pub(crate) fn record_firmware_version(&mut self, version: FirmwareVersion) {
        self.diagnostics.firmware_version = Some(version);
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

    #[cfg(test)]
    pub(crate) const fn recorded_firmware_version(&self) -> Option<FirmwareVersion> {
        self.diagnostics.firmware_version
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
        self.motor_control.play_click(
            startup.click_current(),
            self.frequency_trackers.imu.filter_frequency(),
        );
    }

    /// Apply motor control for the current run state.
    pub fn apply_motor_control(
        &mut self,
        motor: FirmwareMotorOutput,
        run_state: FloatOutBoyRunState,
        system_time_ticks: SystemInstant,
        requested_current: Option<MotorCurrent>,
    ) -> bool {
        let config = self.serialized_config.motor_control();
        self.motor_control.apply(
            motor,
            run_state,
            self.smoothed_motor_erpm,
            system_time_ticks,
            (config.parking_brake_mode(), config.brake_current()),
            requested_current,
        )
    }

    pub(crate) fn update_balance_filter(&mut self, sample: vescpkg_rs::ImuReadSample) {
        self.frequency_trackers.imu.update(sample.period());
        self.balance_filter
            .update(sample, self.balance_filter_accel_smoothing, 0.02);
    }

    // Flywheel uses the calibrated pitch directly. Other modes use the balance filter.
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
            (pitch, roll, self.balance_filter.pitch())
        }
    }

    pub(in crate::package) fn handle_imu_callback_sample(
        &mut self,
        sample: ImuReadSample,
        imu_ready: bool,
        (pitch, roll): (Angle, Angle),
        sampled_at: vescpkg_rs::HighResInstant,
        clock: vescpkg_rs::FirmwareClock,
        motor: FirmwareMotorOutput,
    ) -> Option<(SystemInstant, DataRecorderSampleSnapshot)> {
        let entered_at = clock.high_res_now();
        let now = clock.now();
        let age = clock.high_res_elapsed_since(sampled_at);
        self.latency_tracker
            .update(imu_ready, entered_at, sample.period());
        Self::accept_imu_callback_sample(age).then(|| {
            self.handle_imu_control_sample_with_inputs(sample, pitch, roll, motor, now);
            (now, self.data_recorder_sample_snapshot())
        })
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
        motor: FirmwareMotorOutput,
        now: SystemInstant,
    ) {
        self.handle_imu_control_sample_with_inputs(sample, imu.pitch(), imu.roll(), motor, now);
    }

    fn balance_loop(&self) -> LoopState {
        LoopState {
            balance_current: self.all_data_payloads.balance_current,
            booster_torque: self.all_data_payloads.booster_torque,
            pid: self.pid,
            softstart_pid_limit: self.softstart_pid_limit,
        }
    }

    fn set_balance_loop(&mut self, balance: LoopState) {
        self.all_data_payloads.balance_current = balance.balance_current;
        self.all_data_payloads.booster_torque = balance.booster_torque;
        self.pid = balance.pid;
        self.softstart_pid_limit = balance.softstart_pid_limit;
    }

    pub(in crate::package) fn handle_imu_control_sample_with_inputs(
        &mut self,
        sample: ImuReadSample,
        imu_pitch: Angle,
        imu_roll: Angle,
        motor: FirmwareMotorOutput,
        now: SystemInstant,
    ) {
        self.imu_timeout.record_sample(now);
        self.update_balance_filter(sample);

        let ride_state = self.all_data_payloads.ride_state();
        let (pitch, roll, balance_pitch) =
            self.control_attitude(ride_state.mode(), imu_pitch, imu_roll);

        let requested_current = if ride_state.run_state() == FloatOutBoyRunState::Running {
            let angular_rate = sample.angular_rate();
            let setpoints = self.all_data_payloads.setpoints();
            let darkride = ride_state.darkride();
            let elapsed = sample.period();
            let output = self.balance_loop().advance_balance_loop_elapsed(
                self.active_balance_loop_config,
                LoopInput {
                    setpoint: setpoints.board(),
                    brake_tilt_setpoint: setpoints.brake_tilt(),
                    balance_pitch,
                    raw_pitch: pitch,
                    pitch_rate: darkride.apply_sign(crate::balance::pitch_rate(
                        imu_roll,
                        angular_rate.pitch(),
                        angular_rate.yaw(),
                    )),
                    motor_erpm: self.all_data_payloads.electrical_speed(),
                    motor_current: self.all_data_payloads.motor_current(),
                    motor_current_limits: self.motor_config.motor_current_limits,
                    mode: ride_state.mode(),
                    motor_torque_constant: self.motor_torque_constant(),
                },
                elapsed,
            );
            let mut balance = output.state;
            if self.traction_control {
                balance.balance_current = MotorCurrent::ZERO;
            } else {
                balance.smooth_current(darkride.apply_sign(output.target_current), elapsed);
            }
            self.set_balance_loop(balance);
            Some(balance.balance_current)
        } else if ride_state.run_state() == FloatOutBoyRunState::Ready {
            self.remote_control.request_ready_current(
                self.all_data_payloads.vehicle_speed().speed(),
                sample.period(),
                self.motor_torque_constant(),
            )
        } else {
            None
        };

        self.all_data_payloads.balance_pitch = balance_pitch;
        self.all_data_payloads.roll = roll;
        self.all_data_payloads.pitch = pitch;

        self.apply_motor_control(motor, ride_state.run_state(), now, requested_current);
    }

    pub(crate) fn initialize_frequency_tracking(
        &mut self,
        imu_frequency: vescpkg_rs::SampleRate,
        now: SystemInstant,
    ) -> vescpkg_rs::SampleRate {
        self.frequency_trackers.main = frequency_tracker::FrequencyTracker::new(
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE,
            now,
            frequency_tracker::TRACKING_POLICY,
        );
        self.frequency_trackers.imu = frequency_tracker::FrequencyTracker::new(
            frequency_tracker::imu_start_frequency(imu_frequency),
            now,
            frequency_tracker::TRACKING_POLICY,
        );
        self.frequency_trackers.configured_imu_sample_rate = imu_frequency;
        let filter_frequency = self.frequency_trackers.imu.filter_frequency();
        self.balance_filter_accel_smoothing =
            frequency_tracker::balance_filter_accel_smoothing(filter_frequency);
        filter_frequency
    }

    pub(crate) fn recalibrate_imu_frequency(
        &mut self,
        configured: vescpkg_rs::SampleRate,
        now: SystemInstant,
    ) {
        if configured == self.frequency_trackers.configured_imu_sample_rate {
            return;
        }
        self.frequency_trackers.configured_imu_sample_rate = configured;
        self.frequency_trackers
            .imu
            .recalibrate(frequency_tracker::imu_start_frequency(configured), now);
    }

    pub(super) fn reconfigure_main_loop_filters(&mut self, frequency: vescpkg_rs::SampleRate) {
        motor_runtime::reconfigure_filters(self, frequency);
        self.main_filters_dirty = true;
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
            self.frequency_trackers
                .main
                .check(running, now, frequency_tracker::TRACKING_POLICY)
        {
            self.reconfigure_main_loop_filters(frequency);
        }
        let imu_frequency =
            self.frequency_trackers
                .imu
                .check(running, now, frequency_tracker::TRACKING_POLICY);
        if let Some(frequency) = imu_frequency {
            self.balance_filter_accel_smoothing =
                frequency_tracker::balance_filter_accel_smoothing(frequency);
        }
        imu_frequency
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
        motor: FirmwareMotorOutput,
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
                config_runtime::refresh_disabled_state(self);
            }
            let run_state = self.all_data_payloads.ride_state().run_state();
            self.apply_motor_control(motor, run_state, now, None);
        }
        self.alert_tracker
            .record_alert(alerts::IMU_TIMEOUT_ALERT_ID, timed_out, now);
        recorder_trigger
    }

    pub(crate) fn initialize_balance_filter(&mut self, orientation: vescpkg_rs::ImuOrientation) {
        // C map: `data_init` initializes the Float Out Boy filter from VESC's live
        // quaternion through `balance_filter_init` before thread startup at
        // `third_party/float-out-boy/src/main.c:1168-1171` and
        // `third_party/float-out-boy/src/balance_filter.c:53-61`.
        self.balance_filter = BalanceFilter::from_orientation(orientation);
        let filter = self.serialized_config.filter();
        self.balance_filter
            .configure(filter.mahony_kp(), filter.mahony_kp_roll());
        self.balance_filter_accel_smoothing = frequency_tracker::balance_filter_accel_smoothing(
            self.frequency_trackers.imu.filter_frequency(),
        );
    }

    #[cfg(test)]
    pub(crate) fn set_balance_filter_for_test(&mut self, balance_filter: BalanceFilter) {
        self.balance_filter = balance_filter;
    }

    #[cfg(test)]
    pub(crate) const fn configured_mahony_gains_for_test(
        &self,
    ) -> (vescpkg_rs::MahonyPitchGain, vescpkg_rs::MahonyRollGain) {
        self.balance_filter.configured_gains()
    }

    #[cfg(test)]
    pub(crate) fn lcm_hardware_mode_for_test(&self) -> crate::leds::FloatOutBoyLedMode {
        self.serialized_config.hardware_led_mode()
    }

    pub(super) fn refresh_idle_epoch(&mut self, now: SystemInstant) {
        self.idle_ticks = now;
        self.idle_voltage = BatteryVoltage::default();
    }

    pub(super) fn refresh_running_epochs(&mut self, now: SystemInstant) {
        self.deferred_config_persistence.retry_failed();
        self.disengage_ticks = now;
        self.idle_ticks = now;
    }

    pub(super) fn initialize_shared_time_epochs(&mut self, now: SystemInstant) {
        // Refloat fixed its 1.2.1 tick/second mismatch in `f727e1d` so the
        // startup disengage epoch is actually one minute old.
        self.disengage_ticks = now.wrapping_sub(TickDuration::saturating_from_secs(60));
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
        self.initialize_shared_time_epochs(now);
    }

    pub(super) fn record_engage(
        &mut self,
        local: &mut MainLoopLocalState,
        now: SystemInstant,
    ) -> DataRecorderTrigger {
        self.play_motor_click();
        local.engage_ticks = now;
        self.idle_voltage = BatteryVoltage::default();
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
        config_runtime::apply_beeper_and_disabled(self);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn refresh_led_config_runtime_state(&mut self) {
        config_runtime::refresh_leds(self);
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
        config_runtime::refresh_led_effects(self);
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
    #[cfg(test)]
    pub(in crate::package) fn refresh_runtime_state(
        &mut self,
        local: &mut MainLoopLocalState,
        telemetry: FirmwareMotorTelemetry,
        imu: &impl Imu,
        system_time_ticks: SystemInstant,
    ) {
        self.apply_config_runtime_state();
        self.refresh_motor_runtime_state(local, telemetry);
        self.alert_tracker.update(
            telemetry.firmware_fault(),
            system_time_ticks,
            self.serialized_config.persistent_fatal_error(),
        );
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
        telemetry: FirmwareMotorTelemetry,
        imu: &impl Imu,
        motor: FirmwareMotorOutput,
        footpad_adc1: AdcVoltage,
        footpad_adc2: AdcVoltage,
        system_time_ticks: SystemInstant,
    ) -> Option<ReadToken> {
        if !self.motor_config.initialized {
            let settings = vescpkg_rs::test_support::with_firmware_effects(|effects| {
                effects.firmware().settings()
            });
            self.refresh_motor_config_runtime_state(telemetry, settings);
        }
        let (config_read, foc_audio, _) = self.refresh_main_loop_runtime_state_elapsed(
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
        config_read
    }

    pub(super) fn refresh_main_loop_runtime_state_elapsed(
        &mut self,
        local: &mut MainLoopLocalState,
        sample: &MainSample,
        imu: &impl Imu,
        motor: FirmwareMotorOutput,
        system_time_ticks: SystemInstant,
    ) -> (
        Option<ReadToken>,
        Option<HapticAudioCommand>,
        Option<DataRecorderTrigger>,
    ) {
        let telemetry = &sample.telemetry;
        let elapsed = sample.elapsed;
        let footpads = sample.footpads;
        self.frequency_trackers.main.update(elapsed);
        local.configure_if_needed(self);
        // Keep the ARM refresh phases in separate frames so LTO cannot merge
        // their independent stack use inside VESC's fixed thread working area.
        motor_runtime::refresh(self, &mut local.motor_kinematics, telemetry, elapsed);
        let foc_audio = self.refresh_haptic_runtime_state(local, system_time_ticks);
        self.alert_tracker.update(
            telemetry.firmware_fault,
            system_time_ticks,
            self.serialized_config.persistent_fatal_error(),
        );
        let timeout_trigger = self.check_imu_timeout(motor, system_time_ticks);
        self.refresh_footpad_runtime_state(footpads.0, footpads.1);
        let imu_snapshot = ImuRuntimeSnapshot::sample(imu);
        let config_read = self.refresh_konami_runtime_state(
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
        let config_read = if config_read.is_some() {
            config_read
        } else if imu_restore {
            self.begin_config_eeprom_read()
        } else {
            None
        };
        (config_read, foc_audio, imu_trigger.or(timeout_trigger))
    }

    fn refresh_konami_runtime_state(
        &mut self,
        local: &mut MainLoopLocalState,
        current_pitch: Angle,
        current_roll: Angle,
        system_time_ticks: SystemInstant,
    ) -> Option<ReadToken> {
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

        let config_read = if ride_state.mode() != FloatOutBoyMode::Flywheel
            && local
                .konami
                .flywheel
                .check_flywheel(current_pitch, footpad, system_time_ticks)
        {
            self.start_internal_led_confirmation(system_time_ticks);
            // C map: `main.c:85-89` and `main.c:945-949`; this is the same
            // armed default flywheel command used by the native handler.
            match self.prepare_flywheel_request_at(
                FloatOutBoyFlywheelRequest::konami_start(),
                Some((current_pitch, current_roll)),
            ) {
                Some(PreparedConfigRestore::Read(token)) => Some(token),
                Some(PreparedConfigRestore::AcceptedWithoutRead) | None => None,
            }
        } else {
            None
        };

        if self.serialized_config.hardware_led_mode() == crate::leds::FloatOutBoyLedMode::Off {
            return config_read;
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
        config_read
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
        telemetry: FirmwareMotorTelemetry,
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
        motor_runtime::refresh(self, &mut local.motor_kinematics, telemetry, elapsed);
    }

    pub(crate) fn refresh_motor_config_runtime_state(
        &mut self,
        telemetry: FirmwareMotorTelemetry,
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
        telemetry: FirmwareMotorTelemetry,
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
