use crate::balance::{BalanceFilter, LoopConfig, LoopState};
use crate::beeper::{FloatOutBoyBeeper, FloatOutBoyBeeperAlert, FloatOutBoyBeeperLevel};
use crate::config::FloatOutBoyConfigImage;
use crate::motor_torque::{MotorTorqueConstant, REFLOAT_COMPAT_TORQUE_CONSTANT};
#[cfg(test)]
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use crate::protocol::{
    FloatOutBoyBeepReason, FloatOutBoyChargingState, FloatOutBoyFootpadSample,
    FloatOutBoyFootpadState, FloatOutBoyMode, FloatOutBoyRealtimeMotorCurrents,
    FloatOutBoyRealtimeRuntimeSetpoints, FloatOutBoyRideState, FloatOutBoyRunState,
    FloatOutBoySetpointAdjustment, FloatOutBoyStopCondition, FloatOutBoyWheelSlipState,
};
#[cfg(test)]
use crate::protocol::{
    FloatOutBoyRealtimeAtrAccelerationDiff, FloatOutBoyRealtimeAtrSpeedBoost,
    FloatOutBoyRealtimeControlLatency, FloatOutBoyRealtimeLiveValues,
};
use vescpkg_rs::{
    AdcVoltage, Angle, BatteryCurrent, BatteryVoltage, BmsSample, Current, DirectionalMotorCurrent,
    DutyCycle, ElectricalSpeed, MotorCurrent, MotorTorque, OdometerMeters, Ratio, Rpm,
    SystemInstant, TickDuration, VehicleSpeed, VescSeconds,
};
#[cfg(test)]
use vescpkg_rs::{FirmwareVersion, ImuReadSample, SignedRatio};
use vescpkg_rs::{Imu, MotorOutput, MotorTelemetry, ReadToken};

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
mod transition;
#[cfg(test)]
mod transition_tests;
mod tuning;
#[cfg(test)]
mod tuning_tests;

pub(in crate::package) use alerts::encode_alerts_list;
use config_storage::DeferredConfigPersistence;
#[cfg(test)]
pub(in crate::package) use config_storage::load_persisted_config;
pub(in crate::package) use config_storage::{
    FloatOutBoyConfigLoadOutcome, load_persisted_config_into, migrate_legacy_firmware_imu_settings,
    store_persisted_config,
};
use darkride::DarkRide;
use data_recorder::DataRecorderDomain;
#[cfg(test)]
pub(in crate::package) use data_recorder::DataRecorderSampleSnapshot;
pub(in crate::package) use data_recorder::{DATA_RESPONSE_HEADER_LEN, DataRecorderTrigger};
pub(in crate::package) use flywheel::FloatOutBoyFlywheelOffsets;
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

#[cfg(test)]
#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct TestDiagnostics {
    config_load_outcome: FloatOutBoyConfigLoadOutcome,
    firmware_version: Option<FirmwareVersion>,
}

#[cfg(not(test))]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
struct TestDiagnostics;

#[cfg(test)]
impl TestDiagnostics {
    fn new() -> Self {
        Self {
            config_load_outcome: FloatOutBoyConfigLoadOutcome::default(),
            firmware_version: None,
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
        if core::mem::take(&mut state.main_filters_dirty) {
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

struct StateMutexDomain {
    state: FloatOutBoyPackageState,
    main_to_imu_tx: vescpkg_rs::WriterPerm<super::channels::MainToImuTag>,
    ride_telemetry_tx: vescpkg_rs::WriterPerm<super::channels::RideTelemetryTag>,
}

impl StateMutexDomain {
    fn init_in_place(
        main_to_imu_tx: vescpkg_rs::WriterPerm<super::channels::MainToImuTag>,
        ride_telemetry_tx: vescpkg_rs::WriterPerm<super::channels::RideTelemetryTag>,
    ) -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_in_place!(StateMutexDomain {
            state: FloatOutBoyPackageState::default_in_place(),
            main_to_imu_tx: main_to_imu_tx,
            ride_telemetry_tx: ride_telemetry_tx,
        })
    }
}

/// Package-owned shared domain for Float Out Boy.
///
/// Holds the mutex-guarded ride/config state, the optional startup wakeup hint,
/// the mutex-guarded data recorder, and wait-free channels keeping the 1 kHz IMU
/// callback completely lock-free. No code path holds `state` and `data_recorder`
/// at the same time: callers build snapshots or decide transitions under `state`,
/// release it, and then lock `data_recorder` (or signal `startup_signal`).
pub struct FloatOutBoyShared {
    state: vescpkg_rs::PackageMutex<StateMutexDomain>,
    startup_signal: StartupSignal,
    data_recorder: vescpkg_rs::PackageMutex<DataRecorderDomain>,
    pub(super) main_to_imu:
        vescpkg_rs::Seqlock<super::channels::MainToImuControl, super::channels::MainToImuTag>,
    pub(super) imu_to_main:
        vescpkg_rs::Seqlock<super::channels::ImuToMainTelemetry, super::channels::ImuToMainTag>,
    pub(super) ride_telemetry: vescpkg_rs::Seqlock<
        super::channels::RideTelemetrySnapshot,
        super::channels::RideTelemetryTag,
    >,
    pub(super) runtime_flags: super::channels::PublishedRuntimeFlags,
    pub(super) recorder_capable: vescpkg_rs::AtomicFlag,
    pub(super) recorder_active: vescpkg_rs::AtomicFlag,
    pub(super) recorder_queue: vescpkg_rs::SpscQueue<
        super::channels::RecorderSampleFrame,
        16,
        super::channels::RecorderProdTag,
        super::channels::RecorderConsTag,
    >,
}

impl FloatOutBoyShared {
    /// Initialize shared package state directly in heap payload storage without
    /// staging `FloatOutBoyPackageState` or all channels simultaneously on the
    /// startup call stack.
    pub(in crate::package) fn init_in_place(
        imu_perms: &mut Option<super::channels::ImuChannelPerms>,
    ) -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        // Construct each channel in its own `init_in_place!` slot so their stack
        // temporaries never overlap (and never exceed the 1,024-byte init budget).
        let main_to_imu_tx = core::cell::Cell::new(None);
        let imu_tx = core::cell::Cell::new(None);
        let ride_telemetry_tx = core::cell::Cell::new(None);
        let recorder_tx = core::cell::Cell::new(None);
        let recorder_rx = core::cell::Cell::new(None);
        vescpkg_rs::init_in_place!(FloatOutBoyShared {
            main_to_imu: {
                let (lock, perm) =
                    vescpkg_rs::Seqlock::new_pair(super::channels::MainToImuControl::default());
                main_to_imu_tx.set(Some(perm));
                lock
            },
            imu_to_main: {
                let (lock, perm) =
                    vescpkg_rs::Seqlock::new_pair(super::channels::ImuToMainTelemetry::default());
                imu_tx.set(Some(perm));
                lock
            },
            ride_telemetry: {
                let (lock, perm) = vescpkg_rs::Seqlock::new_pair(
                    super::channels::RideTelemetrySnapshot::default(),
                );
                ride_telemetry_tx.set(Some(perm));
                lock
            },
            recorder_queue: {
                let (queue, tx, rx) = vescpkg_rs::SpscQueue::new_parts();
                recorder_tx.set(Some(tx));
                recorder_rx.set(Some(rx));
                queue
            },
            state: vescpkg_rs::PackageMutex::init_in_place(StateMutexDomain::init_in_place(
                main_to_imu_tx.take().unwrap_or_else(|| {
                    vescpkg_rs::Seqlock::<
                        super::channels::MainToImuControl,
                        super::channels::MainToImuTag,
                    >::new_pair(super::channels::MainToImuControl::default())
                    .1
                }),
                ride_telemetry_tx.take().unwrap_or_else(|| {
                    vescpkg_rs::Seqlock::<
                        super::channels::RideTelemetrySnapshot,
                        super::channels::RideTelemetryTag,
                    >::new_pair(
                        super::channels::RideTelemetrySnapshot::default()
                    )
                    .1
                }),
            )),
            startup_signal: StartupSignal::try_new(),
            data_recorder: {
                let rx = recorder_rx.take().unwrap_or_else(|| {
                    vescpkg_rs::SpscQueue::<
                        super::channels::RecorderSampleFrame,
                        16,
                        super::channels::RecorderProdTag,
                        super::channels::RecorderConsTag,
                    >::new_parts()
                    .2
                });
                let tx = recorder_tx.take().unwrap_or_else(|| {
                    vescpkg_rs::SpscQueue::<
                        super::channels::RecorderSampleFrame,
                        16,
                        super::channels::RecorderProdTag,
                        super::channels::RecorderConsTag,
                    >::new_parts()
                    .1
                });
                let imu = imu_tx.take().unwrap_or_else(|| {
                    vescpkg_rs::Seqlock::<
                        super::channels::ImuToMainTelemetry,
                        super::channels::ImuToMainTag,
                    >::new_pair(super::channels::ImuToMainTelemetry::default())
                    .1
                });
                *imu_perms = Some(super::channels::ImuChannelPerms {
                    imu_tx: imu,
                    recorder_tx: tx,
                });
                vescpkg_rs::PackageMutex::new(data_recorder::default_data_recorder_domain(rx))
            },
            runtime_flags: super::channels::PublishedRuntimeFlags::new(),
            recorder_capable: vescpkg_rs::AtomicFlag::new(false),
            recorder_active: vescpkg_rs::AtomicFlag::new(false),
        })
    }

    /// Construct shared package state around an existing `FloatOutBoyPackageState`.
    #[must_use]
    #[cfg(test)]
    pub(crate) fn from_state_for_test(state: FloatOutBoyPackageState) -> Self {
        Self::from_state_with_imu_perms_for_test(state).0
    }

    /// Construct shared package state and return the paired IMU channel permissions.
    #[must_use]
    #[cfg(test)]
    pub(in crate::package) fn from_state_with_imu_perms_for_test(
        state: FloatOutBoyPackageState,
    ) -> (Self, super::channels::ImuChannelPerms) {
        let (main_to_imu, mut main_to_imu_tx) =
            vescpkg_rs::Seqlock::new_pair(state.main_to_imu_control());
        let (imu_to_main, imu_tx) =
            vescpkg_rs::Seqlock::new_pair(super::channels::ImuToMainTelemetry::default());
        let (ride_telemetry, mut ride_telemetry_tx) =
            vescpkg_rs::Seqlock::new_pair(state.ride_telemetry_snapshot());
        let (recorder_queue, recorder_tx, recorder_rx) = vescpkg_rs::SpscQueue::new_parts();
        let runtime_flags = super::channels::PublishedRuntimeFlags::new();
        runtime_flags.store(state.runtime_flags_snapshot());
        main_to_imu.write(&mut main_to_imu_tx, state.main_to_imu_control());
        ride_telemetry.write(&mut ride_telemetry_tx, state.ride_telemetry_snapshot());
        let shared = Self {
            state: vescpkg_rs::PackageMutex::new(StateMutexDomain {
                state,
                main_to_imu_tx,
                ride_telemetry_tx,
            }),
            startup_signal: StartupSignal::try_new(),
            data_recorder: vescpkg_rs::PackageMutex::new(
                data_recorder::default_data_recorder_domain(recorder_rx),
            ),
            main_to_imu,
            imu_to_main,
            ride_telemetry,
            runtime_flags,
            recorder_capable: vescpkg_rs::AtomicFlag::new(cfg!(test)),
            recorder_active: vescpkg_rs::AtomicFlag::new(false),
            recorder_queue,
        };
        (
            shared,
            super::channels::ImuChannelPerms {
                imu_tx,
                recorder_tx,
            },
        )
    }

    /// Read the latest IMU telemetry wait-free.
    #[inline]
    pub(in crate::package) fn read_imu_telemetry(
        &self,
    ) -> Option<super::channels::ImuToMainTelemetry> {
        self.imu_to_main.read()
    }

    /// Read the latest packed runtime flags wait-free.
    #[inline]
    pub(crate) fn runtime_flags(&self) -> super::channels::RuntimeFlagsSnapshot {
        self.runtime_flags.load()
    }

    /// Publish all lock-free snapshots from the exclusively locked state domain.
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn publish_locked_domain(&self, domain: &mut StateMutexDomain) {
        self.publish_main_to_imu(&domain.state, &mut domain.main_to_imu_tx);
        self.publish_ride_telemetry(&domain.state, &mut domain.ride_telemetry_tx);
        self.runtime_flags
            .store(domain.state.runtime_flags_snapshot());
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn publish_main_to_imu(
        &self,
        state: &FloatOutBoyPackageState,
        perm: &mut vescpkg_rs::WriterPerm<super::channels::MainToImuTag>,
    ) {
        self.main_to_imu.write(perm, state.main_to_imu_control());
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn publish_ride_telemetry(
        &self,
        state: &FloatOutBoyPackageState,
        perm: &mut vescpkg_rs::WriterPerm<super::channels::RideTelemetryTag>,
    ) {
        self.ride_telemetry
            .write(perm, state.ride_telemetry_snapshot());
    }

    /// Borrow package state immutably for the duration of `f`.
    pub(crate) fn with_state<R>(
        &self,
        token: &mut impl vescpkg_rs::LockToken,
        f: impl FnOnce(&FloatOutBoyPackageState) -> R,
    ) -> R {
        self.state.with_lock(token, |domain| f(&domain.state))
    }

    /// Borrow package state mutably for the duration of `f` and publish lock-free channels.
    pub(crate) fn with_state_mut<R>(
        &self,
        token: &mut impl vescpkg_rs::LockToken,
        f: impl FnOnce(&mut FloatOutBoyPackageState) -> R,
    ) -> R {
        self.state.with_lock(token, |domain| {
            let out = f(&mut domain.state);
            self.publish_locked_domain(domain);
            out
        })
    }

    /// Access package state directly when holding exclusive ownership.
    pub(crate) fn state_mut(&mut self) -> &mut FloatOutBoyPackageState {
        &mut self.state.get_mut().state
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
    pub(crate) fn is_startup_configured(&self, token: &mut impl vescpkg_rs::LockToken) -> bool {
        self.with_state(token, FloatOutBoyPackageState::startup_configured)
    }

    #[cfg(test)]
    pub(crate) fn sync_imu_into_state(&self, token: &mut impl vescpkg_rs::LockToken) {
        if let Some(tel) = self.read_imu_telemetry() {
            self.with_state_mut(token, |state| state.ingest_imu_telemetry(tel));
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

/// Float Out Boy package state.
#[derive(Debug)]
#[cfg_attr(test, derive(Clone, PartialEq))]
pub struct FloatOutBoyPackageState {
    all_data_payloads: RideData,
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
    active_balance_loop_config: LoopConfig,
    imu_timeout: ImuTimeoutTracker,
    main_frequency_tracker: frequency_tracker::FrequencyTracker,
    // Synced from `ImuToMainTelemetry` (and seeded on startup/test init):
    imu_balance_pitch: Angle,
    imu_elapsed: VescSeconds,
    imu_frequency: vescpkg_rs::SampleRate,
    imu_filter_frequency: vescpkg_rs::SampleRate,
    last_imu_filter_frequency: vescpkg_rs::SampleRate,
    latency_excess_ms: f32,
    last_imu_sample_seq: u32,
    // Epoch commands published to `FloatOutBoyImuRead` via `MainToImuControl`:
    balance_reset_epoch: u32,
    filter_init_epoch: u32,
    filter_init_orientation: vescpkg_rs::ImuOrientation,
    tone_seq: u32,
    tone_cmd: super::channels::ImuToneCommand,
    imu_rate_epoch: u32,
    imu_rate_update: super::channels::ImuRateUpdate,
    configured_imu_rate: vescpkg_rs::SampleRate,
    imu_rate_now: SystemInstant,
    imu_check_epoch: u32,
    imu_check_state: super::channels::ImuCheckState,
    imu_check_now: SystemInstant,
    motor_config: MotorConfigSnapshot,
    remote_control: RemoteControlState,
    atr: AtrReadings,
    smoothed_motor_erpm: Rpm,
    main_filters_dirty: bool,
    charging_ticks: SystemInstant,
    disengage_ticks: SystemInstant,
    pub(in crate::package) idle_ticks: SystemInstant,
    motor_duty_raw: Ratio,
    aux_initial_odometer: Option<OdometerMeters>,
    internal_leds: internal_leds::InternalLedSharedState,
    diagnostics: TestDiagnostics,
    test_imu: TestImuSlot,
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
            active_balance_loop_config: FloatOutBoyConfigImage::default().balance_loop_config(),
            imu_timeout: ImuTimeoutTracker::default(),
            main_frequency_tracker: frequency_tracker::FrequencyTracker::new(
                crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE,
                SystemInstant::from_ticks(0),
                frequency_tracker::TRACKING_POLICY,
            ),
            imu_balance_pitch: Angle::ZERO,
            imu_elapsed: VescSeconds::ZERO,
            imu_frequency: vescpkg_rs::SampleRate::from_hertz(620.0),
            imu_filter_frequency: vescpkg_rs::SampleRate::from_hertz(620.0),
            last_imu_filter_frequency: vescpkg_rs::SampleRate::from_hertz(620.0),
            latency_excess_ms: 0.0,
            last_imu_sample_seq: 0,
            balance_reset_epoch: 0,
            filter_init_epoch: 0,
            filter_init_orientation: BalanceFilter::default().orientation(),
            tone_seq: 0,
            tone_cmd: super::channels::ImuToneCommand::None,
            imu_rate_epoch: 0,
            imu_rate_update: super::channels::ImuRateUpdate::Recalibrate,
            configured_imu_rate: vescpkg_rs::SampleRate::from_hertz(0.0),
            imu_rate_now: SystemInstant::from_ticks(0),
            imu_check_epoch: 0,
            imu_check_state: super::channels::ImuCheckState::Stopped,
            imu_check_now: SystemInstant::from_ticks(0),
            motor_config: MotorConfigSnapshot::default(),
            remote_control: RemoteControlState::default(),
            atr: AtrReadings::default(),
            smoothed_motor_erpm: Rpm::ZERO,
            main_filters_dirty: true,
            charging_ticks: SystemInstant::default(),
            disengage_ticks: SystemInstant::default(),
            idle_ticks: SystemInstant::default(),
            motor_duty_raw: Ratio::default(),
            aux_initial_odometer: None,
            internal_leds: internal_leds::InternalLedSharedState::default(),
            diagnostics: TestDiagnostics::new(),
            test_imu: default_test_imu_slot(),
        })
    }

    pub(in crate::package) fn main_to_imu_control(&self) -> super::channels::MainToImuControl {
        let motor_control = self.serialized_config.motor_control();
        let filter = self.serialized_config.filter();
        let setpoints = self.all_data_payloads.setpoints();
        super::channels::MainToImuControl {
            active_balance_loop_config: self.active_balance_loop_config,
            parking_brake_mode: motor_control.parking_brake_mode(),
            brake_current: motor_control.brake_current(),
            ride_state: self.all_data_payloads.ride_state(),
            setpoint_board: setpoints.board(),
            setpoint_brake_tilt: setpoints.brake_tilt(),
            electrical_speed: self.all_data_payloads.electrical_speed(),
            motor_current: self.all_data_payloads.motor_current(),
            vehicle_speed: self.all_data_payloads.vehicle_speed().speed(),
            smoothed_motor_erpm: self.smoothed_motor_erpm,
            motor_current_limits: self.motor_config.motor_current_limits,
            motor_torque_constant: self.motor_torque_constant(),
            move_target: self.remote_control.move_target(),
            mahony_kp: filter.mahony_kp(),
            mahony_kp_roll: filter.mahony_kp_roll(),
            flywheel_offsets: self.flywheel.offsets(),
            traction_control: self.traction_control,
            balance_reset_epoch: self.balance_reset_epoch,
            filter_init_epoch: self.filter_init_epoch,
            filter_init_orientation: self.filter_init_orientation,
            tone_seq: self.tone_seq,
            tone_cmd: self.tone_cmd,
            imu_rate_epoch: self.imu_rate_epoch,
            imu_rate_update: self.imu_rate_update,
            configured_imu_rate: self.configured_imu_rate,
            imu_rate_now: self.imu_rate_now,
            imu_check_epoch: self.imu_check_epoch,
            imu_check_state: self.imu_check_state,
            imu_check_now: self.imu_check_now,
        }
    }

    pub(in crate::package) fn ride_telemetry_snapshot(
        &self,
    ) -> super::channels::RideTelemetrySnapshot {
        super::channels::RideTelemetrySnapshot {
            ride_data: self.all_data_payloads,
            motor_duty_raw: self.motor_duty_raw,
            remote_input: self.remote_control.input(),
            atr_accel_diff: self.atr.accel_diff,
            atr_speed_boost: self.atr.speed_boost,
            atr_transition_boost: self.atr.transition_boost,
            firmware_fault_code: self.alert_tracker.firmware_fault_code(),
            fatal_error: self.alert_tracker.fatal_error(),
            active_alert_mask: self.alert_tracker.active_alert_mask(),
            balance_reset_epoch: self.balance_reset_epoch,
            beeper_enabled: self.serialized_config.beeper_enabled(),
        }
    }

    pub(in crate::package) fn runtime_flags_snapshot(
        &self,
    ) -> super::channels::RuntimeFlagsSnapshot {
        super::channels::RuntimeFlagsSnapshot::pack(
            self.controller_input_source(),
            self.serialized_config.hardware_led_mode().id(),
            super::channels::RuntimeLedFlags {
                internal_capable: self.internal_leds_capable(),
                external_enabled: self
                    .serialized_config
                    .hardware_led_mode()
                    .uses_external_leds(),
            },
            super::channels::RuntimePackageFlags {
                is_running: self.is_running(),
                startup_configured: self.startup_configured(),
                bms_enabled: self.bms_enabled(),
            },
        )
    }

    pub(in crate::package) fn ingest_imu_telemetry(
        &mut self,
        tel: super::channels::ImuToMainTelemetry,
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
            self.imu_balance_pitch = tel.balance_pitch;
        }
        if tel.applied_balance_reset_epoch == self.balance_reset_epoch {
            self.all_data_payloads.balance_current = tel.balance_current;
            self.all_data_payloads.booster_torque = tel.booster_torque;
        }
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
        cmd: super::channels::ImuToneCommand,
    ) {
        self.tone_seq = self.tone_seq.wrapping_add(1);
        self.tone_cmd = cmd;
        #[cfg(test)]
        match cmd {
            super::channels::ImuToneCommand::None => {}
            super::channels::ImuToneCommand::Stop => self.test_imu.motor_control.stop_tone(),
            super::channels::ImuToneCommand::PlayTone {
                frequency,
                intensity,
            } => self.test_imu.motor_control.play_tone(
                frequency,
                intensity,
                self.imu_filter_frequency,
            ),
            super::channels::ImuToneCommand::PlayClick { current } => self
                .test_imu
                .motor_control
                .play_click(current, self.imu_filter_frequency),
        }
    }

    fn motor_torque_constant(&self) -> MotorTorqueConstant {
        self.motor_config
            .motor_torque_constant
            .unwrap_or(REFLOAT_COMPAT_TORQUE_CONSTANT)
    }

    #[cfg(test)]
    fn realtime_live_values(
        imu_elapsed: VescSeconds,
        imu_frequency: vescpkg_rs::SampleRate,
        latency_excess_ms: f32,
        remote: &RemoteControlState,
        modifiers: AtrReadings,
    ) -> FloatOutBoyRealtimeLiveValues {
        FloatOutBoyRealtimeLiveValues::new(
            imu_elapsed,
            imu_frequency,
            FloatOutBoyRealtimeControlLatency::from_milliseconds(latency_excess_ms),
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
        self.enqueue_tone_command(super::channels::ImuToneCommand::PlayClick {
            current: startup.click_current(),
        });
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
        self.test_imu.motor_control.apply(
            motor,
            run_state,
            self.smoothed_motor_erpm,
            system_time_ticks,
            (config.parking_brake_mode(), config.brake_current()),
            requested_current,
        )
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
            (pitch, roll, self.imu_balance_pitch)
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
    ) -> Option<(SystemInstant, DataRecorderSampleSnapshot)> {
        let control = self.main_to_imu_control();
        self.test_imu.apply_control(&control);
        let (accepted, now, frame) = self
            .test_imu
            .handle_callback_sample(sample, imu_ready, attitude, sampled_at, clock, motor);
        self.ingest_imu_telemetry(frame);
        accepted.then(|| (now, self.data_recorder_sample_snapshot()))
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
            self.balance_reset_epoch = self.balance_reset_epoch.wrapping_add(1);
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
        self.configured_imu_rate = imu_frequency;
        self.imu_rate_update = super::channels::ImuRateUpdate::Initialize;
        self.imu_rate_now = now;
        self.imu_rate_epoch = self.imu_rate_epoch.wrapping_add(1);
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
        if configured == self.configured_imu_rate {
            return;
        }
        let start = frequency_tracker::imu_start_frequency(configured);
        self.configured_imu_rate = configured;
        self.imu_rate_update = super::channels::ImuRateUpdate::Recalibrate;
        self.imu_rate_now = now;
        self.imu_rate_epoch = self.imu_rate_epoch.wrapping_add(1);
        self.imu_frequency = start;
        self.imu_filter_frequency = start;
        #[cfg(test)]
        {
            self.test_imu.imu_frequency.recalibrate(start, now);
        }
    }

    pub(super) fn reconfigure_main_loop_filters(&mut self, frequency: vescpkg_rs::SampleRate) {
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
            self.main_frequency_tracker
                .check(running, now, frequency_tracker::TRACKING_POLICY)
        {
            self.reconfigure_main_loop_filters(frequency);
        }
        self.imu_check_state = if running {
            super::channels::ImuCheckState::Running
        } else {
            super::channels::ImuCheckState::Stopped
        };
        self.imu_check_now = now;
        self.imu_check_epoch = self.imu_check_epoch.wrapping_add(1);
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
                config_runtime::refresh_disabled_state(self);
            }
            let _ = motor;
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
        self.filter_init_orientation = orientation;
        self.filter_init_epoch = self.filter_init_epoch.wrapping_add(1);
        let filter_instance = BalanceFilter::from_orientation(orientation);
        self.imu_balance_pitch = filter_instance.pitch();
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
        self.filter_init_orientation = balance_filter.orientation();
        self.filter_init_epoch = self.filter_init_epoch.wrapping_add(1);
        self.imu_balance_pitch = balance_filter.pitch();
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
        telemetry: &impl MotorTelemetry,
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
        telemetry: &impl MotorTelemetry,
        imu: &impl Imu,
        motor: &impl MotorOutput,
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
        motor: &impl MotorOutput,
        system_time_ticks: SystemInstant,
    ) -> (
        Option<ReadToken>,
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
