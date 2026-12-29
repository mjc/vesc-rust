//! Lock-free shared channels and capability tags for Float Out Boy.
//!
//! These channels keep the 1 kHz IMU callback completely free of mutex
//! acquisitions while keeping single-writer / single-producer / single-consumer
//! discipline enforced by zero-sized permission tokens from `vescpkg-rs`.

use super::motor_control::ParkingBrakeMode;
use super::state::{ControllerInputSource, FloatOutBoyFlywheelOffsets};
use crate::balance::LoopConfig;
use crate::config::FloatOutBoyConfigImage;
use crate::motor_torque::{MotorTorque, MotorTorqueConstant, REFLOAT_COMPAT_TORQUE_CONSTANT};
use crate::protocol::FloatOutBoyRideState;
use core::sync::atomic::{AtomicU32, Ordering};
use vescpkg_rs::{
    Angle, DirectionalCurrentLimits, ElectricalSpeed, FirmwareFaultWireCode, Frequency,
    ImuOrientation, MahonyPitchGain, MahonyRollGain, MotorCurrent, MotorCurrentLimit, Ratio, Rpm,
    SampleRate, SignedRatio, Speed, SystemInstant, VescSeconds, WireByte,
};

/// Zero-sized capability tag for the Main -> IMU control seqlock.
pub(in crate::package) struct MainToImuTag;

/// Zero-sized capability tag for the IMU -> Main telemetry seqlock.
pub(in crate::package) struct ImuToMainTag;

/// Zero-sized capability tag for the `AppData` / Recorder ride telemetry seqlock.
pub(in crate::package) struct RideTelemetryTag;

/// Zero-sized capability tag for the IMU -> Recorder SPSC producer.
pub(in crate::package) struct RecorderProdTag;

/// Zero-sized capability tag for the IMU -> Recorder SPSC consumer.
pub(in crate::package) struct RecorderConsTag;

/// Zero-sized write permissions passed from `FloatOutBoyShared` init to `FloatOutBoyImuRead`.
pub(in crate::package) struct ImuChannelPerms {
    pub(in crate::package) imu_tx: vescpkg_rs::WriterPerm<ImuToMainTag>,
    pub(in crate::package) recorder_tx: vescpkg_rs::ProducerPerm<RecorderProdTag>,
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

/// Packed snapshot of state-derived boolean and small enum runtime flags.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
pub(crate) struct RuntimeFlagsSnapshot(u32);

impl RuntimeFlagsSnapshot {
    #[inline]
    pub(in crate::package) const fn pack(
        controller_input_source: ControllerInputSource,
        hardware_led_mode_id: u8,
        leds: RuntimeLedFlags,
        package: RuntimePackageFlags,
    ) -> Self {
        let source = match controller_input_source {
            ControllerInputSource::Disabled => 0_u32,
            ControllerInputSource::Remote => 1_u32,
            ControllerInputSource::Ppm => 2_u32,
        };
        let mut bits = (source & CONTROLLER_SOURCE_MASK) << CONTROLLER_SOURCE_SHIFT;
        bits |=
            (u32::from_le_bytes([hardware_led_mode_id, 0, 0, 0]) & LED_MODE_MASK) << LED_MODE_SHIFT;
        if leds.internal_capable {
            bits |= INTERNAL_LEDS_CAPABLE_BIT;
        }
        if leds.external_enabled {
            bits |= EXTERNAL_LEDS_ENABLED_BIT;
        }
        if package.is_running {
            bits |= IS_RUNNING_BIT;
        }
        if package.startup_configured {
            bits |= STARTUP_CONFIGURED_BIT;
        }
        if package.bms_enabled {
            bits |= BMS_ENABLED_BIT;
        }
        Self(bits)
    }

    #[inline]
    pub(in crate::package) const fn bits(self) -> u32 {
        self.0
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
    pub(in crate::package) const fn is_running(self) -> bool {
        self.0 & IS_RUNNING_BIT != 0
    }

    #[inline]
    pub(in crate::package) const fn startup_configured(self) -> bool {
        self.0 & STARTUP_CONFIGURED_BIT != 0
    }

    #[inline]
    pub(crate) const fn bms_enabled(self) -> bool {
        self.0 & BMS_ENABLED_BIT != 0
    }
}

#[derive(Clone, Copy)]
pub(in crate::package) struct RuntimeLedFlags {
    pub(in crate::package) internal_capable: bool,
    pub(in crate::package) external_enabled: bool,
}

#[derive(Clone, Copy)]
pub(in crate::package) struct RuntimePackageFlags {
    pub(in crate::package) is_running: bool,
    pub(in crate::package) startup_configured: bool,
    pub(in crate::package) bms_enabled: bool,
}

/// Wait-free atomic publication cell for [`RuntimeFlagsSnapshot`].
///
/// Recorder flags are stored in separate `AtomicFlag` fields on
/// `FloatOutBoyShared` so state updates never clobber recorder updates and no
/// CAS loop is needed.
#[derive(Default)]
#[repr(transparent)]
pub(in crate::package) struct PublishedRuntimeFlags(AtomicU32);

impl PublishedRuntimeFlags {
    #[inline]
    pub(in crate::package) const fn new() -> Self {
        Self(AtomicU32::new(0))
    }

    #[inline]
    pub(in crate::package) fn store(&self, snapshot: RuntimeFlagsSnapshot) {
        self.0.store(snapshot.bits(), Ordering::Release);
    }

    #[inline]
    pub(in crate::package) fn load(&self) -> RuntimeFlagsSnapshot {
        RuntimeFlagsSnapshot(self.0.load(Ordering::Acquire))
    }
}

/// Motor-current tone command published from Main to IMU.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(in crate::package) enum ImuToneCommand {
    #[default]
    None,
    Stop,
    PlayTone {
        frequency: Frequency,
        intensity: MotorCurrent,
    },
    PlayClick {
        current: WireByte,
    },
}

/// Complete control snapshot published from Main/Config/AppData to the 1 kHz IMU callback.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct MainToImuControl {
    pub(in crate::package) active_balance_loop_config: LoopConfig,
    pub(in crate::package) parking_brake_mode: ParkingBrakeMode,
    pub(in crate::package) brake_current: MotorCurrent,
    pub(in crate::package) ride_state: FloatOutBoyRideState,
    pub(in crate::package) setpoint_board: Angle,
    pub(in crate::package) setpoint_brake_tilt: Angle,
    pub(in crate::package) electrical_speed: ElectricalSpeed,
    pub(in crate::package) motor_current: MotorCurrent,
    pub(in crate::package) vehicle_speed: Speed,
    pub(in crate::package) smoothed_motor_erpm: Rpm,
    pub(in crate::package) motor_current_limits: DirectionalCurrentLimits<MotorCurrentLimit>,
    pub(in crate::package) motor_torque_constant: MotorTorqueConstant,
    pub(in crate::package) move_target: Option<Speed>,
    pub(in crate::package) mahony_kp: MahonyPitchGain,
    pub(in crate::package) mahony_kp_roll: MahonyRollGain,
    pub(in crate::package) flywheel_offsets: FloatOutBoyFlywheelOffsets,
    pub(in crate::package) traction_control: bool,
    pub(in crate::package) balance_reset_epoch: u32,
    pub(in crate::package) filter_init_epoch: u32,
    pub(in crate::package) filter_init_orientation: ImuOrientation,
    pub(in crate::package) tone_seq: u32,
    pub(in crate::package) tone_cmd: ImuToneCommand,
    pub(in crate::package) imu_rate_epoch: u32,
    pub(in crate::package) imu_rate_update: ImuRateUpdate,
    pub(in crate::package) configured_imu_rate: SampleRate,
    pub(in crate::package) imu_rate_now: SystemInstant,
    pub(in crate::package) imu_check_epoch: u32,
    pub(in crate::package) imu_check_state: ImuCheckState,
    pub(in crate::package) imu_check_now: SystemInstant,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum ImuRateUpdate {
    Initialize,
    #[default]
    Recalibrate,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum ImuCheckState {
    Running,
    #[default]
    Stopped,
}

impl Default for MainToImuControl {
    fn default() -> Self {
        let config = FloatOutBoyConfigImage::default();
        let filter = config.filter();
        let motor_control = config.motor_control();
        Self {
            active_balance_loop_config: config.balance_loop_config(),
            parking_brake_mode: motor_control.parking_brake_mode(),
            brake_current: motor_control.brake_current(),
            ride_state: FloatOutBoyRideState::default(),
            setpoint_board: Angle::ZERO,
            setpoint_brake_tilt: Angle::ZERO,
            electrical_speed: ElectricalSpeed::default(),
            motor_current: MotorCurrent::ZERO,
            vehicle_speed: Speed::ZERO,
            smoothed_motor_erpm: Rpm::ZERO,
            motor_current_limits: DirectionalCurrentLimits::default(),
            motor_torque_constant: REFLOAT_COMPAT_TORQUE_CONSTANT,
            move_target: None,
            mahony_kp: filter.mahony_kp(),
            mahony_kp_roll: filter.mahony_kp_roll(),
            flywheel_offsets: FloatOutBoyFlywheelOffsets::default(),
            traction_control: false,
            balance_reset_epoch: 0,
            filter_init_epoch: 0,
            filter_init_orientation: crate::balance::BalanceFilter::default().orientation(),
            tone_seq: 0,
            tone_cmd: ImuToneCommand::None,
            imu_rate_epoch: 0,
            imu_rate_update: ImuRateUpdate::Recalibrate,
            configured_imu_rate: SampleRate::from_hertz(0.0),
            imu_rate_now: SystemInstant::from_ticks(0),
            imu_check_epoch: 0,
            imu_check_state: ImuCheckState::Stopped,
            imu_check_now: SystemInstant::from_ticks(0),
        }
    }
}

/// Complete telemetry snapshot published from the 1 kHz IMU callback to Main/AppData.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(in crate::package) struct ImuToMainTelemetry {
    pub(in crate::package) balance_current: MotorCurrent,
    pub(in crate::package) booster_torque: MotorTorque,
    pub(in crate::package) balance_pitch: Angle,
    pub(in crate::package) roll: Angle,
    pub(in crate::package) pitch: Angle,
    pub(in crate::package) imu_elapsed: VescSeconds,
    pub(in crate::package) imu_frequency: SampleRate,
    pub(in crate::package) imu_filter_frequency: SampleRate,
    pub(in crate::package) latency_excess_ms: f32,
    pub(in crate::package) last_sample_ticks: SystemInstant,
    pub(in crate::package) sample_seq: u32,
    pub(in crate::package) applied_balance_reset_epoch: u32,
}

/// Wait-free snapshot published by Main/Config for `AppData` telemetry and data recorder draining.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(in crate::package) struct RideTelemetrySnapshot {
    pub(in crate::package) ride_data: super::RideData,
    pub(in crate::package) motor_duty_raw: Ratio,
    pub(in crate::package) remote_input: SignedRatio,
    pub(in crate::package) atr_accel_diff: f32,
    pub(in crate::package) atr_speed_boost: f32,
    pub(in crate::package) atr_transition_boost:
        crate::protocol::FloatOutBoyRealtimeAtrTransitionBoost,
    pub(in crate::package) firmware_fault_code: FirmwareFaultWireCode,
    pub(in crate::package) fatal_error: bool,
    pub(in crate::package) active_alert_mask: u32,
    pub(in crate::package) balance_reset_epoch: u32,
    pub(in crate::package) beeper_enabled: bool,
}

/// One compact IMU sample frame queued lock-free for the data recorder consumer.
///
/// Stores only the timestamp and IMU-produced fields actually encoded by
/// `FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS` (28 bytes/frame -> 448 bytes for 16 slots).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(in crate::package) struct RecorderSampleFrame {
    pub(in crate::package) timestamp: SystemInstant,
    pub(in crate::package) balance_current: MotorCurrent,
    pub(in crate::package) balance_pitch: Angle,
    pub(in crate::package) pitch: Angle,
    pub(in crate::package) imu_elapsed: VescSeconds,
    pub(in crate::package) imu_frequency: SampleRate,
    pub(in crate::package) latency_excess_ms: f32,
}

impl RecorderSampleFrame {
    #[inline]
    pub(in crate::package) const fn from_imu(
        timestamp: SystemInstant,
        imu: ImuToMainTelemetry,
    ) -> Self {
        Self {
            timestamp,
            balance_current: imu.balance_current,
            balance_pitch: imu.balance_pitch,
            pitch: imu.pitch,
            imu_elapsed: imu.imu_elapsed,
            imu_frequency: imu.imu_frequency,
            latency_excess_ms: imu.latency_excess_ms,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::package::imu_callback::FloatOutBoyImuRead;
    use crate::package::state::FloatOutBoyPackageState;
    use crate::package::test_support::{
        sample_all_data_payloads_with_ride_state, stationary_imu_sample,
    };
    use crate::package::{FloatOutBoyShared, RideData};
    use crate::protocol::{
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand, FloatOutBoyMode,
        FloatOutBoyRunState,
    };
    use vescpkg_rs::test_support::FirmwareTest;
    use vescpkg_rs::{
        AppDataReply, Current, FirmwareEffects, ImuReadHandler, MAX_APP_DATA_PAYLOAD_LEN,
        MotorCurrent, NoSlowIo,
    };

    #[test]
    fn runtime_flags_pack_and_unpack_every_field() {
        for source in [
            ControllerInputSource::Disabled,
            ControllerInputSource::Remote,
            ControllerInputSource::Ppm,
        ] {
            for mode in [0_u8, 1, 5, 15] {
                for bits in 0_u8..32 {
                    let internal = bits & 1 != 0;
                    let external = bits & 2 != 0;
                    let running = bits & 4 != 0;
                    let configured = bits & 8 != 0;
                    let bms = bits & 16 != 0;
                    let flags = PublishedRuntimeFlags::new();
                    flags.store(RuntimeFlagsSnapshot::pack(
                        source,
                        mode,
                        RuntimeLedFlags {
                            internal_capable: internal,
                            external_enabled: external,
                        },
                        RuntimePackageFlags {
                            is_running: running,
                            startup_configured: configured,
                            bms_enabled: bms,
                        },
                    ));
                    let loaded = flags.load();
                    assert_eq!(loaded.controller_input_source(), source);
                    assert_eq!(loaded.hardware_led_mode_id(), mode);
                    assert_eq!(loaded.internal_leds_capable(), internal);
                    assert_eq!(loaded.external_leds_enabled(), external);
                    assert_eq!(loaded.is_running(), running);
                    assert_eq!(loaded.startup_configured(), configured);
                    assert_eq!(loaded.bms_enabled(), bms);
                }
            }
        }
    }

    #[test]
    fn imu_read_queues_recorder_frames_only_when_active_and_drain_flushes_them() {
        let firmware = FirmwareTest::new();
        firmware.set_imu_ready(true);
        let state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
        let (shared, perms) = FloatOutBoyShared::from_state_with_imu_perms_for_test(state);
        let mut imu = FloatOutBoyImuRead::from_perms_for_test(perms);
        let mut lock = NoSlowIo::new_for_test();

        // Recorder starts inactive: IMU sample must NOT enqueue anything.
        firmware.set_clock_ticks(10);
        imu.read(
            &shared,
            stationary_imu_sample(Angle::ZERO),
            firmware.firmware(),
            &mut lock,
        );
        assert!(shared.recorder_queue.is_empty());
        assert!(!shared.recorder_active.is_set());

        // Start recording via AppData command -> recorder_active flips on.
        let mut effects = FirmwareEffects::new_for_test();
        let mut buf = [0_u8; MAX_APP_DATA_PAYLOAD_LEN];
        let mut reply = AppDataReply::new_for_test(&mut buf);
        let start_pkt = [
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::DataRecord.id(),
            1,
            1,
            1,
        ];
        assert!(crate::package::callbacks::dispatch_app_data(
            &shared,
            *firmware.firmware(),
            &mut effects,
            &firmware.telemetry(),
            &mut reply,
            &start_pkt,
            &mut || SystemInstant::from_ticks(15),
        ));
        assert!(shared.recorder_active.is_set());

        // Now IMU pushes lock-free frames without touching data_recorder mutex.
        firmware.set_clock_ticks(20);
        imu.read(
            &shared,
            stationary_imu_sample(Angle::ZERO),
            firmware.firmware(),
            &mut lock,
        );
        assert_eq!(shared.recorder_queue.len(), 1);

        // Requesting the header drains queued IMU frames automatically.
        let mut buf = [0_u8; MAX_APP_DATA_PAYLOAD_LEN];
        let mut reply = AppDataReply::new_for_test(&mut buf);
        let header_pkt = [
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::DataRecord.id(),
            2,
            1,
        ];
        assert!(crate::package::callbacks::dispatch_app_data(
            &shared,
            *firmware.firmware(),
            &mut effects,
            &firmware.telemetry(),
            &mut reply,
            &header_pkt,
            &mut || SystemInstant::from_ticks(25),
        ));
        assert!(shared.recorder_queue.is_empty());
        let bytes = reply.staged_bytes().expect("header reply");
        assert_eq!(&bytes[2..6], &1_u32.to_be_bytes());
    }

    #[test]
    fn stale_pre_reset_imu_telemetry_does_not_overwrite_zeroed_balance_current() {
        let mut state = FloatOutBoyPackageState::new(RideData::default());
        let initial = state.main_to_imu_control();
        assert_eq!(initial.balance_reset_epoch, 0);

        // Simulate a reset epoch bump (like engage / startup->ready).
        state.initialize_balance_filter(crate::balance::BalanceFilter::default().orientation());
        state.refresh_idle_epoch(SystemInstant::from_ticks(10));
        // Bump reset epoch through a fresh frame with epoch 0 still holding old current.
        let mut frame = ImuToMainTelemetry {
            balance_current: MotorCurrent::new(Current::from_amps(12.5)),
            sample_seq: 1,
            applied_balance_reset_epoch: 0,
            last_sample_ticks: SystemInstant::from_ticks(5),
            ..ImuToMainTelemetry::default()
        };
        state.ingest_imu_telemetry(frame);
        assert_f32_eq!(
            state
                .all_data_payloads()
                .balance_current()
                .current()
                .as_amps(),
            12.5
        );

        // Reset via handle_imu_control_sample path: run startup->ready transition.
        let firmware = FirmwareTest::new();
        firmware.set_imu_ready(true);
        let mut local = crate::package::state::MainLoopLocalState::for_state(&state);
        state.refresh_runtime_state(
            &mut local,
            &firmware.telemetry(),
            &firmware.imu(),
            SystemInstant::from_ticks(20),
        );
        assert_f32_eq!(
            state
                .all_data_payloads()
                .balance_current()
                .current()
                .as_amps(),
            0.0
        );
        let new_epoch = state.main_to_imu_control().balance_reset_epoch;
        assert_eq!(new_epoch, 1);

        // A stale IMU telemetry snapshot from epoch 0 must NOT restore 12.5 A.
        frame.sample_seq = 2;
        frame.applied_balance_reset_epoch = 0;
        state.ingest_imu_telemetry(frame);
        assert_f32_eq!(
            state
                .all_data_payloads()
                .balance_current()
                .current()
                .as_amps(),
            0.0
        );

        // Once IMU publishes with the new epoch, its current is accepted again.
        frame.sample_seq = 3;
        frame.applied_balance_reset_epoch = new_epoch;
        frame.balance_current = MotorCurrent::new(Current::from_amps(2.5));
        state.ingest_imu_telemetry(frame);
        assert_f32_eq!(
            state
                .all_data_payloads()
                .balance_current()
                .current()
                .as_amps(),
            2.5
        );
    }
}
