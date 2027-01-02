use super::{
    FloatOutBoyImuRead, ImuChannelPerms, ImuCore, ImuRateUpdate, ImuToMainTelemetry,
    ImuToneCommand, MainToImuConfigPayload, MainToImuControl, MainToImuEventsPayload,
    MainToImuFast, ToneParams,
};
use crate::balance::BalanceFilter;
use crate::config::FloatOutBoyConfigImage;
use crate::package::FloatOutBoyPackageState;
use crate::package::motor_control::ParkingBrakeMode;
use crate::package::test_support::{balance_filter_with_pitch, board, edit_config, run_in_package};
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::*;

impl super::AcceptedSample {
    pub(in crate::package) fn frame_for_test(&self) -> &ImuToMainTelemetry {
        &self.frame
    }
}

impl Default for ImuCore {
    fn default() -> Self {
        Self::new()
    }
}

impl ImuCore {
    pub(in crate::package) fn new() -> Self {
        use vescpkg_rs::pin_init::PtrPinWith;
        *core::pin::Pin::into_inner(
            Box::pin_with(Self::init_in_place(BalanceFilter::default()))
                .expect("infallible initializer"),
        )
    }

    pub(in crate::package) fn apply_control(&mut self, control: &MainToImuControl) {
        self.install_control(&control.fast);
        self.last_control.cfg = control.cfg;
        self.configure_filter();
        self.apply_events(&control.events);
    }
}

impl FloatOutBoyImuRead {
    pub(in crate::package) fn from_perms_for_test(perms: ImuChannelPerms) -> Self {
        Self {
            core: ImuCore::new(),
            last_control_seq: vescpkg_rs::SeqlockVersion::UNINITIALIZED,
            imu_tx: perms.imu_tx,
            recorder_tx: perms.recorder_tx,
            recorder: super::RecorderSampler::default(),
        }
    }

    pub(in crate::package) fn set_core_for_test(&mut self, mut core: ImuCore) {
        // Each simulated tick has new seqlocks. Versions from the previous
        // channels cannot identify their contents, even when both start at zero.
        core.last_control.fast.cfg_ver = SeqlockVersion::UNINITIALIZED;
        core.last_control.fast.events_ver = SeqlockVersion::UNINITIALIZED;
        self.core = core;
    }

    pub(in crate::package) fn into_core_for_test(self) -> ImuCore {
        self.core
    }
}

#[test]
fn tone_events_apply_once_across_the_main_to_imu_channel() {
    use super::ImuEventsTag;

    let mut core = ImuCore::new();
    let rate = core.imu_frequency.filter_frequency();
    let mut expected = core.motor_control;
    let mut events = MainToImuEventsPayload::default();
    let (channel, mut tx) = Seqlock::<_, ImuEventsTag>::new_pair(events);
    let frequency = Frequency::from_hertz(110.0);
    let intensity = MotorCurrent::new(Current::from_amps(2.0));
    let current = WireByte::new(37);

    assert!(events.request_tone(ImuToneCommand::Play(ToneParams {
        frequency,
        intensity,
    })));
    channel.write_ref(&mut tx, &events);
    core.apply_events(&channel.try_read().unwrap());
    expected.play_tone(frequency, intensity, rate);
    assert_eq!(core.motor_control, expected);

    assert!(events.request_tone(ImuToneCommand::Click(current)));
    channel.write_ref(&mut tx, &events);
    core.apply_events(&channel.try_read().unwrap());
    expected.play_click(current, rate);
    assert_eq!(core.motor_control, expected);

    core.motor_control.stop_tone();
    core.apply_events(&channel.try_read().unwrap());
    assert_eq!(core.motor_control, super::MotorControl::default());

    core.motor_control = expected;
    assert!(events.request_tone(ImuToneCommand::Stop));
    channel.write_ref(&mut tx, &events);
    core.apply_events(&channel.try_read().unwrap());
    assert_eq!(core.motor_control, super::MotorControl::default());
}

#[test]
fn rate_changes_retune_sustained_output_without_replaying_clicks() {
    let mut core = ImuCore::new();
    let mut events = MainToImuEventsPayload::default();
    let tone = ToneParams {
        frequency: Frequency::from_hertz(70.0),
        intensity: MotorCurrent::new(Current::from_amps(2.0)),
    };
    assert!(events.request_tone(ImuToneCommand::Play(tone)));
    core.apply_events(&events);
    let mut expected = core.motor_control;
    assert!(!events.request_tone(ImuToneCommand::Play(tone)));
    events.imu_rate_epoch = 1;
    events.imu_rate_update = ImuRateUpdate::Initialize;
    events.configured_imu_rate = SampleRate::from_hertz(1_400.0);
    core.apply_events(&events);
    expected.play_tone(tone.frequency, tone.intensity, events.configured_imu_rate);
    assert_eq!(core.motor_control, expected);
    assert_eq!(core.last_tone_seq, 1);

    assert!(events.request_tone(ImuToneCommand::Click(WireByte::new(12))));
    core.apply_events(&events);
    core.motor_control.stop_tone();
    events.imu_rate_epoch = 2;
    events.configured_imu_rate = SampleRate::from_hertz(700.0);
    core.apply_events(&events);
    assert_eq!(core.motor_control, super::MotorControl::default());
}

#[test]
fn balance_reset_epoch_clears_the_imu_owned_move_integrator() {
    let mut core = ImuCore::new();
    core.move_integral = MotorTorque::from_newton_meters(4.0);
    core.apply_events(&MainToImuEventsPayload {
        balance_reset_epoch: 1,
        ..Default::default()
    });

    assert_eq!(core.move_integral, MotorTorque::ZERO);
}

#[test]
fn default_imu_control_matches_config_image_defaults() {
    let config = FloatOutBoyConfigImage::default();
    let motor_control = config.motor_control();
    let filter = config.filter();
    let cfg = ImuCore::new().last_control.cfg;
    let balance_filter = BalanceFilter::default();

    assert_eq!(cfg.brake_current, motor_control.brake_current());
    assert_eq!(cfg.parking_brake_mode, motor_control.parking_brake_mode());
    assert_eq!(cfg.active_balance_loop_config, config.balance_loop_config());
    assert_eq!(cfg.mahony_kp, filter.mahony_kp());
    assert_eq!(cfg.mahony_kp_roll, filter.mahony_kp_roll());
    assert_eq!(
        balance_filter.configured_gains(),
        (filter.mahony_kp(), filter.mahony_kp_roll())
    );
}

fn pitch_rate_imu_sample() -> ImuReadSample {
    ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(0.0)),
            ImuAccelerationY::new(AccelerationG::from_g(0.0)),
            ImuAccelerationZ::new(AccelerationG::from_g(1.0)),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_degrees_per_second(0.0)),
            ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(1.0)),
            ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(0.0)),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::new(MagneticFluxDensity::from_microteslas(0.0)),
            ImuMagneticFieldY::new(MagneticFluxDensity::from_microteslas(0.0)),
            ImuMagneticFieldZ::new(MagneticFluxDensity::from_microteslas(0.0)),
        ),
        VescSeconds::from_seconds(0.1),
    )
}

#[test]
fn imu_read_handler_updates_float_out_boy_balance_filter() {
    let telemetry = FirmwareTest::new().with_motor_current_limits(
        MotorCurrentLimit::new(Current::from_amps(40.0)),
        MotorCurrentLimit::new(Current::from_amps(40.0)),
    );
    telemetry.set_imu_ready(true);
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            AngleCurrentGain::new(10.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP2_FIELD,
            RateCurrentGain::new(0.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KI_FIELD,
            IntegralCurrentGain::new(0.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BOOSTER_CURRENT_FIELD,
            MotorCurrent::new(Current::ZERO)
        ));
    });
    telemetry
        .set_imu_orientation(balance_filter_with_pitch(Angle::from_degrees(5.0)).orientation());
    state.refresh_motor_config_runtime_state(telemetry.telemetry(), telemetry.settings());

    assert!(run_in_package(&telemetry, &mut state, |package| {
        package.dispatch_imu_read(pitch_rate_imu_sample())
    }));
    assert_eq!(telemetry.current_command_count(), 1);
    assert!(!telemetry.commanded_current().current().is_zero());

    // C map: `imu_ref_callback` applies each sample to the balance filter,
    // runs PID, and applies motor control before returning.
    assert!(state.all_data_payloads().balance_pitch().as_radians() > 0.0);
}

#[test]
fn imu_callback_state_update_feeds_normal_balance_pitch_like_float_out_boy_loop() {
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);

    assert!(run_in_package(&telemetry, &mut state, |package| {
        package.dispatch_imu_read(pitch_rate_imu_sample())
    }));
    state.refresh_runtime_state(telemetry.telemetry(), &imu, SystemInstant::from_ticks(0));

    // Upstream `imu_ref_callback` updates the balance filter at
    // `third_party/float-out-boy/src/main.c:760-765`; the main loop copies that
    // filter into `imu.balance_pitch` at `third_party/float-out-boy/src/imu.c:35-41`
    // before RUNNING PID reads it at `third_party/float-out-boy/src/pid.c:40`.
    assert!(state.all_data_payloads().balance_pitch().as_radians() > 0.0);
}

fn delayed_callback(start: u32, end: u32, ticks: u32) -> (FirmwareTest, FloatOutBoyPackageState) {
    let firmware = FirmwareTest::new().with_motor_current_limits(
        MotorCurrentLimit::new(Current::from_amps(40.0)),
        MotorCurrentLimit::new(Current::from_amps(40.0)),
    );
    firmware.set_imu_ready(true);
    firmware.set_timer_ticks(start);
    firmware.set_clock_ticks(0);
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            AngleCurrentGain::new(10.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP2_FIELD,
            RateCurrentGain::new(0.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KI_FIELD,
            IntegralCurrentGain::new(0.0)
        ));
    });
    firmware.set_imu_orientation(balance_filter_with_pitch(Angle::from_degrees(5.0)).orientation());
    state.refresh_motor_config_runtime_state(firmware.telemetry(), firmware.settings());
    state.initialize_imu_timeout(SystemInstant::from_ticks(0));

    let clock = firmware.clock();
    let imu = firmware.imu();
    let sampled_at = clock.high_res_now();
    let ready = imu.is_ready();
    let attitude = (imu.pitch(), imu.roll());
    firmware.set_timer_ticks(end);
    firmware.set_clock_ticks(ticks);
    state.handle_imu_callback_sample(
        pitch_rate_imu_sample(),
        ready,
        attitude,
        sampled_at,
        clock,
        firmware.motor(),
    );
    (firmware, state)
}

#[test]
fn imu_callback_rejects_expired_prelock_sample_without_refreshing_watchdog_or_running_pid() {
    // A 100 ms lock wait at 1 MHz reaches the timeout exactly.
    let (firmware, mut state) = delayed_callback(0, 100_000, 1_000);
    assert_eq!(firmware.current_command_count(), 0);

    let timed_out_at = SystemInstant::from_ticks(1_001);
    firmware.set_clock_ticks(timed_out_at.as_ticks());
    state.refresh_main_loop_runtime_state(
        firmware.telemetry(),
        &firmware.imu(),
        firmware.motor(),
        AdcVoltage::new(Voltage::ZERO),
        AdcVoltage::new(Voltage::ZERO),
        timed_out_at,
    );
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Ready
    );
    assert_eq!(
        state.all_data_payloads().ride_state().stop_condition(),
        crate::protocol::FloatOutBoyStopCondition::ImuTimeout
    );
}

#[test]
fn imu_callback_sample_age_boundary_accepts_sub_100ms_and_handles_timer_wrap() {
    for (age, expected) in [
        (0.0, true),
        (0.099_999, true),
        (0.1, false),
        (-0.001, false),
        (f32::NAN, false),
        (f32::INFINITY, false),
    ] {
        assert_eq!(
            FloatOutBoyPackageState::accept_imu_callback_sample(VescSeconds::from_seconds(age)),
            expected,
            "age={age}"
        );
    }
    // Across timer wrap, 99,999 ticks at 1 MHz still passes.
    let (firmware, state) = delayed_callback(u32::MAX - 49_999, 49_999, 999);
    assert_eq!(firmware.current_command_count(), 1);
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Running
    );
}

#[test]
fn only_ready_can_publish_a_remote_move_and_timeout_overrides_it() {
    use super::MotorRequest;
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    let now = SystemInstant::from_ticks(30_001);
    state.initialize_shared_time_epochs(SystemInstant::from_ticks(0));
    state.handle_remote_command(now, 127);
    assert!(matches!(
        state.main_to_imu_fast().request,
        MotorRequest::Remote(_)
    ));

    state.set_run_state_for_test(FloatOutBoyRunState::Running);
    assert!(matches!(
        state.main_to_imu_fast().request,
        MotorRequest::Balance(_)
    ));
    state.set_run_state_for_test(FloatOutBoyRunState::Startup);
    assert_eq!(state.main_to_imu_fast().request, MotorRequest::IdleBrake);

    state.set_run_state_for_test(FloatOutBoyRunState::Ready);
    state.initialize_imu_timeout(SystemInstant::from_ticks(0));
    assert!(state.imu_timeout.check(now));
    assert!(matches!(
        state.main_to_imu_fast().request,
        MotorRequest::ResumeBrake(_)
    ));
    state.set_run_state_for_test(FloatOutBoyRunState::Disabled);
    assert_eq!(state.main_to_imu_fast().request, MotorRequest::Disabled);
}

#[test]
fn refresh_control_is_transactional_on_events_or_cfg_version_mismatch() {
    use crate::package::FloatOutBoyShared;

    let state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    let (shared, imu_perms, _app_perms, mut tokens) =
        FloatOutBoyShared::from_state_with_perms_for_test(state);
    let mut imu = FloatOutBoyImuRead::from_perms_for_test(imu_perms);

    let defaults = imu.core.last_control;
    assert!(imu.refresh_control(&shared));
    assert!(!imu.refresh_control(&shared));
    imu.core.move_integral = MotorTorque::from_newton_meters(3.0);
    let baseline_core = imu.core.clone();
    let baseline_fast = baseline_core.last_control.fast;
    let baseline_seq = imu.last_control_seq;
    let next_events_payload = MainToImuEventsPayload {
        balance_reset_epoch: 42,
        ..MainToImuEventsPayload::default()
    };
    let next_events_ver = shared
        .main_to_imu_events
        .write_ref_version(&mut tokens.main_seed.tx.events_tx, &next_events_payload);
    let next_cfg_payload = MainToImuConfigPayload {
        brake_current: MotorCurrent::new(Current::from_amps(34.5)),
        parking_brake_mode: ParkingBrakeMode::ALWAYS,
        motor_current_limits: DirectionalCurrentLimits::new(
            MotorCurrentLimit::new(Current::from_amps(41.0)),
            MotorCurrentLimit::new(Current::from_amps(42.0)),
        ),
        motor_torque_constant:
            crate::motor_torque::MotorTorqueConstant::try_from_newton_meters_per_amp(0.25).unwrap(),
        mahony_kp: MahonyPitchGain::new(1.75),
        ..defaults.cfg
    };
    let next_cfg_ver = shared
        .main_to_imu_cfg
        .write_ref_version(&mut tokens.main_seed.tx.cfg_tx, &next_cfg_payload);
    let mut publish = |fast: &MainToImuFast| {
        shared
            .main_to_imu
            .write_ref(&mut tokens.main_seed.tx.tx, fast);
    };
    let stale_cfg = vescpkg_rs::SeqlockVersion::UNINITIALIZED;
    let stale_events = vescpkg_rs::SeqlockVersion::UNINITIALIZED;
    for (cfg_ver, events_ver) in [
        (next_cfg_ver, stale_events),
        (stale_cfg, next_events_ver),
        (stale_cfg, baseline_fast.events_ver),
    ] {
        let rejected = MainToImuFast {
            cfg_ver,
            events_ver,
            request: super::MotorRequest::ResumeBrake(super::IdleBrakeState::released_at(
                SystemInstant::from_ticks(77),
            )),
            ..baseline_fast
        };
        publish(&rejected);
        // Retrying the same publication must also be side-effect free.
        for _ in 0..2 {
            assert!(!imu.refresh_control(&shared));
            assert_eq!(imu.core, baseline_core);
            assert_eq!(imu.last_control_seq, baseline_seq);
        }
    }

    // A fast-only refresh cannot apply an event left in staging by the failure.
    publish(&baseline_fast);
    assert!(imu.refresh_control(&shared));
    assert_eq!(imu.core, baseline_core);
    assert_ne!(imu.last_control_seq, baseline_seq);

    let matching_fast = MainToImuFast {
        cfg_ver: next_cfg_ver,
        events_ver: next_events_ver,
        ..baseline_fast
    };
    publish(&matching_fast);
    assert!(imu.refresh_control(&shared));
    assert_eq!(imu.core.last_control.cfg, next_cfg_payload);
    assert_eq!(imu.core.last_balance_reset_epoch, 42);
    assert_eq!(imu.core.move_integral, MotorTorque::ZERO);
    assert_eq!(
        imu.core.balance_filter.configured_gains().0,
        next_cfg_payload.mahony_kp
    );
    assert_eq!(imu.core.last_control.fast.cfg_ver, next_cfg_ver);
    assert_eq!(imu.core.last_control.fast.events_ver, next_events_ver);
    assert_ne!(imu.last_control_seq, baseline_seq);

    // New gains with an unchanged event version must not repeat the reset.
    imu.core.move_integral = MotorTorque::from_newton_meters(3.0);
    let gains_only = MainToImuConfigPayload {
        mahony_kp: MahonyPitchGain::new(2.0),
        ..next_cfg_payload
    };
    let cfg_ver = shared
        .main_to_imu_cfg
        .write_ref_version(&mut tokens.main_seed.tx.cfg_tx, &gains_only);
    publish(&MainToImuFast {
        cfg_ver,
        ..matching_fast
    });
    assert!(imu.refresh_control(&shared));
    assert_eq!(
        imu.core.balance_filter.configured_gains().0,
        gains_only.mahony_kp
    );
    assert_eq!(imu.core.move_integral, MotorTorque::from_newton_meters(3.0));
}

#[test]
fn event_only_rate_change_preserves_gains_and_integrator() {
    let state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    let (shared, imu_perms, _, mut tokens) =
        crate::package::FloatOutBoyShared::from_state_with_perms_for_test(state);
    let mut imu = FloatOutBoyImuRead::from_perms_for_test(imu_perms);
    assert!(imu.refresh_control(&shared));
    imu.core.move_integral = MotorTorque::from_newton_meters(3.0);
    let gains = imu.core.balance_filter.configured_gains();
    let mut events = shared.main_to_imu_events.try_read().unwrap();
    events.imu_rate_epoch = 18;
    events.configured_imu_rate = SampleRate::from_hertz(250.0);
    let events_ver = shared
        .main_to_imu_events
        .write_ref_version(&mut tokens.main_seed.tx.events_tx, &events);
    shared.main_to_imu.write_ref(
        &mut tokens.main_seed.tx.tx,
        &MainToImuFast {
            events_ver,
            ..imu.core.last_control.fast
        },
    );
    assert!(imu.refresh_control(&shared));
    assert_eq!(imu.core.last_imu_rate_epoch, 18);
    assert_eq!(
        imu.core.imu_frequency.frequency(),
        events.configured_imu_rate
    );
    assert_eq!(imu.core.balance_filter.configured_gains(), gains);
    assert_eq!(imu.core.move_integral, MotorTorque::from_newton_meters(3.0));
}

#[test]
fn publish_outputs_skips_rejected_samples() {
    use crate::package::{FloatOutBoyShared, state::RecorderStatus};

    let firmware = FirmwareTest::new();
    let state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Flywheel);
    let (shared, imu_perms, _app_perms, _tokens) =
        FloatOutBoyShared::from_state_with_perms_for_test(state);
    shared
        .recorder_status
        .store(RecorderStatus::recording(1, core::num::NonZeroU8::MIN));
    let mut imu = FloatOutBoyImuRead::from_perms_for_test(imu_perms);
    assert!(imu.refresh_control(&shared));

    let clock = firmware.clock();
    firmware.set_timer_ticks(0);
    let start = clock.high_res_now();
    assert_eq!(shared.imu_to_main.try_read(), None);
    imu.process_sample(
        &shared,
        pitch_rate_imu_sample(),
        true,
        (Angle::ZERO, Angle::ZERO),
        start,
        (clock, firmware.motor()),
    );
    let first_version = shared.imu_to_main.version();
    let first = shared.imu_to_main.try_read().unwrap();
    assert_eq!(shared.recorder_queue.len(), 1);

    firmware.set_timer_ticks(100_000);
    imu.process_sample(
        &shared,
        pitch_rate_imu_sample(),
        true,
        (Angle::from_degrees(88.0), Angle::ZERO),
        start,
        (clock, firmware.motor()),
    );
    assert_eq!(shared.imu_to_main.version(), first_version);
    assert_eq!(shared.imu_to_main.try_read(), Some(first));
    assert_eq!(shared.recorder_queue.len(), 1);
}

#[test]
fn stale_pre_reset_imu_telemetry_does_not_overwrite_zeroed_balance_current() {
    use crate::package::RideData;

    let mut state = FloatOutBoyPackageState::new(RideData::default());
    let initial = state.main_to_imu_control();
    assert_eq!(initial.events.balance_reset_epoch, 0);

    // Simulate a reset epoch bump (like engage / startup->ready).
    state.refresh_idle_epoch(SystemInstant::from_ticks(10));
    let mut frame = ImuToMainTelemetry {
        balance_current: MotorCurrent::new(Current::from_amps(12.5)),
        applied_balance_reset_epoch: 0,
        last_sample_ticks: SystemInstant::from_ticks(5),
        ..ImuToMainTelemetry::default()
    };
    state.ingest_imu_telemetry(&frame);
    assert_f32_eq!(
        state
            .all_data_payloads()
            .balance_current()
            .current()
            .as_amps(),
        12.5
    );

    let firmware = FirmwareTest::new();
    firmware.set_imu_ready(true);
    state.refresh_runtime_state(
        firmware.telemetry(),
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
    let new_epoch = state.main_to_imu_control().events.balance_reset_epoch;
    assert_eq!(new_epoch, 1);

    // A stale IMU telemetry snapshot from epoch 0 must NOT restore 12.5 A.
    frame.applied_balance_reset_epoch = 0;
    state.ingest_imu_telemetry(&frame);
    assert_f32_eq!(
        state
            .all_data_payloads()
            .balance_current()
            .current()
            .as_amps(),
        0.0
    );

    // Once IMU publishes with the new epoch, its current is accepted again.
    frame.applied_balance_reset_epoch = new_epoch;
    frame.balance_current = MotorCurrent::new(Current::from_amps(2.5));
    state.ingest_imu_telemetry(&frame);
    assert_f32_eq!(
        state
            .all_data_payloads()
            .balance_current()
            .current()
            .as_amps(),
        2.5
    );
}

#[test]
fn inactive_ready_move_resets_integral_and_brakes_instead_of_driving() {
    let firmware = FirmwareTest::new();
    let mut imu = ImuCore::new();
    let state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    imu.apply_control(&state.main_to_imu_control());
    imu.move_integral = MotorTorque::from_newton_meters(1.0);
    imu.run_control_sample_cached(
        pitch_rate_imu_sample(),
        Angle::ZERO,
        Angle::ZERO,
        firmware.motor(),
        SystemInstant::from_ticks(0),
    );
    assert_eq!(imu.move_integral, MotorTorque::ZERO);
    assert_eq!(firmware.current_command_count(), 0);
    assert_eq!(
        firmware.duty_command_count() + firmware.brake_current_command_count(),
        1
    );
}

#[test]
fn published_at_tick_zero_is_distinct_from_the_initial_frame() {
    let firmware = FirmwareTest::new();
    let (lock, mut tx) = Seqlock::<ImuToMainTelemetry, super::ImuToMainTag>::new_unwritten();
    let mut scratch = core::mem::MaybeUninit::uninit();
    assert_eq!(lock.read_into_uninit_checked(&mut scratch), Ok(None));

    let frame = ImuCore::new().run_control_sample_cached(
        pitch_rate_imu_sample(),
        Angle::ZERO,
        Angle::ZERO,
        firmware.motor(),
        SystemInstant::from_ticks(0),
    );
    lock.write_ref(&mut tx, &frame);
    assert_eq!(
        lock.read_into_uninit_checked(&mut scratch)
            .unwrap()
            .copied(),
        Some(frame)
    );
}
