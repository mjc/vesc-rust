use super::super::state::FloatOutBoyPackageState;
use super::main_inputs::drain_main_inputs;
use super::main_worker::execute_pending_persistence;
use crate::beeper::FloatOutBoyBeeperAlert;
use crate::package::test_support::{
    FloatOutBoyFirmwareTestExt, FloatOutBoyPackageTestExt, balance_filter_with_pitch, board,
    default_float_out_boy_config_bytes, sample_all_data_payloads_with_ride_state, strip_of,
};
use crate::package::{FloatOutBoyShared, state::MainWorkerSeed};
use crate::protocol::{
    FloatOutBoyBeepReason, FloatOutBoyFootpadState, FloatOutBoyMode, FloatOutBoyRideState,
    FloatOutBoyRunState, FloatOutBoySetpointAdjustment, FloatOutBoyStopCondition,
};
use core::time::Duration;
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::*;

pub(in crate::package) fn drain_main_inputs_only_for_test(
    shared: &FloatOutBoyShared,
    seed: &mut MainWorkerSeed,
    io: &FirmwareEffects,
    now: SystemInstant,
) {
    let should_terminate = io.firmware().threads().should_terminate();
    let _ = shared.main_state.with_mut(&mut seed.main_state, |state| {
        let _ = drain_main_inputs(
            shared,
            &mut seed.tx.rx,
            &mut seed.test_tune_order,
            state,
            io,
            now,
            should_terminate,
        );
        let _ = execute_pending_persistence(state, io, now, should_terminate);
    });
}

pub(in crate::package) fn flush_main_inputs_for_test(
    shared: &FloatOutBoyShared,
    seed: &mut MainWorkerSeed,
    io: &FirmwareEffects,
    now: SystemInstant,
) {
    let should_terminate = io.firmware().threads().should_terminate();
    let _ = shared.main_state.with_mut(&mut seed.main_state, |state| {
        let _ = drain_main_inputs(
            shared,
            &mut seed.tx.rx,
            &mut seed.test_tune_order,
            state,
            io,
            now,
            should_terminate,
        );
        let _ = execute_pending_persistence(state, io, now, should_terminate);
        shared.publish_initial(state, &mut seed.tx);
        shared.publish_main_to_aux(state, &mut seed.tx.tx);
    });
}

#[test]
fn float_out_boy_runtime_threads_reserve_their_measured_rust_working_areas() {
    let main = ThreadWorkingAreaSize::new_const(super::MAIN_WORKER_WORKING_AREA_BYTES);
    let aux = ThreadWorkingAreaSize::new_const(super::AUX_WORKER_WORKING_AREA_BYTES);
    assert_eq!(main.usable_stack_bytes(), 2_400);
    assert_eq!(aux.usable_stack_bytes(), 1_632);
}

#[test]
fn main_worker_follows_input_changes_without_reusing_the_last_sample() {
    use crate::config::FloatOutBoyConfigImage;
    let firmware = FirmwareTest::new();
    firmware.set_remote_input(
        JoystickY::new(SignedRatio::from_ratio_const(1.0)),
        VescSeconds::ZERO,
    );
    firmware.set_ppm_input(
        PpmInput::new(SignedRatio::from_ratio_const(-1.0)),
        VescSeconds::ZERO,
    );
    let package = firmware
        .start_package::<crate::FloatOutBoyPackage>()
        .unwrap();
    let mut worker = package.worker::<super::FloatOutBoyMainWorker>().unwrap();
    for (source, expected) in [(1, 1.0), (0, 0.0), (2, -1.0), (0, 0.0)] {
        let mut config = FloatOutBoyConfigImage::defaults();
        let mut editor = config.editor();
        assert!(editor.set(
            FloatOutBoyConfigImage::INPUT_TILT_REMOTE_TYPE_FIELD,
            WireByte::new(source)
        ));
        assert!(editor.set(FloatOutBoyConfigImage::INPUT_TILT_INVERT_FIELD, false));
        package.with_state_mut(|state| state.replace_serialized_config_for_test(&config));
        firmware.advance_us(2_000);
        assert!(worker.step().is_some());
        let input = package.with_state(FloatOutBoyPackageState::remote_input_for_test);
        assert_f32_eq!(input.as_ratio(), expected);
    }
}

#[test]
fn main_thread_state_tick_does_not_expire_an_imu_sample_committed_during_sampling() {
    let firmware = FirmwareTest::new();
    firmware.set_imu_ready(true);
    let sampled_at = SystemInstant::from_ticks(1_000);
    firmware.set_clock_ticks(sampled_at.as_ticks());
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    state.set_balance_filter_for_test(balance_filter_with_pitch(Angle::ZERO));
    state.imu_timeout.init(sampled_at);

    let committed_at = SystemInstant::from_ticks(1_001);
    firmware.set_clock_ticks(committed_at.as_ticks());
    state.imu_timeout.init(committed_at);

    let telemetry_snapshot = crate::package::state::snapshot_motor_runtime(firmware.telemetry());
    super::main_worker::prepare_main_thread_state_tick(
        &mut state,
        *firmware.firmware(),
        None,
        &crate::package::state::MainSample {
            telemetry: telemetry_snapshot,
            footpads: (
                AdcVoltage::new(Voltage::ZERO),
                AdcVoltage::new(Voltage::ZERO),
            ),
            elapsed: VescSeconds::from_seconds(0.002),
        },
    );

    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Running
    );
    assert_eq!(
        state.all_data_payloads().ride_state().stop_condition(),
        FloatOutBoyStopCondition::None
    );
}

#[test]
fn pending_config_is_only_applied_once_before_publication() {
    let state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    let (shared, _, _, tokens) = FloatOutBoyShared::from_state_with_perms_for_test(state);
    let mut seed = tokens.main_seed;
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[4..6].copy_from_slice(&0x0123_u16.to_be_bytes());
    let first = shared.pending_config.stage_for_test(&bytes);
    shared
        .main_state
        .with_mut(&mut seed.main_state, |state| {
            let now = SystemInstant::default();
            super::main_inputs::drain_pending_config_mailbox(&shared, state, now);
            assert_eq!(state.pending_config_ack, Some(first));
            assert_eq!(&state.serialized_config()[4..6], &bytes[4..6]);

            // An edit made before publication must survive another drain of the same sequence.
            state.replace_serialized_config_for_test(
                &crate::config::FloatOutBoyConfigImage::defaults(),
            );
            let edited = state.serialized_config();
            assert_ne!(&edited[4..6], &bytes[4..6]);
            super::main_inputs::drain_pending_config_mailbox(&shared, state, now);
            assert_eq!(state.serialized_config(), edited);

            let next = shared.pending_config.stage_for_test(&bytes);
            super::main_inputs::drain_pending_config_mailbox(&shared, state, now);
            assert_eq!(state.pending_config_ack, Some(next));
            assert_eq!(&state.serialized_config()[4..6], &bytes[4..6]);
        })
        .unwrap();
}

#[test]
fn main_thread_tick_queues_and_flushes_eligible_deferred_config() {
    use crate::config::{FloatOutBoyConfigImage, FloatOutBoyStartupConfig};

    let firmware = FirmwareTest::new();
    let started = SystemInstant::from_ticks(0);
    let eligible_at = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ + SYSTEM_TICK_RATE_HZ / 10 + 1);
    firmware.set_clock_ticks(eligible_at.as_ticks());
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    let mut config = FloatOutBoyConfigImage::defaults();
    assert!(config.editor().set(
        FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(7.0)
    ));
    state.commit_custom_config(
        &crate::config::FloatOutBoyConfig::from_image(&config),
        started,
    );
    assert!(!state.park_persistence_for_test(started));

    let telemetry = crate::package::state::snapshot_motor_runtime(firmware.telemetry());
    let _ = super::main_worker::prepare_main_thread_state_tick(
        &mut state,
        *firmware.firmware(),
        None,
        &crate::package::state::MainSample {
            telemetry,
            footpads: (
                AdcVoltage::new(Voltage::ZERO),
                AdcVoltage::new(Voltage::ZERO),
            ),
            elapsed: VescSeconds::ZERO,
        },
    );

    let snapshot = state
        .take_ready_config_persistence(eligible_at)
        .expect("eligible deferred config should be ready after the delay");
    assert_eq!(snapshot, config);
    assert!(state.take_ready_config_persistence(eligible_at).is_none());

    let mut edited_after_take = config;
    assert!(edited_after_take.editor().set(
        FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(8.0)
    ));
    state.commit_custom_config(
        &crate::config::FloatOutBoyConfig::from_image(&edited_after_take),
        eligible_at,
    );
    state.finish_parked_config_persistence(true, eligible_at);
    let Some(latest) = state.take_ready_config_persistence(eligible_at) else {
        panic!("a newer config edit must stay pending after the earlier snapshot finishes");
    };
    assert_eq!(latest, edited_after_take);
    state.finish_parked_config_persistence(true, eligible_at);
}

#[test]
fn float_out_boy_main_thread_tick_refreshes_runtime_state_and_sleeps_like_float_out_boy_loop() {
    let fw = FirmwareTest::new().with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1234.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(5.5)),
        TotalMotorCurrent::new(Current::from_amps(12.25)),
        InputCurrent::new(Current::from_amps(6.5)),
        DutyCycle::new(SignedRatio::from_ratio_const(0.375)),
    );
    fw.set_imu_ready(true);
    fw.set_imu_attitude(
        Angle::from_radians(0.9),
        Angle::from_radians(14.0),
        Angle::ZERO,
    );
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut worker = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    assert_eq!(worker.initial_sleep(), Duration::from_millis(2));
    fw.advance_us(2_000);
    assert_eq!(worker.step(), Some(Duration::from_millis(2)));
    pkg.with_state(|state| {
        let payloads = state.all_data_payloads();
        assert_eq!(
            payloads.ride_state().run_state(),
            FloatOutBoyRunState::Ready
        );
        assert_eq!(
            payloads.electrical_speed(),
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1234.0))
        );
        assert!((payloads.roll().as_radians() - 0.9).abs() < 1.0e-6);
        assert!((payloads.pitch().as_radians() - 14.0).abs() < 1.0e-5);
    });
}
#[test]
fn float_out_boy_main_thread_tick_applies_motor_control_like_float_out_boy_loop() {
    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_analog_voltages(2.5, 0.0);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut worker = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    fw.advance_us(2_000);
    assert_eq!(worker.step(), Some(Duration::from_millis(2)));
    assert!(
        pkg.dispatch_imu_read(crate::package::test_support::stationary_imu_sample(
            Angle::ZERO
        ))
    );
    assert_eq!(fw.current_command_count(), 0);
    pkg.with_state(|state| {
        assert_eq!(
            state.all_data_payloads().footpad().state(),
            FloatOutBoyFootpadState::Left
        );
    });
}
#[test]
fn float_out_boy_main_thread_tick_drives_duty_haptic_through_typed_motor_audio() {
    let fw = FirmwareTest::new().with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1200.0)),
        VehicleSpeed::new(Speed::ZERO),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::from_ratio_const(0.81)),
    );
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    )
    .with_ride_state(FloatOutBoyRideState::new(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::PushbackDuty,
        FloatOutBoyStopCondition::None,
    ));
    let mut worker = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    pkg.with_state_mut(|state| *state = FloatOutBoyPackageState::new(payloads));
    fw.advance_us(2_000);
    assert!(worker.step().is_some());
    assert_eq!(fw.foc_tone_command_count(), 1);
    assert_f32_eq!(fw.commanded_foc_tone_frequency().as_hertz(), 495.0);
}
#[test]
fn prepare_main_thread_state_tick_defers_foc_audio_until_after_lock_phase() {
    let firmware = FirmwareTest::new().with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1200.0)),
        VehicleSpeed::new(Speed::ZERO),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::from_ratio_const(0.81)),
    );
    firmware.set_imu_ready(true);
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    )
    .with_ride_state(FloatOutBoyRideState::new(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::PushbackDuty,
        FloatOutBoyStopCondition::None,
    ));
    let mut state = FloatOutBoyPackageState::new(payloads);
    state.motor_config =
        crate::package::state::snapshot_motor_config(firmware.telemetry(), firmware.settings());
    let telemetry_snapshot = crate::package::state::snapshot_motor_runtime(firmware.telemetry());

    let (_alert, command, _) = super::main_worker::prepare_main_thread_state_tick(
        &mut state,
        *firmware.firmware(),
        None,
        &crate::package::state::MainSample {
            telemetry: telemetry_snapshot,
            footpads: (
                AdcVoltage::new(Voltage::from_volts(2.5)),
                AdcVoltage::new(Voltage::from_volts(2.5)),
            ),
            elapsed: VescSeconds::from_seconds(0.002),
        },
    );

    assert_eq!(firmware.foc_tone_command_count(), 0);
    let Some(command) = command else {
        panic!("expected deferred haptic audio command");
    };
    command.apply(firmware.audio());
    assert_eq!(firmware.foc_tone_command_count(), 1);
    assert_f32_eq!(firmware.commanded_foc_tone_frequency().as_hertz(), 495.0);
}

#[test]
fn prepare_main_thread_state_tick_reads_locked_imu_roll_after_prelock_sampling() {
    let firmware = FirmwareTest::new();
    firmware.set_imu_ready(true);
    firmware.set_imu_attitude(Angle::ZERO, Angle::ZERO, Angle::ZERO);
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    state.set_balance_filter_for_test(balance_filter_with_pitch(Angle::ZERO));
    state.motor_config =
        crate::package::state::snapshot_motor_config(firmware.telemetry(), firmware.settings());
    let telemetry_snapshot = crate::package::state::snapshot_motor_runtime(firmware.telemetry());

    // Simulate an intervening roll beyond startup tolerance before the tick enters the lock.
    firmware.set_imu_attitude(Angle::from_degrees(80.0), Angle::ZERO, Angle::ZERO);

    super::main_worker::prepare_main_thread_state_tick(
        &mut state,
        *firmware.firmware(),
        None,
        &crate::package::state::MainSample {
            telemetry: telemetry_snapshot,
            footpads: (
                AdcVoltage::new(Voltage::from_volts(2.5)),
                AdcVoltage::new(Voltage::from_volts(2.5)),
            ),
            elapsed: VescSeconds::from_seconds(0.002),
        },
    );

    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Ready
    );
}

#[test]
fn float_out_boy_main_thread_drives_typed_ppm_beeper_levels_like_float_out_boy_loop() {
    let fw = FirmwareTest::new()
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(48.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s battery"));
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut worker = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    let mut config = default_float_out_boy_config_bytes();
    config[248] = 1;
    assert!(pkg.with_state_mut(|state| state.store_serialized_config(&config)));
    // Consume the configure beep queued by the config update before testing
    // the explicitly requested three short beeps.
    for _ in 0..64 {
        pkg.with_state_mut(|state| {
            let _ = state.tick_beeper();
        });
    }
    pkg.with_state_mut(|state| state.alert_beeper(FloatOutBoyBeeperAlert::Short(3)));
    let mut changes = std::vec::Vec::new();
    for tick in 1..=182 {
        fw.clear_digital_writes();
        fw.advance_us(2_000);
        assert!(worker.step().is_some());
        if let Some((DigitalPin::PPM, level)) = fw.last_digital_write()
            && changes
                .last()
                .is_none_or(|(_, previous)| *previous != level)
        {
            changes.push((tick, level));
        }
    }
    assert_eq!(
        changes,
        [
            (1, DigitalOutputLevel::Low),
            (27, DigitalOutputLevel::High),
            (53, DigitalOutputLevel::Low),
            (79, DigitalOutputLevel::High),
            (105, DigitalOutputLevel::Low),
            (131, DigitalOutputLevel::High),
            (157, DigitalOutputLevel::Low),
        ]
    );
    assert!(pkg.with_state(FloatOutBoyPackageState::startup_configured));
}

fn assert_beeper_acquires_ppm(expected: DigitalOutputLevel) {
    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut config = default_float_out_boy_config_bytes();
    config[99] = 2;
    config[248] = 0;
    assert!(pkg.with_state_mut(|state| state.store_serialized_config(&config)));
    let mut worker = pkg.worker::<super::FloatOutBoyMainWorker>().unwrap();
    assert!(worker.inner().beeper_pin.is_none());
    config[248] = 1;
    pkg.with_state_mut(|state| {
        assert!(state.store_serialized_config(&config));
        if expected == DigitalOutputLevel::High {
            // An active alert suppresses the ordinary low edge on this tick.
            state.beeper.alert(FloatOutBoyBeeperAlert::Short(1));
            state.beeper.on(true);
        }
    });
    fw.clear_digital_writes();
    fw.advance_us(2_000);
    assert!(worker.step().is_some());
    assert!(worker.inner().beeper_pin.is_some());
    assert_eq!(fw.last_digital_write(), Some((DigitalPin::PPM, expected)));
    fw.advance_us(2_000);
    assert!(worker.step().is_some());
    assert!(worker.inner().beeper_pin.is_some());
}

#[test]
fn main_thread_consumes_beeper_pin_setup_when_a_level_wins_the_same_tick() {
    assert_beeper_acquires_ppm(DigitalOutputLevel::High);
}

#[test]
fn beeper_pin_setup_preserves_disabled_ppm_input_like_refloat_startup() {
    for (remote_type, expected) in [(0, true), (1, true), (2, false)] {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut config = default_float_out_boy_config_bytes();
        config[99] = remote_type;
        config[248] = 0;
        assert!(pkg.with_state_mut(|state| state.store_serialized_config(&config)));
        let worker = pkg.worker::<super::FloatOutBoyMainWorker>().unwrap();
        assert_eq!(
            worker.inner().beeper_pin.is_some(),
            expected,
            "remote_type={remote_type}"
        );
    }
}

#[test]
fn enabling_the_beeper_after_startup_acquires_ppm_instead_of_reproducing_refloats_bug() {
    assert_beeper_acquires_ppm(DigitalOutputLevel::Low);
}

#[test]
fn float_out_boy_main_thread_forces_footpad_warning_on_and_off_like_float_out_boy() {
    let fw = FirmwareTest::new()
        .with_motor_erpm(3_000.0)
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(48.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s battery"));
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut worker = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    pkg.with_state_mut(|state| {
        *state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
        let mut config = default_float_out_boy_config_bytes();
        config[248] = 1;
        let _ = state.store_serialized_config(&config);
        for _ in 0..=240 {
            let _ = state.tick_beeper();
        }
    });
    fw.set_analog_voltages(0.0, 0.0);
    let high_written = (0..8).any(|_| {
        fw.clear_digital_writes();
        fw.advance_us(2_000);
        assert!(worker.step().is_some());
        let _ = pkg.dispatch_imu_read(crate::package::test_support::stationary_imu_sample(
            Angle::ZERO,
        ));
        fw.last_digital_write() == Some((DigitalPin::PPM, DigitalOutputLevel::High))
    });
    assert!(high_written);
    fw.set_analog_voltages(3.0, 3.0);
    let low_written = (0..600).any(|_| {
        fw.clear_digital_writes();
        fw.advance_us(2_000);
        assert!(worker.step().is_some());
        let _ = pkg.dispatch_imu_read(crate::package::test_support::stationary_imu_sample(
            Angle::ZERO,
        ));
        fw.last_digital_write() == Some((DigitalPin::PPM, DigitalOutputLevel::Low))
    });
    assert!(low_written);
}
#[test]
fn float_out_boy_main_thread_holds_duty_warning_for_duty_pushback_like_float_out_boy() {
    let mut fw = FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_200.0)),
            VehicleSpeed::new(Speed::ZERO),
            TotalMotorCurrent::new(Current::ZERO),
            InputCurrent::new(Current::ZERO),
            DutyCycle::new(SignedRatio::from_ratio_const(0.9)),
        )
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s battery"));
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut worker = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    pkg.with_state_mut(|state| {
        *state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
        let mut config = default_float_out_boy_config_bytes();
        config[70] = 1;
        config[248] = 1;
        assert!(state.store_serialized_config(&config));
        for _ in 0..=240 {
            let _ = state.tick_beeper();
        }
    });
    fw.set_analog_voltages(3.0, 3.0);
    let warning_tick = (0..400).find(|_| {
        fw.clear_digital_writes();
        fw.advance_us(2_000);
        assert!(worker.step().is_some());
        let _ = pkg.dispatch_imu_read(crate::package::test_support::stationary_imu_sample(
            Angle::ZERO,
        ));
        fw.last_digital_write() == Some((DigitalPin::PPM, DigitalOutputLevel::High))
    });
    assert!(warning_tick.is_some());
    pkg.with_state(|state| {
        let ride_state = state.all_data_payloads().ride_state();
        assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Running);
        assert!(state.all_data_payloads().duty_cycle().ratio().as_ratio() > 0.8);
        assert_eq!(
            ride_state.setpoint_adjustment(),
            FloatOutBoySetpointAdjustment::PushbackDuty
        );
        assert_eq!(
            state.all_data_payloads().beep_reason(),
            FloatOutBoyBeepReason::Duty
        );
    });

    fw = fw.with_motor_erpm(1_200.0);
    let release_tick = (0..400).find(|_| {
        fw.clear_digital_writes();
        fw.advance_us(2_000);
        assert!(worker.step().is_some());
        let _ = pkg.dispatch_imu_read(crate::package::test_support::stationary_imu_sample(
            Angle::ZERO,
        ));
        fw.last_digital_write() == Some((DigitalPin::PPM, DigitalOutputLevel::Low))
    });
    assert!(release_tick.is_some());
}
#[test]
fn float_out_boy_main_thread_sleeps_with_fixed_loop_time_like_refloat() {
    let fw = FirmwareTest::new();
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut worker = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    assert_eq!(worker.initial_sleep(), Duration::from_millis(2));
    fw.advance_us(2_000);
    assert_eq!(worker.step(), Some(Duration::from_millis(2)));
}
#[test]
fn refloat_main_loop_timing_uses_system_ticks_and_compensates_work() {
    let timing = vescpkg_rs::FixedRateLoopTiming::from_sample_rate(SampleRate::from_hertz(832.0));

    assert_eq!(timing.nominal_sleep(), Duration::from_micros(1_200));
    assert_eq!(
        timing.sleep_after_work(VescSeconds::from_seconds(0.000_31)),
        Duration::from_micros(900),
    );
    // Refloat rounds 2.5 ticks of work up to 3, even when the lower tick is even.
    assert_eq!(
        timing.sleep_after_work(VescSeconds::from_seconds(0.000_25)),
        Duration::from_micros(900),
    );
}

#[test]
fn refloat_main_loop_timing_keeps_one_tick_after_a_delayed_iteration() {
    let timing = vescpkg_rs::FixedRateLoopTiming::from_sample_rate(SampleRate::from_hertz(500.0));

    assert_eq!(
        timing.sleep_after_work(VescSeconds::from_seconds(0.025)),
        Duration::from_micros(100),
    );
    assert_eq!(
        timing.sleep_after_work(VescSeconds::from_seconds(f32::NAN)),
        timing.nominal_sleep(),
    );
}

#[test]
fn float_out_boy_aux_thread_lowers_priority_and_sleeps_like_float_out_boy_aux_loop() {
    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut main = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    let mut aux = pkg
        .worker::<super::FloatOutBoyAuxWorker>()
        .expect("aux worker");
    fw.advance_us(2_000);
    assert!(main.step().is_some());
    assert_eq!(aux.initial_sleep(), Duration::ZERO);
    assert_eq!(aux.step(), Some(Duration::from_micros(33_333)));
    assert_eq!(fw.thread_priority_change_count(), 1);
    assert_eq!(fw.thread_priorities()[0], ThreadPriority::try_new(-1).ok());
}
#[test]
fn main_worker_seeds_backup_odometer_from_firmware_odometer() {
    let fw = FirmwareTest::new().with_ride_totals(
        OdometerMeters::from_meters(42_000),
        AmpHoursDischarged::ZERO,
        AmpHoursCharged::ZERO,
        WattHoursDischarged::ZERO,
        WattHoursCharged::ZERO,
        BatteryLevel::from_fraction(0.0),
    );
    let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
    let main = pkg.worker::<super::FloatOutBoyMainWorker>().unwrap();

    assert_eq!(
        main.inner().backup_odometer,
        OdometerMeters::from_meters(42_000)
    );
    assert_eq!(main.inner().backup_failed_at, None);
}

#[test]
fn main_backs_up_only_when_parked_and_after_200_meters() {
    let fw = FirmwareTest::new().with_ride_totals(
        OdometerMeters::from_meters(1_201),
        AmpHoursDischarged::ZERO,
        AmpHoursCharged::ZERO,
        WattHoursDischarged::ZERO,
        WattHoursCharged::ZERO,
        BatteryLevel::from_fraction(0.0),
    );
    fw.set_imu_ready(true);
    fw.set_backup_available(true);
    fw.set_analog_voltages(0.0, 0.0);
    let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
    let mut main = pkg.worker::<super::FloatOutBoyMainWorker>().unwrap();
    let set_parked_ready = |now: SystemInstant| {
        pkg.with_state_mut(|state| {
            *state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
                FloatOutBoyRunState::Ready,
                FloatOutBoyMode::Normal,
            ));
            state.make_parked_for_test(now);
        });
    };

    // Exactly 200 m delta does not trigger backup.
    let parked_now = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 2);
    fw.set_clock_ticks(parked_now.as_ticks());
    set_parked_ready(parked_now);
    main.inner_mut().backup_odometer = OdometerMeters::from_meters(1_001);
    main.step().unwrap();
    assert_eq!(
        main.inner().backup_odometer,
        OdometerMeters::from_meters(1_001)
    );

    // Running blocks backup even above 200 m.
    main.inner_mut().backup_odometer = OdometerMeters::from_meters(1_000);
    pkg.with_state_mut(|state| {
        *state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    });
    main.step().unwrap();
    assert_eq!(
        main.inner().backup_odometer,
        OdometerMeters::from_meters(1_000)
    );

    // Post-disengage (1.0 s) and brake cooldown (1.1 s) block backup in Ready.
    let started = SystemInstant::from_ticks(0);
    for blocked_ticks in [
        SYSTEM_TICK_RATE_HZ,
        SYSTEM_TICK_RATE_HZ + SYSTEM_TICK_RATE_HZ / 10,
    ] {
        fw.set_clock_ticks(blocked_ticks);
        set_parked_ready(SystemInstant::from_ticks(blocked_ticks));
        pkg.with_state_mut(|state| state.set_disengage_and_brake_ticks_for_test(started, started));
        main.step().unwrap();
        assert_eq!(
            main.inner().backup_odometer,
            OdometerMeters::from_meters(1_000)
        );
    }

    // Spinning motor (> 100 ERPM) blocks backup.
    let eligible_ticks = SYSTEM_TICK_RATE_HZ + SYSTEM_TICK_RATE_HZ / 10 + 1;
    fw.set_clock_ticks(eligible_ticks);
    set_parked_ready(SystemInstant::from_ticks(eligible_ticks));
    fw.set_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(150.0)),
        VehicleSpeed::new(Speed::ZERO),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::from_ratio_const(0.0)),
    );
    main.step().unwrap();
    assert_eq!(
        main.inner().backup_odometer,
        OdometerMeters::from_meters(1_000)
    );

    // Active footpad sensor blocks backup when configured.
    fw.set_runtime_motor(
        ElectricalSpeed::new(Rpm::ZERO),
        VehicleSpeed::new(Speed::ZERO),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::from_ratio_const(0.0)),
    );
    fw.set_analog_voltages(3.0, 3.0);
    set_parked_ready(SystemInstant::from_ticks(eligible_ticks));
    main.step().unwrap();
    assert_eq!(
        main.inner().backup_odometer,
        OdometerMeters::from_meters(1_000)
    );

    // Fully parked Ready stores backup and advances backup_odometer.
    fw.set_analog_voltages(0.0, 0.0);
    set_parked_ready(SystemInstant::from_ticks(eligible_ticks));
    main.step().unwrap();
    assert_eq!(
        main.inner().backup_odometer,
        OdometerMeters::from_meters(1_201)
    );
    assert_eq!(main.inner().backup_failed_at, None);
}

#[test]
fn main_backup_helper_blocks_unparked_states_and_resyncs_odometer_reset() {
    let fw = FirmwareTest::new().with_ride_totals(
        OdometerMeters::from_meters(1_201),
        AmpHoursDischarged::ZERO,
        AmpHoursCharged::ZERO,
        WattHoursDischarged::ZERO,
        WattHoursCharged::ZERO,
        BatteryLevel::from_fraction(0.0),
    );
    let mut io = FirmwareEffects::new_for_test();
    let now = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 2);

    // Odometer reset resyncs backup_odometer without calling store_backup.
    fw.set_backup_available(false);
    let mut parked = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    parked.make_parked_for_test(now);
    let mut backup_odometer = OdometerMeters::from_meters(5_000);
    let mut backup_failed_at = None;
    super::main_worker::maybe_store_odometer_backup(
        &parked,
        &mut io,
        *fw.firmware(),
        now,
        false,
        &mut backup_odometer,
        &mut backup_failed_at,
    );
    assert_eq!(backup_odometer, OdometerMeters::from_meters(1_201));
    assert_eq!(backup_failed_at, None);

    // Startup, Handtest, Flywheel, darkride, remote move, and should_terminate all block backup.
    fw.set_backup_available(true);
    let darkride_ride = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    )
    .ride_state()
    .with_darkride(crate::protocol::FloatOutBoyDarkRideState::Active);
    let mut darkride = FloatOutBoyPackageState::new(
        sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Normal,
        )
        .with_ride_state(darkride_ride),
    );
    darkride.make_parked_for_test(now);

    let mut remote_move = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    remote_move.make_parked_for_test(now);
    remote_move.handle_remote_command(now, 64);

    let mut startup = board(FloatOutBoyRunState::Startup, FloatOutBoyMode::Normal);
    startup.make_parked_for_test(now);
    let mut handtest = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Handtest);
    handtest.make_parked_for_test(now);
    let mut flywheel = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Flywheel);
    flywheel.make_parked_for_test(now);

    for (state, should_terminate) in [
        (&startup, false),
        (&handtest, false),
        (&flywheel, false),
        (&darkride, false),
        (&remote_move, false),
        (&parked, true),
    ] {
        let mut odo = OdometerMeters::from_meters(1_000);
        let mut failed_at = None;
        super::main_worker::maybe_store_odometer_backup(
            state,
            &mut io,
            *fw.firmware(),
            now,
            should_terminate,
            &mut odo,
            &mut failed_at,
        );
        assert_eq!(odo, OdometerMeters::from_meters(1_000));
        assert_eq!(failed_at, None);
    }

    // Parked Ready with should_terminate == false succeeds.
    let mut odo = OdometerMeters::from_meters(1_000);
    let mut failed_at = None;
    super::main_worker::maybe_store_odometer_backup(
        &parked,
        &mut io,
        *fw.firmware(),
        now,
        false,
        &mut odo,
        &mut failed_at,
    );
    assert_eq!(odo, OdometerMeters::from_meters(1_201));
    assert_eq!(failed_at, None);
}

#[test]
fn main_backup_does_not_run_in_same_tick_as_config_save() {
    let fw = FirmwareTest::new().with_ride_totals(
        OdometerMeters::from_meters(1_201),
        AmpHoursDischarged::ZERO,
        AmpHoursCharged::ZERO,
        WattHoursDischarged::ZERO,
        WattHoursCharged::ZERO,
        BatteryLevel::from_fraction(0.0),
    );
    fw.set_imu_ready(true);
    fw.set_backup_available(true);
    fw.set_analog_voltages(0.0, 0.0);
    let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
    let mut main = pkg.worker::<super::FloatOutBoyMainWorker>().unwrap();
    let now = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 2);
    fw.set_clock_ticks(now.as_ticks());
    main.inner_mut().backup_odometer = OdometerMeters::from_meters(1_000);
    let writes_before = fw.eeprom_write_count();
    pkg.with_state_mut(|state| {
        *state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Normal,
        ));
        state.make_parked_for_test(now);
        state.request_active_config_persistence();
    });

    main.step().unwrap();
    assert!(fw.eeprom_write_count() > writes_before);
    assert_eq!(
        main.inner().backup_odometer,
        OdometerMeters::from_meters(1_000)
    );

    fw.advance_us(2_000);
    main.step().unwrap();
    assert_eq!(
        main.inner().backup_odometer,
        OdometerMeters::from_meters(1_201)
    );
}

#[test]
fn aux_motor_config_refresh_uses_strict_half_second_interval() {
    let last_refresh = SystemInstant::from_ticks(5_000);

    assert!(!super::aux_worker::aux_motor_config_refresh_due(
        last_refresh,
        SystemInstant::from_ticks(10_000),
    ));
    assert!(super::aux_worker::aux_motor_config_refresh_due(
        last_refresh,
        SystemInstant::from_ticks(10_001),
    ));
}

#[test]
fn aux_tick_renders_and_paints_one_internal_led_frame() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    let bar = crate::leds::FloatOutBoyLedBarConfig {
        primary_color: crate::leds::FloatOutBoyLedColor::Blue,
        ..Default::default()
    };
    let status = crate::leds::FloatOutBoyStatusBarConfig {
        brightness_headlights_off: crate::leds::FadeUnit::FULL,
        ..Default::default()
    };
    let config = crate::leds::FloatOutBoyLedsConfig {
        on: true,
        headlights: bar,
        taillights: bar,
        front: bar,
        rear: bar,
        status,
        status_idle: bar,
        ..Default::default()
    };
    let strip = strip_of(crate::leds::FloatOutBoyLedStripOrder::First, 1);
    let hardware = crate::leds::FloatOutBoyHardwareLedsConfig {
        mode: crate::leds::FloatOutBoyLedMode::Internal,
        front: strip,
        ..Default::default()
    };
    let mut owner = crate::package::state::FloatOutBoyInternalLedOwner::new();
    owner.configure(hardware, config);
    let mut paints = 0;
    let mut painted = [0; 4];

    let snapshot = state.take_internal_led_step(&owner, SystemInstant::from_ticks(0));
    let outcome = owner.run_step(&snapshot, firmware.telemetry(), 1.0 / 30.0);
    if owner.last_step_painted {
        paints += 1;
        let [w, r, g, b] = owner
            .renderer_for_test()
            .front
            .physical_pixel(0, false)
            .to_be_bytes();
        painted = [r, g, b, w];
    }
    state.finish_internal_led_step(outcome);
    assert_eq!(paints, 1);
    assert_eq!(painted, [0, 0, 0x1a, 0]);
}

#[test]
fn failed_main_backup_cools_down_and_retries_after_expiry() {
    let fw = FirmwareTest::new().with_ride_totals(
        OdometerMeters::from_meters(1_201),
        AmpHoursDischarged::ZERO,
        AmpHoursCharged::ZERO,
        WattHoursDischarged::ZERO,
        WattHoursCharged::ZERO,
        BatteryLevel::from_fraction(0.0),
    );
    fw.set_imu_ready(true);
    fw.set_backup_available(false);
    fw.set_analog_voltages(0.0, 0.0);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut main = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    main.inner_mut().backup_odometer = OdometerMeters::from_meters(1_000);

    let first_attempt = SystemInstant::from_ticks(100);
    pkg.with_state_mut(|state| {
        *state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Normal,
        ));
        state.make_parked_for_test(first_attempt);
    });
    fw.set_clock_ticks(100);
    main.step().unwrap();
    assert_eq!(
        main.inner().backup_failed_at,
        Some(SystemInstant::from_ticks(100))
    );
    assert_eq!(
        main.inner().backup_odometer,
        OdometerMeters::from_meters(1_000)
    );
    let mut log = [0; 32];
    let len = fw.copy_last_log(&mut log);
    assert_eq!(&log[..len], b"backup fail");

    fw.set_clock_ticks(50_100);
    main.step().unwrap();
    assert_eq!(
        main.inner().backup_failed_at,
        Some(SystemInstant::from_ticks(100))
    );

    fw.set_clock_ticks(50_101);
    main.step().unwrap();
    assert_eq!(
        main.inner().backup_failed_at,
        Some(SystemInstant::from_ticks(50_101))
    );

    fw.set_backup_available(true);
    fw.set_clock_ticks(100_102);
    main.step().unwrap();
    assert_eq!(main.inner().backup_failed_at, None);
    assert_eq!(
        main.inner().backup_odometer,
        OdometerMeters::from_meters(1_201)
    );
}

#[test]
fn store_persisted_config_uses_bulk_eeprom_and_falls_back_cleanly() {
    let firmware = FirmwareTest::new();
    let config = default_float_out_boy_config_bytes();
    let image = crate::config::FloatOutBoyConfigImage::from_serialized(&config).expect("valid cfg");
    let expected_bulk = if cfg!(feature = "provisional-bulk-eeprom") {
        3
    } else {
        0
    };

    assert!(
        firmware
            .with_effects(|effects| crate::package::state::store_persisted_config(effects, &image))
    );
    assert_eq!(firmware.eeprom_bulk_call_count(), expected_bulk);

    firmware.set_bulk_eeprom_available(false);
    let bulk_before = firmware.eeprom_bulk_call_count();
    assert!(
        firmware
            .with_effects(|effects| crate::package::state::store_persisted_config(effects, &image))
    );
    assert_eq!(firmware.eeprom_bulk_call_count(), bulk_before);
}

#[test]
fn b6_leds_keep_the_ppm_pin_across_beeps_and_runtime_beeper_toggles() {
    use crate::leds::{FloatOutBoyLedMode, FloatOutBoyLedPin};

    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
    let mut config = default_float_out_boy_config_bytes();
    config[232] = FloatOutBoyLedMode::Internal.id();
    config[233] = FloatOutBoyLedPin::B6.id();
    config[248] = 1;
    assert!(pkg.with_state_mut(|state| state.store_serialized_config(&config)));
    fw.clear_digital_writes();
    let mut worker = pkg.worker::<super::FloatOutBoyMainWorker>().unwrap();
    let mut aux = pkg.worker::<super::FloatOutBoyAuxWorker>().unwrap();
    assert!(aux.step().is_some());
    assert!(worker.step().is_some());
    assert!(pkg.with_state(FloatOutBoyPackageState::internal_leds_operational));
    assert!(worker.inner().beeper_pin.is_none());
    // The B6 WS2812 strip owns the PB6/PPM pad lease while active.
    assert!(matches!(
        fw.gpio().acquire_digital(DigitalPin::PPM),
        Err(GpioError::Busy)
    ));
    for enabled in [1, 0, 1] {
        config[248] = enabled;
        pkg.with_state_mut(|state| {
            assert!(state.store_serialized_config(&config));
            state.beeper.on(true);
        });
        fw.advance_us(2_000);
        assert!(worker.step().is_some());
        assert_eq!(fw.last_digital_write(), None);
        assert!(worker.inner().beeper_pin.is_none());
    }
    config[232] = FloatOutBoyLedMode::Off.id();
    assert!(pkg.with_state_mut(|state| state.store_serialized_config(&config)));
    fw.advance_us(2_000);
    assert!(worker.step().is_some());
    assert_eq!(fw.last_digital_write(), None);
    assert!(worker.inner().beeper_pin.is_none());
    assert!(aux.step().is_some());
    fw.advance_us(2_000);
    assert!(worker.step().is_some());
    assert!(fw.last_digital_write().is_some());
    assert!(worker.inner().beeper_pin.is_some());
    assert!(matches!(
        fw.gpio().acquire_digital(DigitalPin::PPM),
        Err(GpioError::Busy)
    ));
}

#[test]
fn led_frame_excludes_startup_but_preserves_disabled_pulses() {
    let fw = FirmwareTest::new();
    for state in [FloatOutBoyRunState::Startup, FloatOutBoyRunState::Disabled] {
        let shared = FloatOutBoyShared::from_state_for_test(board(state, FloatOutBoyMode::Normal));
        let mail = shared.main_to_aux.read().unwrap();
        let frame = super::aux_worker::read_led_frame(&shared, &mail, *fw.firmware());
        assert_eq!(frame.is_some(), state == FloatOutBoyRunState::Disabled);
    }
}

#[test]
fn led_mailbox_only_publishes_commands_and_changed_limits() {
    let fw = FirmwareTest::new();
    let mut state = board(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal);
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    assert!(state.store_serialized_config(&bytes));
    let (shared, _, _, tokens) = FloatOutBoyShared::from_state_with_perms_for_test(state);
    let mut seed = tokens.main_seed;
    let mut publisher = shared
        .main_state
        .with_mut(&mut seed.main_state, |state| {
            shared.publish_ready(state, seed.tx, SystemInstant::default())
        })
        .unwrap();
    let mut tick = |limits: Option<crate::package::state::MotorConfigSnapshot>| {
        shared
            .main_state
            .with_mut(&mut seed.main_state, |state| {
                if let Some(config) = limits {
                    state.ingest_motor_config(config);
                }
                publisher.publish_tick(&shared, state, SystemInstant::default());
            })
            .unwrap();
        shared.main_to_aux.version()
    };
    let initial = tick(None);
    for _ in 0..16 {
        assert_eq!(tick(None), initial);
    }

    let mut config = crate::package::state::MotorConfigSnapshot {
        motor_current_limits: DirectionalCurrentLimits::new(
            MotorCurrentLimit::new(Current::from_amps(10.0)),
            MotorCurrentLimit::new(Current::from_amps(-20.0)),
        ),
        ..Default::default()
    };
    let changed = tick(Some(config));
    assert_ne!(changed, initial);
    assert_eq!(tick(Some(config)), changed);
    config.battery_current_limits = DirectionalCurrentLimits::new(
        InputCurrent::new(Current::from_amps(40.0)),
        InputCurrent::new(Current::from_amps(-8.0)),
    );
    assert_ne!(tick(Some(config)), changed);
    let mail = shared.main_to_aux.read().unwrap();
    let frame = super::aux_worker::read_led_frame(&shared, &mail, *fw.firmware()).unwrap();
    // The ride fixture carries 5 A of filtered drive current and -2 A of regen.
    assert_f32_eq!(frame.motor_current_saturation, 0.5);
    assert_f32_eq!(frame.battery_current_saturation, 0.25);
}

#[test]
fn aux_worker_decodes_led_updates_in_place_and_retries_failed_teardown() {
    check_teardown_retry(false);
}

#[test]
fn aux_worker_retains_failed_teardown_when_event_queue_is_full() {
    check_teardown_retry(true);
}

#[test]
fn aux_worker_reopens_after_close_and_waits_for_initial_latch() {
    use crate::leds::{FloatOutBoyLedMode, FloatOutBoyLedPin};
    use vescpkg_rs::stm32::ws2812::reset_host_state;

    let fw = FirmwareTest::new();
    let _ws2812 = Ws2812Guard;
    reset_host_state();
    fw.set_imu_ready(true);
    let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
    let mut main = pkg.worker::<super::FloatOutBoyMainWorker>().unwrap();
    let mut aux = pkg.worker::<super::FloatOutBoyAuxWorker>().unwrap();
    let mut leds_perm = crate::package::test_support::dummy_start_tokens()
        .aux_seed
        .leds_perm;
    let mut config = default_float_out_boy_config_bytes();
    config[180] = 1;
    config[181] = 1;
    config[233] = FloatOutBoyLedPin::C9.id();

    for mode in [
        FloatOutBoyLedMode::Internal,
        FloatOutBoyLedMode::Off,
        FloatOutBoyLedMode::Internal,
    ] {
        config[232] = mode.id();
        assert!(pkg.with_state_mut(|state| state.store_serialized_config(&config)));
        fw.advance_us(2_000);
        assert!(main.step().is_some());
        assert!(aux.step().is_some());
        // Main consumes the auxiliary worker's hardware outcome on its next tick.
        fw.advance_us(2_000);
        assert!(main.step().is_some());
        assert_eq!(
            pkg.with_state(FloatOutBoyPackageState::internal_leds_operational),
            mode.uses_internal_leds()
        );
        if mode.uses_internal_leds() {
            pkg.shared()
                .aux_leds
                .with_mut(&mut leds_perm, |leds| assert!(!leds.last_step_painted))
                .unwrap();
            fw.advance_us(33_333);
            assert!(aux.step().is_some());
            pkg.shared()
                .aux_leds
                .with_mut(&mut leds_perm, |leds| assert!(leds.last_step_painted))
                .unwrap();
        }
    }
}

fn led_outcome(ticks: u32) -> super::InternalLedStepOutcome {
    super::InternalLedStepOutcome {
        confirmation: Some(SystemInstant::from_ticks(ticks)),
        retry_refresh: false,
        operational: false,
        driver_uses_b6: false,
    }
}

fn fill_aux_events(shared: &FloatOutBoyShared) {
    let mut tx = crate::package::test_support::dummy_start_tokens()
        .aux_seed
        .aux_event_tx;
    let queue = &shared.aux_events;
    while queue.len() < queue.capacity() {
        queue.push(&mut tx, led_outcome(100)).unwrap();
    }
}

struct Ws2812Guard;
impl Drop for Ws2812Guard {
    fn drop(&mut self) {
        vescpkg_rs::stm32::ws2812::reset_host_state();
    }
}

fn check_teardown_retry(full: bool) {
    use crate::leds::{FloatOutBoyLedMode, FloatOutBoyLedPin};
    use vescpkg_rs::stm32::ws2812::{reset_host_state, set_host_fail_teardown};

    let fw = FirmwareTest::new();
    let _ws2812 = Ws2812Guard;
    reset_host_state();
    fw.set_imu_ready(true);
    let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
    let mut main = pkg.worker::<super::FloatOutBoyMainWorker>().unwrap();
    let mut aux = pkg.worker::<super::FloatOutBoyAuxWorker>().unwrap();
    let mut leds_perm = crate::package::test_support::dummy_start_tokens()
        .aux_seed
        .leds_perm;

    let mut config = default_float_out_boy_config_bytes();
    config[180] = 1;
    config[181] = 1;
    config[232] = FloatOutBoyLedMode::Internal.id();
    config[233] = FloatOutBoyLedPin::C9.id();
    assert!(pkg.with_state_mut(|state| state.store_serialized_config(&config)));
    fw.advance_us(2_000);
    assert!(main.step().is_some());

    // First tick opens the driver without painting so the initial off frame latches.
    assert!(aux.step().is_some());
    pkg.shared()
        .aux_leds
        .with_mut(&mut leds_perm, |leds| {
            assert!(leds.has_runtime_for_test());
            assert!(leds.is_operational());
            assert!(!leds.last_step_painted);
            assert!(leds.config_for_test().unwrap().headlights_on);
        })
        .unwrap();
    fw.advance_us(2_000);
    assert!(main.step().is_some());
    assert!(pkg.with_state(FloatOutBoyPackageState::internal_leds_operational));

    // Second tick paints now that the initial off frame has latched.
    fw.advance_us(33_333);
    assert!(aux.step().is_some());
    pkg.shared()
        .aux_leds
        .with_mut(&mut leds_perm, |leds| {
            assert!(leds.last_step_painted);
        })
        .unwrap();

    // Effects-only update decodes directly into `aux_leds.config` without closing.
    config[181] = 0;
    assert!(pkg.with_state_mut(|state| state.store_serialized_config(&config)));
    assert!(aux.step().is_some());
    pkg.shared()
        .aux_leds
        .with_mut(&mut leds_perm, |leds| {
            assert!(leds.has_runtime_for_test());
            assert!(leds.is_operational());
            assert!(!leds.config_for_test().unwrap().headlights_on);
        })
        .unwrap();
    fw.advance_us(2_000);
    assert!(main.step().is_some());
    assert!(pkg.with_state(FloatOutBoyPackageState::internal_leds_operational));

    // Failed teardown on Close publishes retry_refresh; Main republishes replace_seq.
    pkg.shared()
        .aux_leds
        .with_mut(&mut leds_perm, |leds| {
            leds.last_step_painted = false;
        })
        .unwrap();
    config[232] = FloatOutBoyLedMode::Off.id();
    assert!(pkg.with_state_mut(|state| state.store_serialized_config(&config)));
    if full {
        fill_aux_events(pkg.shared());
    }
    set_host_fail_teardown(true);
    assert!(aux.step().is_some());
    set_host_fail_teardown(false);
    pkg.shared()
        .aux_leds
        .with_mut(&mut leds_perm, |leds| {
            assert!(leds.has_runtime_for_test());
            assert!(!leds.is_operational());
            assert!(!leds.last_step_painted);
        })
        .unwrap();
    fw.advance_us(2_000);
    assert!(main.step().is_some());
    assert!(!pkg.with_state(FloatOutBoyPackageState::internal_leds_operational));

    if full {
        assert!(pkg.shared().aux_events.is_empty());
        // Deliver the retained result once space is available.
        assert!(aux.step().is_some());
        assert!(main.step().is_some());
    }
    // Next Aux tick receives the retried replace_seq and completes teardown.
    assert!(aux.step().is_some());
    pkg.shared()
        .aux_leds
        .with_mut(&mut leds_perm, |leds| {
            assert!(!leds.has_runtime_for_test());
            assert!(!leds.is_operational());
        })
        .unwrap();
    fw.advance_us(2_000);
    assert!(main.step().is_some());
    assert!(!pkg.with_state(FloatOutBoyPackageState::internal_leds_operational));
    let closed = pkg.shared().main_to_aux.version();
    fw.advance_us(2_000);
    assert!(main.step().is_some());
    assert_eq!(pkg.shared().main_to_aux.version(), closed);
}

#[test]
fn aux_startup_wakes_via_semaphore_when_main_finishes_startup_configure() {
    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    assert!(!pkg.with_state(FloatOutBoyPackageState::startup_configured));
    let signal = pkg.shared().startup_signal();
    assert!(
        signal.is_present(),
        "startup semaphore installed before threads spawn"
    );
    assert_eq!(fw.semaphore_signal_count(), 0);

    // Exercise the bounded wait path with a semaphore signal completing startup.
    let mut main = None;
    let ready = signal.wait_until(
        &fw.threads(),
        super::aux_worker::AUX_STARTUP_WAIT_TIMEOUT,
        || {
            if main.is_none() {
                main = Some(
                    pkg.worker::<super::FloatOutBoyMainWorker>()
                        .expect("main worker"),
                );
            }
            pkg.with_state(FloatOutBoyPackageState::startup_configured)
        },
    );
    assert!(ready);
    assert_eq!(
        fw.semaphore_timed_wait_ticks(),
        Some(super::aux_worker::AUX_STARTUP_WAIT_TIMEOUT.as_ticks())
    );
    assert_eq!(fw.semaphore_signal_count(), 1);
    assert_eq!(fw.thread_sleep_count(), 0);

    let aux = pkg.worker::<super::FloatOutBoyAuxWorker>();
    assert!(aux.is_some());
    assert_eq!(fw.thread_sleep_count(), 0);
    assert_eq!(fw.thread_priority_change_count(), 1);
    assert_eq!(fw.semaphore_free_count(), 0);
    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    assert_eq!(fw.semaphore_free_count(), 1);
}

#[test]
fn aux_startup_returns_none_when_terminated_without_hanging() {
    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    fw.fail_semaphore_timeout();
    fw.terminate_threads_after_checks(2);

    assert!(pkg.worker::<super::FloatOutBoyAuxWorker>().is_none());
    assert_eq!(
        fw.semaphore_timed_wait_ticks(),
        Some(super::aux_worker::AUX_STARTUP_WAIT_TIMEOUT.as_ticks())
    );
    assert_eq!(fw.thread_sleep_count(), 0);
    assert_eq!(fw.thread_priority_change_count(), 0);
}

#[test]
fn aux_startup_falls_back_to_1ms_sleep_when_semaphore_is_unavailable() {
    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.fail_semaphore_creation();
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    assert!(!pkg.shared().startup_signal().is_present());

    fw.terminate_threads_after_checks(2);
    assert!(pkg.worker::<super::FloatOutBoyAuxWorker>().is_none());
    assert_eq!(fw.semaphore_timed_wait_ticks(), None);
    assert_eq!(fw.thread_sleep_count(), 1);

    fw.terminate_threads_after_checks(usize::MAX);
    let mut checks = 0;
    let ready = crate::package::state::StartupSignal::default().wait_until(
        &fw.threads(),
        super::aux_worker::AUX_STARTUP_WAIT_TIMEOUT,
        || {
            checks += 1;
            checks >= 2
        },
    );
    assert!(ready);
    assert_eq!(fw.semaphore_timed_wait_ticks(), None);
    assert_eq!(fw.thread_sleep_count(), 3);
}

#[test]
fn aux_motor_snapshot_coalesces_even_when_event_queue_is_full() {
    let io = FirmwareEffects::new_for_test();
    let state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    let (shared, _, _, mut tokens) = FloatOutBoyShared::from_state_with_perms_for_test(state);
    fill_aux_events(&shared);
    let first = crate::package::state::MotorConfigSnapshot {
        battery_cell_count: BatteryCellCount::try_new(12).ok(),
        motor_torque_constant: MotorTorqueConstant::try_from_newton_meters_per_amp(0.25).unwrap(),
        ..Default::default()
    };
    let latest = crate::package::state::MotorConfigSnapshot {
        battery_cell_count: BatteryCellCount::try_new(18).ok(),
        motor_torque_constant: MotorTorqueConstant::try_from_newton_meters_per_amp(0.5).unwrap(),
        ..first
    };
    for value in [first, latest] {
        assert!(
            shared
                .aux_motor_config
                .try_publish(&mut tokens.aux_seed.aux_event_tx, value)
        );
    }
    assert_eq!(shared.aux_events.len(), 8);
    shared
        .main_state
        .with_mut(&mut tokens.main_seed.main_state, |state| {
            let _ = drain_main_inputs(
                &shared,
                &mut tokens.main_seed.tx.rx,
                &mut tokens.main_seed.test_tune_order,
                state,
                &io,
                SystemInstant::default(),
                false,
            );
            assert_eq!(
                state.motor_config.battery_cell_count,
                latest.battery_cell_count
            );
            assert_eq!(
                state.motor_config.motor_torque_constant,
                latest.motor_torque_constant
            );
        })
        .unwrap();
    assert!(shared.aux_events.is_empty());
}

#[test]
fn aux_event_queue_retains_eight_events_in_order_across_wrap() {
    let (queue, mut tx, mut rx) = SpscQueue::<super::InternalLedStepOutcome, 8>::new_parts();
    let event = led_outcome;
    for tick in 0..8 {
        queue.push(&mut tx, event(tick)).unwrap();
    }
    assert!(queue.push(&mut tx, event(8)).is_err());
    for tick in 0..5 {
        assert_eq!(queue.pop(&mut rx), Some(event(tick)));
    }
    for tick in 8..13 {
        queue.push(&mut tx, event(tick)).unwrap();
    }
    for tick in 5..13 {
        assert_eq!(queue.pop(&mut rx), Some(event(tick)));
    }
    assert_eq!(queue.pop(&mut rx), None);
    assert!(core::mem::size_of::<super::InternalLedStepOutcome>() <= 16);
}

#[test]
fn aux_motor_snapshot_keeps_startup_config_until_first_publication() {
    let io = FirmwareEffects::new_for_test();
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    state.motor_config.battery_cell_count = BatteryCellCount::try_new(15).ok();
    let (shared, _, _, mut tokens) = FloatOutBoyShared::from_state_with_perms_for_test(state);
    drain_main_inputs_only_for_test(
        &shared,
        &mut tokens.main_seed,
        &io,
        SystemInstant::default(),
    );
    shared
        .main_state
        .with_mut(&mut tokens.main_seed.main_state, |state| {
            assert_eq!(
                state.motor_config.battery_cell_count,
                BatteryCellCount::try_new(15).ok()
            );
        })
        .unwrap();
}

#[test]
fn execute_pending_persistence_falls_through_to_save_after_failed_restore() {
    use crate::config::{FloatOutBoyConfig, FloatOutBoyConfigImage, FloatOutBoyStartupConfig};

    let firmware = FirmwareTest::new();
    firmware.fail_eeprom_read(vescpkg_rs::EepromWordOffset::from_index(2));
    let writes_before = firmware.eeprom_write_count();
    let started = SystemInstant::from_ticks(0);
    let parked = SystemInstant::from_ticks(SYSTEM_TICK_RATE_HZ * 2);
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    state.make_parked_for_test(started);
    state.set_disengage_and_brake_ticks_for_test(started, started);
    let mut pending = FloatOutBoyConfigImage::defaults();
    assert!(pending.editor().set(
        FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(8.5)
    ));
    state.commit_custom_config(&FloatOutBoyConfig::from_image(&pending), started);
    state.queue_config_restore(crate::package::state::RestoreKind::Settings);

    let wrote = firmware
        .with_effects(|effects| execute_pending_persistence(&mut state, effects, parked, false));
    assert!(wrote);
    assert_eq!(state.pending_restores(), (None, None));
    assert!(firmware.eeprom_write_count() > writes_before);
}
