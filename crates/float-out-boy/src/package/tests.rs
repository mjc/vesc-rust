use super::FloatOutBoyPackageState;
use super::threads::{FloatOutBoyAuxWorker, FloatOutBoyMainWorker};
use crate::package::test_support::{
    FloatOutBoyPackageTestExt, default_float_out_boy_config_bytes, stationary_imu_sample,
};
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{Angle, PackageStopDisposition, SystemInstant, TickDuration};

#[test]
fn deadline_expires_only_after_the_last_allowed_tick() {
    let then = SystemInstant::from_ticks(10_000);

    assert!(
        SystemInstant::from_ticks(20_000).wrapping_duration_since(then)
            <= TickDuration::saturating_from_secs(1)
    );
    assert!(
        SystemInstant::from_ticks(20_001).wrapping_duration_since(then)
            > TickDuration::saturating_from_secs(1)
    );
}

#[test]
fn deadline_preserves_the_strict_boundary_across_wrap() {
    let then = SystemInstant::from_ticks(u32::MAX - 5_000);

    assert!(
        SystemInstant::from_ticks(4_999).wrapping_duration_since(then)
            <= TickDuration::saturating_from_secs(1)
    );
    assert!(
        SystemInstant::from_ticks(5_000).wrapping_duration_since(then)
            > TickDuration::saturating_from_secs(1)
    );
}

#[test]
fn start_rejects_failed_aux_spawn_before_registering_extensions() {
    let firmware = FirmwareTest::new();
    firmware.fail_second_thread_spawn();

    assert!(
        firmware
            .start_package::<crate::FloatOutBoyPackage>()
            .is_err()
    );
    assert_eq!(firmware.thread_spawn_count(), 2);
    assert_eq!(firmware.registered_extension_count(), 0);
}

#[test]
fn start_installs_state_and_returns_ok_with_loader() {
    let firmware = FirmwareTest::new();
    let package = firmware
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start float-out-boy");

    assert_eq!(
        package.get_custom_config(false),
        default_float_out_boy_config_bytes().to_vec()
    );
    assert_eq!(package.stop(), PackageStopDisposition::Drop);
}

#[test]
fn firmware_test_starts_and_steps_float_out_boy_workers_and_callbacks() {
    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut main = pkg
        .worker::<FloatOutBoyMainWorker>()
        .expect("FOB main worker");
    let mut aux = pkg
        .worker::<FloatOutBoyAuxWorker>()
        .expect("FOB aux worker");

    fw.advance_us(2_000);
    assert!(pkg.dispatch_imu_read(stationary_imu_sample(Angle::ZERO)));
    assert!(main.step().is_some());
    assert!(aux.step().is_some());

    let reply = pkg
        .dispatch_app_data(&[101, 31])
        .expect("registered app-data callback");
    let bytes = reply.as_bytes().expect("realtime response");
    assert_eq!(&bytes[..2], &[101, 31]);
    assert!(bytes.len() > 2, "realtime response has a payload");
    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
}

#[test]
fn imu_timeout_replay_stops_propulsion_and_recovers_through_registered_callbacks() {
    use crate::protocol::{FloatOutBoyRunState, FloatOutBoyStopCondition};

    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_imu_attitude(Angle::ZERO, Angle::ZERO, Angle::ZERO);
    fw.set_analog_voltages(0.0, 0.0);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut main = pkg
        .worker::<FloatOutBoyMainWorker>()
        .expect("FOB main worker");

    // Settle through startup and IMU recovery grace (200 ms) while level with footpads released.
    for _ in 0..120 {
        fw.advance_us(2_000);
        assert!(pkg.dispatch_imu_read(stationary_imu_sample(Angle::ZERO)));
        assert!(main.step().is_some());
    }
    assert_eq!(
        pkg.with_state(|s| s.all_data_payloads().ride_state().run_state()),
        FloatOutBoyRunState::Ready
    );

    // Engage while level, then tilt forward so the real IMU callback drives propulsion
    // current through `MotorCommand::Drive`.
    fw.set_analog_voltages(3.0, 3.0);
    for _ in 0..10 {
        fw.advance_us(2_000);
        assert!(pkg.dispatch_imu_read(stationary_imu_sample(Angle::ZERO)));
        assert!(main.step().is_some());
    }
    assert_eq!(
        pkg.with_state(|s| s.all_data_payloads().ride_state().run_state()),
        FloatOutBoyRunState::Running
    );
    for _ in 0..20 {
        fw.advance_us(2_000);
        assert!(pkg.dispatch_imu_read(stationary_imu_sample(Angle::from_degrees(2.0))));
        assert!(main.step().is_some());
    }
    let drive_current_before_dropout = fw.commanded_current().current().as_amps();
    assert!(
        drive_current_before_dropout.abs() > 0.1,
        "expected active propulsion current before IMU dropout, got {drive_current_before_dropout}"
    );
    let current_cmds_before_dropout = fw.current_command_count();
    let idle_cmds_before_dropout = fw.brake_current_command_count() + fw.duty_command_count();

    // Drop IMU callbacks completely while Main continues ticking past the 100 ms IMU timeout window.
    for _ in 0..60 {
        fw.advance_us(2_000);
        assert!(main.step().is_some());
    }
    let post_timeout = pkg.with_state(|s| s.all_data_payloads().ride_state());
    assert_eq!(post_timeout.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        post_timeout.stop_condition(),
        FloatOutBoyStopCondition::ImuTimeout
    );
    assert_eq!(
        fw.current_command_count(),
        current_cmds_before_dropout,
        "no propulsion current commands may be issued after IMU dropout"
    );
    assert!(
        fw.brake_current_command_count() + fw.duty_command_count() > idle_cmds_before_dropout,
        "Main timeout handler must actively command idle brake / stop output on IMU dropout"
    );

    // Release footpads and resume IMU callbacks past recovery grace (200 ms); board stays Ready
    // without issuing propulsion current, then cleanly re-engages when footpads are pressed level.
    fw.set_analog_voltages(0.0, 0.0);
    for _ in 0..120 {
        fw.advance_us(2_000);
        assert!(pkg.dispatch_imu_read(stationary_imu_sample(Angle::ZERO)));
        assert!(main.step().is_some());
    }
    assert_eq!(
        pkg.with_state(|s| s.all_data_payloads().ride_state().run_state()),
        FloatOutBoyRunState::Ready
    );
    assert_eq!(fw.current_command_count(), current_cmds_before_dropout);

    fw.set_analog_voltages(3.0, 3.0);
    for _ in 0..10 {
        fw.advance_us(2_000);
        assert!(pkg.dispatch_imu_read(stationary_imu_sample(Angle::ZERO)));
        assert!(main.step().is_some());
    }
    assert_eq!(
        pkg.with_state(|s| s.all_data_payloads().ride_state().run_state()),
        FloatOutBoyRunState::Running
    );
    assert!(fw.current_command_count() > current_cmds_before_dropout);
    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
}

#[test]
fn package_stops_after_aux_worker_with_active_leds_exits() {
    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut config = default_float_out_boy_config_bytes();
    config[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    assert!(pkg.with_state_mut(|state| state.store_serialized_config(&config)));
    {
        let mut main = pkg
            .worker::<FloatOutBoyMainWorker>()
            .expect("FOB main worker");
        let mut aux = pkg
            .worker::<FloatOutBoyAuxWorker>()
            .expect("FOB aux worker");
        assert!(aux.step().is_some());
        assert!(main.step().is_some());
        assert!(pkg.with_state(FloatOutBoyPackageState::internal_leds_operational));
    }

    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
}

#[cfg(not(feature = "alloc"))]
#[test]
fn package_retains_state_when_internal_led_teardown_fails_on_stop() {
    let fw = FirmwareTest::new();
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut config = default_float_out_boy_config_bytes();
    config[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    assert!(pkg.with_state_mut(|state| state.store_serialized_config(&config)));
    {
        let mut main = pkg
            .worker::<FloatOutBoyMainWorker>()
            .expect("FOB main worker");
        let mut aux = pkg
            .worker::<FloatOutBoyAuxWorker>()
            .expect("FOB aux worker");
        assert!(aux.step().is_some());
        assert!(main.step().is_some());
        assert!(pkg.with_state(FloatOutBoyPackageState::internal_leds_operational));
    }

    fw.set_ws2812_fail_teardown(true);
    let disposition = pkg.stop();
    fw.set_ws2812_fail_teardown(false);
    assert_eq!(disposition, PackageStopDisposition::Retain);
}

#[test]
fn start_tokens_and_channel_perms_are_zero_sized() {
    assert_eq!(core::mem::size_of::<super::state::MainWorkerSeed>(), 0);
    assert_eq!(core::mem::size_of::<super::state::AuxWorkerSeed>(), 0);
    assert_eq!(core::mem::size_of::<super::FloatOutBoyStartTokens>(), 0);
    assert_eq!(core::mem::size_of::<super::state::AppDataChannelPerms>(), 0);
}

#[test]
fn set_cfg_immediate_get_cfg_returns_pending_config_before_main_ticks() {
    let fw = FirmwareTest::new();
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut incoming = default_float_out_boy_config_bytes();
    incoming[4..6].copy_from_slice(&0x0123_u16.to_be_bytes());
    incoming[incoming.len() - 1] = 0; // is_default = false

    assert_eq!(pkg.set_custom_config(&incoming), Ok(()));
    assert_eq!(pkg.get_custom_config(false), incoming.to_vec());

    // Even before Main runs, active_config still holds defaults while pending_config is newer.
    assert_eq!(
        pkg.with_state(|s| s.serialized_config()[4..6].to_vec()),
        default_float_out_boy_config_bytes()[4..6].to_vec()
    );

    // Once Main ticks, Main applies pending_config and get_cfg stays consistent.
    let mut main = pkg
        .worker::<FloatOutBoyMainWorker>()
        .expect("FOB main worker");
    assert!(main.step().is_some());
    assert!(main.step().is_some());
    assert_eq!(
        pkg.with_state(|s| s.serialized_config()[4..6].to_vec()),
        incoming[4..6].to_vec()
    );
    assert_eq!(pkg.get_custom_config(false), incoming.to_vec());
    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
}

#[test]
fn full_res_94_byte_rt_tune_round_trips_through_the_command_queue() {
    let fw = FirmwareTest::new();
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut main = pkg
        .worker::<FloatOutBoyMainWorker>()
        .expect("FOB main worker");

    let mut packet = std::vec![
        crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        crate::protocol::FloatOutBoyAppDataCommand::RtTune.id(),
    ];
    let mut payload = [0_u8; super::callbacks::RT_TUNE_FULL_MAX_LEN];
    // Set kp (full-res slot 0, bytes 26..28) = 345, kp2 (slot 1, bytes 28..30) = 123,
    // brake_tilt_lingering (last slot 33, bytes 92..94) = 4321.
    payload[26..28].copy_from_slice(&345_i16.to_be_bytes());
    payload[28..30].copy_from_slice(&123_i16.to_be_bytes());
    payload[92..94].copy_from_slice(&4321_i16.to_be_bytes());
    packet.extend_from_slice(&payload);

    assert_eq!(
        pkg.dispatch_app_data(&packet)
            .and_then(|reply| reply.as_bytes().map(<[u8]>::to_vec)),
        None
    );
    assert!(main.step().is_some());
    assert!(main.step().is_some());

    pkg.with_state(|state| {
        let cfg = state.serialized_config();
        assert_eq!(&cfg[4..6], &345_i16.to_be_bytes());
        assert_eq!(&cfg[6..8], &123_i16.to_be_bytes());
        assert_eq!(&cfg[178..180], &4321_i16.to_be_bytes());
    });
    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
}

#[test]
fn non_recorder_paths_complete_while_data_recorder_mutex_is_held() {
    use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
    use std::sync::{Arc, Barrier};
    let fw = FirmwareTest::new();
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut main = pkg
        .worker::<FloatOutBoyMainWorker>()
        .expect("FOB main worker");
    let mut aux = pkg
        .worker::<FloatOutBoyAuxWorker>()
        .expect("FOB aux worker");

    let held = Arc::new(Barrier::new(2));
    let release = Arc::new(Barrier::new(2));
    let outcome = std::thread::scope(|scope| {
        let shared = pkg.shared();
        let held_tx = Arc::clone(&held);
        let release_rx = Arc::clone(&release);
        let holder = scope.spawn(move || {
            let mut lock = vescpkg_rs::NoSlowIo::new_for_test();
            shared.with_data_recorder_locked_for_test(&mut lock, || {
                held_tx.wait();
                release_rx.wait();
            });
        });

        held.wait();
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let p = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
            let mut cfg = default_float_out_boy_config_bytes();
            cfg[cfg.len() - 1] = 0; // set_config clears meta.is_default
            assert_eq!(pkg.set_custom_config(&cfg), Ok(()));
            assert_eq!(pkg.get_custom_config(false), cfg.to_vec());
            let _ = pkg.dispatch_extension("ext-bms", &[]);
            assert!(pkg.dispatch_imu_read(stationary_imu_sample(Angle::ZERO)));
            assert!(
                pkg.dispatch_app_data(&[p, FloatOutBoyAppDataCommand::GetAllData.id(), 1])
                    .is_some()
            );
            assert!(
                pkg.dispatch_app_data(&[p, FloatOutBoyAppDataCommand::LcmLightInfo.id()])
                    .is_some()
            );
            assert!(
                pkg.dispatch_app_data(&[p, FloatOutBoyAppDataCommand::LcmDeviceInfo.id()])
                    .is_some()
            );
            assert!(
                pkg.dispatch_app_data(&[p, FloatOutBoyAppDataCommand::LcmPoll.id()])
                    .is_some()
            );
            assert!(
                pkg.dispatch_app_data(&[p, FloatOutBoyAppDataCommand::AlertsList.id()])
                    .is_some()
            );
            assert!(aux.step().is_some());
            assert!(main.step().is_some());
        }));
        release.wait();
        holder.join().expect("holder thread exited cleanly");
        result
    });
    if let Err(payload) = outcome {
        std::panic::resume_unwind(payload);
    }

    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
}

#[test]
fn lcm_runs_lock_free_in_app_data_and_syncs_brightness_via_lcm_sync_word() {
    let fw = FirmwareTest::new();
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut main = pkg
        .worker::<FloatOutBoyMainWorker>()
        .expect("FOB main worker");

    let mut cfg = default_float_out_boy_config_bytes();
    cfg[232] = crate::leds::FloatOutBoyLedMode::External.id();
    cfg[187..189].copy_from_slice(&4100_u16.to_be_bytes()); // front = 41%
    cfg[201..203].copy_from_slice(&8200_u16.to_be_bytes()); // headlights = 82%
    cfg[214..216].copy_from_slice(&1500_u16.to_be_bytes()); // status off = 15%
    cfg[216..218].copy_from_slice(&6300_u16.to_be_bytes()); // status on = 63%
    assert_eq!(pkg.set_custom_config(&cfg), Ok(()));
    assert!(main.step().is_some());
    assert!(main.step().is_some());

    // Synced configured brightness appears on LcmLightInfo without touching main_state.
    let info = pkg
        .dispatch_app_data(&[101, 25])
        .expect("LcmLightInfo reply");
    assert_eq!(
        info.as_bytes(),
        Some(&[101, 25, 3, 82, 41, 63, 0, 0, 0, 0, 0, 0][..])
    );

    // Local AppData LcmLightCtrl override sticks across subsequent LcmPoll/LcmLightInfo.
    assert_eq!(
        pkg.dispatch_app_data(&[101, 26, 11, 22, 33, 0xde, 0xad])
            .and_then(|reply| reply.as_bytes().map(<[u8]>::to_vec)),
        None
    );
    let poll = pkg
        .dispatch_app_data(&[101, 24, b'F', b'O', b'B', 0])
        .expect("LcmPoll reply");
    let poll_bytes = poll.as_bytes().expect("poll bytes");
    assert_eq!(&poll_bytes[11..], &[11, 22, 33, 0xde, 0xad]);

    let dev = pkg
        .dispatch_app_data(&[101, 27])
        .expect("LcmDeviceInfo reply");
    assert_eq!(dev.as_bytes(), Some(&[101, 27, b'F', b'O', b'B', 0][..]));

    // A fresh config push from Main bumps the packed LCM generation and overwrites local brightness.
    cfg[201..203].copy_from_slice(&5500_u16.to_be_bytes());
    assert_eq!(pkg.set_custom_config(&cfg), Ok(()));
    assert!(main.step().is_some());
    let updated_info = pkg
        .dispatch_app_data(&[101, 25])
        .expect("updated LcmLightInfo reply");
    assert_eq!(
        updated_info.as_bytes(),
        Some(&[101, 25, 3, 55, 41, 63, 0, 0, 0, 0, 0, 0][..])
    );
    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
}

#[test]
fn runtime_flags_pack_and_unpack_every_field() {
    use super::state::{ControllerInputSource, RuntimeFlagsSnapshot};
    use crate::protocol::FloatOutBoyMode;

    for source in [
        ControllerInputSource::Disabled,
        ControllerInputSource::Remote,
        ControllerInputSource::Ppm,
    ] {
        for mode in [0_u8, 1, 5, 15] {
            for ride_mode in [
                FloatOutBoyMode::Normal,
                FloatOutBoyMode::Handtest,
                FloatOutBoyMode::Flywheel,
            ] {
                for ack in [0_u8, 1, 31, 63] {
                    for bits in 0_u8..128 {
                        let internal = bits & 1 != 0;
                        let external = bits & 2 != 0;
                        let running = bits & 4 != 0;
                        let configured = bits & 8 != 0;
                        let bms = bits & 16 != 0;
                        let enabled = bits & 32 != 0;
                        let headlights = bits & 64 != 0;
                        let flags = vescpkg_rs::AtomicPacked::new(RuntimeFlagsSnapshot::new());
                        let packed = RuntimeFlagsSnapshot::new()
                            .with_controller_input_source(source)
                            .with_hardware_led_mode_id(mode)
                            .with_internal_leds_capable(internal)
                            .with_external_leds_enabled(external)
                            .with_lights_enabled(enabled)
                            .with_headlights_enabled(headlights)
                            .with_lights_cmd_ack(ack)
                            .with_running(running)
                            .with_startup_configured(configured)
                            .with_bms_enabled(bms)
                            .with_mode(ride_mode);
                        flags.store(packed);
                        let loaded = flags.load();
                        assert_eq!(loaded.controller_input_source(), source);
                        assert_eq!(loaded.hardware_led_mode_id(), mode);
                        assert_eq!(loaded.internal_leds_capable(), internal);
                        assert_eq!(loaded.external_leds_enabled(), external);
                        assert_eq!(loaded.lights_enabled(), enabled);
                        assert_eq!(loaded.headlights_enabled(), headlights);
                        assert_eq!(loaded.lights_cmd_ack(), ack);
                        assert_eq!(loaded.is_running(), running);
                        assert_eq!(loaded.startup_configured(), configured);
                        assert_eq!(loaded.bms_enabled(), bms);
                        assert_eq!(loaded.mode(), ride_mode);
                    }
                }
            }
        }
    }
}

#[test]
fn lights_reply_tracks_only_commands_accepted_by_main() {
    use crate::protocol::FloatOutBoyAppDataCommand as Cmd;
    for occupied in [15, 16] {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        main.step().unwrap();
        let lights = |mask, value| {
            let packet = [101, Cmd::LightsControl.id(), 0, 0, 0, mask, value];
            pkg.dispatch_app_data(&packet).unwrap().as_bytes().unwrap()[2]
        };
        assert_eq!(lights(0, 0), 3);
        // Keep a partial override in flight when the next request is rejected.
        assert_eq!(lights(1, 0), 2);
        for _ in 1..occupied {
            let _ = pkg.dispatch_app_data(&[101, Cmd::AlertsControl.id(), 1]);
        }
        assert_eq!(pkg.shared().main_cmd_queue.len(), occupied);
        let expected = if occupied == 15 { 0 } else { 2 };
        assert_eq!(lights(2, 0), expected);
        assert_eq!(lights(0, 0), expected);
        main.step().unwrap();
        assert_eq!(lights(0, 0), expected);
        let flags = pkg.shared().runtime_flags();
        assert!(!flags.lights_enabled());
        assert_eq!(flags.headlights_enabled(), expected == 2);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }
}

#[test]
fn external_brightness_survives_any_number_of_unread_updates() {
    use crate::protocol::FloatOutBoyAppDataCommand as Cmd;
    let fw = FirmwareTest::new();
    let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
    let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
    let mut cfg = default_float_out_boy_config_bytes();
    cfg[232] = crate::leds::FloatOutBoyLedMode::External.id();
    cfg[201..203].copy_from_slice(&8200_u16.to_be_bytes());
    assert_eq!(pkg.set_custom_config(&cfg), Ok(()));
    main.step().unwrap();
    main.step().unwrap();
    let brightness = || {
        pkg.dispatch_app_data(&[101, Cmd::LcmLightInfo.id()])
            .unwrap()
            .as_bytes()
            .unwrap()[3]
    };
    assert_eq!(brightness(), 82);
    for (n, value, expected) in [(64, 0, 0), (63, 3, 82), (65, 0, 0), (128, 0, 0)] {
        let _ = pkg.dispatch_app_data(&[101, Cmd::LcmLightCtrl.id(), 17, 22, 33]);
        main.step().unwrap();
        assert_eq!(brightness(), 17);
        for _ in 0..n {
            let _ = pkg.dispatch_app_data(&[101, Cmd::LightsControl.id(), 0, 0, 0, 3, value]);
            main.step().unwrap();
        }
        assert_eq!(brightness(), expected, "after {n} updates");
        assert_eq!(brightness(), expected);
    }
    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
}

mod tune_queue {
    use super::*;
    use crate::protocol::FloatOutBoyAppDataCommand as Cmd;
    type Pkg = vescpkg_rs::test_support::TestPackage<crate::FloatOutBoyPackage>;
    fn send(pkg: &Pkg, cmd: Cmd, payload: &[u8]) {
        let mut p = std::vec![crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, cmd.id()];
        p.extend_from_slice(payload);
        let _ = pkg.dispatch_app_data(&p);
    }

    fn tune(pkg: &Pkg, kp: i16) {
        let mut p = [0u8; super::super::callbacks::RT_TUNE_FULL_MAX_LEN];
        p[26..28].copy_from_slice(&kp.to_be_bytes());
        p[28..30].copy_from_slice(&123_i16.to_be_bytes());
        send(pkg, Cmd::RtTune, &p);
    }

    fn gain(pkg: &Pkg) -> i16 {
        pkg.with_state(|s| {
            let b = s.serialized_config();
            i16::from_be_bytes([b[4], b[5]])
        })
    }

    fn fill(pkg: &Pkg, n: usize) {
        for _ in 0..n {
            send(pkg, Cmd::AlertsControl, &[1]);
        }
    }

    #[test]
    fn defaults_cannot_consume_a_later_tune() {
        for with_a in [false, true] {
            let fw = FirmwareTest::new();
            let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
            let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
            main.step().unwrap();
            if with_a {
                tune(&pkg, 345);
            }
            send(&pkg, Cmd::TuneDefaults, &[]);
            tune(&pkg, 456);
            for _ in 0..3 {
                main.step().unwrap();
            }
            let observed = gain(&pkg);
            assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
            assert_eq!(observed, 456);
        }
    }

    #[test]
    fn rejected_tune_cannot_overwrite_an_accepted_tune() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        main.step().unwrap();
        tune(&pkg, 345);
        fill(&pkg, 15);
        assert_eq!(pkg.shared().main_cmd_queue.len(), 16);
        tune(&pkg, 456);
        for _ in 0..3 {
            main.step().unwrap();
        }
        assert_eq!(gain(&pkg), 345);
        tune(&pkg, 456);
        main.step().unwrap();
        assert_eq!(gain(&pkg), 456);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn save_sees_the_preceding_tune_and_main_keeps_the_following_one() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        main.step().unwrap();
        pkg.with_state_mut(|state| state.make_parked_for_test(SystemInstant::from_ticks(0)));
        tune(&pkg, 345);
        send(&pkg, Cmd::CfgSave, &[]);
        tune(&pkg, 456);
        main.step().unwrap();
        let saved = fw
            .with_effects(|effects| effects.eeprom().read_image::<320>())
            .unwrap();
        assert_eq!(&saved[4..6], &345_i16.to_be_bytes());
        assert_eq!(gain(&pkg), 456);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn full_tune_storage_rejects_only_large_tunes_and_recovers_after_drain() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        main.step().unwrap();
        for base in [300, 400, 500] {
            tune(&pkg, base);
            tune(&pkg, base + 1);
            tune(&pkg, base + 2);
            assert_eq!(pkg.shared().main_cmd_queue.len(), 2);
            fill(&pkg, 14);
            assert_eq!(pkg.shared().main_cmd_queue.len(), 16);
            main.step().unwrap();
            assert_eq!(gain(&pkg), base + 1);
        }
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn all_sixteen_short_runtime_tunes_fit_inline() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        main.step().unwrap();
        for len in (12..=15).cycle().take(16) {
            send(&pkg, Cmd::RtTune, &[0x46; 15][..len]);
        }
        assert!(pkg.shared().tune_payloads.is_empty());
        assert_eq!(pkg.shared().main_cmd_queue.len(), 16);
        main.step().unwrap();
        assert_eq!(pkg.shared().main_cmd_queue.len(), 0);
        assert_eq!(gain(&pkg), 210);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn custom_config_writes_do_not_need_a_free_command_or_tune_slot() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        main.step().unwrap();
        tune(&pkg, 345);
        tune(&pkg, 456);
        fill(&pkg, 14);
        let mut incoming = default_float_out_boy_config_bytes();
        incoming[incoming.len() - 1] = 0;
        for kp in 301_i16..=306 {
            incoming[4..6].copy_from_slice(&kp.to_be_bytes());
            assert_eq!(pkg.set_custom_config(&incoming), Ok(()));
            assert_eq!(pkg.get_custom_config(false), incoming);
        }
        assert_eq!(pkg.shared().main_cmd_queue.len(), 16);
        assert_eq!(pkg.shared().tune_payloads.len(), 2);
        main.step().unwrap();
        // Main consumes the pending settings before the queued volatile changes.
        assert_eq!(gain(&pkg), 456);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn rejecting_a_tune_on_a_full_command_ring_leaves_no_orphan_payload() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        main.step().unwrap();
        let before = gain(&pkg);
        fill(&pkg, 16);
        tune(&pkg, 345);
        main.step().unwrap();
        assert_eq!(gain(&pkg), before);
        tune(&pkg, 456);
        tune(&pkg, 567);
        main.step().unwrap();
        assert_eq!(gain(&pkg), 567);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }
}
