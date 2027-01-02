use super::FloatOutBoyPackageState;
use super::threads::{aux_worker::FloatOutBoyAuxWorker, main_worker::FloatOutBoyMainWorker};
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
    // The test build keeps a cursor between simulated worker drains.
    assert_eq!(core::mem::size_of::<super::state::MainWorkerSeed>(), 1);
    assert_eq!(core::mem::size_of::<super::state::AuxWorkerSeed>(), 0);
    assert_eq!(core::mem::size_of::<super::FloatOutBoyStartTokens>(), 1);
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
fn full_res_94_byte_rt_tune_round_trips_through_the_mailbox() {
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
    let mut payload = [0_u8; super::app_data::RT_TUNE_FULL_MAX_LEN];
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
    use super::state::RuntimeFlagsSnapshot;
    use crate::protocol::FloatOutBoyMode;

    for mode in 0_u8..=3 {
        for ride_mode in [
            FloatOutBoyMode::Normal,
            FloatOutBoyMode::Handtest,
            FloatOutBoyMode::Flywheel,
        ] {
            for ack in [0_u8, 1, 31, 63] {
                for bits in 0_u8..64 {
                    let internal = bits & 1 != 0;
                    let external = mode & 2 != 0;
                    let running = bits & 2 != 0;
                    let configured = bits & 4 != 0;
                    let bms = bits & 8 != 0;
                    let enabled = bits & 16 != 0;
                    let headlights = bits & 32 != 0;
                    let flags = vescpkg_rs::AtomicPacked::new(RuntimeFlagsSnapshot::new());
                    let packed = RuntimeFlagsSnapshot::new()
                        .with_hardware_led_mode_id(mode)
                        .with_internal_leds_capable(internal)
                        .with_lights_enabled(enabled)
                        .with_headlights_enabled(headlights)
                        .with_lights_cmd_ack(ack)
                        .with_running(running)
                        .with_startup_configured(configured)
                        .with_bms_enabled(bms)
                        .with_mode(ride_mode);
                    flags.store(packed);
                    let loaded = flags.load();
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

#[test]
fn lights_control_response_matches_refloat_golden_bytes() {
    let fw = FirmwareTest::new();
    let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
    let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
    main.step().unwrap();
    let send = |bytes: &[u8]| {
        pkg.dispatch_app_data(bytes)
            .unwrap()
            .as_bytes()
            .unwrap()
            .to_vec()
    };
    // A short packet or zero low mask byte is a query, even with upper mask bits.
    assert_eq!(send(&[101, 20, 0, 0, 0, 3]), [101, 20, 3]);
    assert_eq!(send(&[101, 20, 1, 2, 3, 0, 0]), [101, 20, 3]);
    assert_eq!(pkg.shared().main_cmd_queue.len(), 0);
    // Keep partial updates pending until Main consumes them. Unknown bits
    // and trailing bytes must not change the other light.
    for (mask, value, expected) in [(3, 0, 0), (1, 1, 1), (2, 2, 3), (1, 0, 2), (128, 0, 2)] {
        assert_eq!(
            send(&[101, 20, 1, 2, 3, mask, value | 0xfc, 99]),
            [101, 20, expected]
        );
    }
    assert_eq!(pkg.shared().main_cmd_queue.len(), 5);
    main.step().unwrap();
    assert_eq!(send(&[101, 20]), [101, 20, 2]);
    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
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

mod tune_mailbox {
    use super::*;
    use crate::protocol::FloatOutBoyAppDataCommand as Cmd;
    type Pkg = vescpkg_rs::test_support::TestPackage<crate::FloatOutBoyPackage>;
    fn send(pkg: &Pkg, cmd: Cmd, payload: &[u8]) {
        let mut p = std::vec![crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, cmd.id()];
        p.extend_from_slice(payload);
        let _ = pkg.dispatch_app_data(&p);
    }

    fn tune(pkg: &Pkg, kp: i16) {
        let mut p = [0u8; super::super::app_data::RT_TUNE_FULL_MAX_LEN];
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
    fn queued_booster_and_runtime_tune_apply_in_arrival_order() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        main.step().unwrap();

        // Both commands write the booster angle, encoded in hundredths of a degree.
        let booster = || send(&pkg, Cmd::Booster, &[0x42, 0, 0, 0]);
        let runtime = || send(&pkg, Cmd::RtTune, &[0x46; 12]);
        let angle = || {
            pkg.with_state(|s| {
                let bytes = s.serialized_config();
                i16::from_be_bytes([bytes[123], bytes[124]])
            })
        };
        booster();
        runtime();
        main.step().unwrap();
        assert_eq!(angle(), 1100);
        runtime();
        booster();
        main.step().unwrap();
        assert_eq!(angle(), 700);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn rejected_tune_does_not_replay_after_dismount() {
        use crate::protocol::FloatOutBoyRunState;
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        main.step().unwrap();
        let before = gain(&pkg);
        pkg.with_state_mut(|state| state.set_run_state_for_test(FloatOutBoyRunState::Running));
        tune(&pkg, 345);
        tune(&pkg, 0);
        main.step().unwrap();
        assert_eq!(gain(&pkg), before);
        pkg.with_state_mut(|state| state.set_run_state_for_test(FloatOutBoyRunState::Ready));
        main.step().unwrap();
        assert_eq!(gain(&pkg), before);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn defaults_order_survives_wrap_and_a_rejected_command() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        main.step().unwrap();
        let default_gain = gain(&pkg);
        for _ in 0..16 {
            for _ in 0..16 {
                send(&pkg, Cmd::TuneDefaults, &[]);
            }
            send(&pkg, Cmd::TuneDefaults, &[]); // Full. No change to ordering.
            tune(&pkg, 345);
            main.step().unwrap();
            assert_eq!(gain(&pkg), 345);
        }
        tune(&pkg, 456);
        send(&pkg, Cmd::TuneDefaults, &[]);
        main.step().unwrap();
        assert_eq!(gain(&pkg), default_gain);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn save_snapshots_the_latest_tune_in_the_same_drain() {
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
        assert_eq!(&saved[4..6], &456_i16.to_be_bytes());
        assert_eq!(gain(&pkg), 456);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn a_volatile_edit_after_save_changes_readback_but_not_the_saved_image() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        main.step().unwrap();
        pkg.with_state_mut(|state| state.make_parked_for_test(SystemInstant::from_ticks(0)));
        let initial = pkg.get_custom_config(false);

        tune(&pkg, 345);
        send(&pkg, Cmd::CfgSave, &[]);
        send(&pkg, Cmd::TuneDefaults, &[]);
        main.step().unwrap();

        let saved = fw
            .with_effects(|io| io.eeprom().read_image::<320>())
            .unwrap();
        assert_eq!(&saved[4..6], &345_i16.to_be_bytes());
        let published = pkg.get_custom_config(false);
        assert_eq!(&published[4..6], &initial[4..6]);
        assert_eq!(
            published,
            pkg.with_state(FloatOutBoyPackageState::serialized_config)
                .as_slice()
        );
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn save_waits_for_an_interrupted_tune_publication() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        main.step().unwrap();
        pkg.with_state_mut(|state| state.make_parked_for_test(SystemInstant::from_ticks(0)));
        let writes_before = fw.eeprom_write_count();
        tune(&pkg, 345);
        send(&pkg, Cmd::CfgSave, &[]);
        pkg.shared()
            .pending_tune
            .with_write_in_progress_for_test(|| {
                main.step().unwrap();
                assert_eq!(fw.eeprom_write_count(), writes_before);
            });
        tune(&pkg, 456);
        main.step().unwrap();
        let saved = fw
            .with_effects(|effects| effects.eeprom().read_image::<320>())
            .unwrap();
        assert_eq!(&saved[4..6], &456_i16.to_be_bytes());
        assert_eq!(gain(&pkg), 456);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn running_tune_burst_defers_the_latest_save_snapshot_until_parked() {
        use crate::protocol::FloatOutBoyRunState;
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        main.step().unwrap();
        let writes_before = fw.eeprom_write_count();
        let mut riding_tick = |kp| {
            pkg.with_state_mut(|state| state.set_run_state_for_test(FloatOutBoyRunState::Running));
            main.step().unwrap();
            assert_eq!(gain(&pkg), kp);
            assert_eq!(fw.eeprom_write_count(), writes_before);
        };
        for kp in [300, 400, 500] {
            tune(&pkg, kp);
        }
        send(&pkg, Cmd::CfgSave, &[]);
        riding_tick(500);
        tune(&pkg, 600);
        riding_tick(600);

        fw.set_analog_voltages(0.0, 0.0);
        fw.set_imu_ready(true);
        let now = SystemInstant::from_ticks(2 * vescpkg_rs::SYSTEM_TICK_RATE_HZ);
        fw.set_clock_ticks(now.as_ticks());
        pkg.with_state_mut(|state| {
            state.set_run_state_for_test(FloatOutBoyRunState::Ready);
            state.make_parked_for_test(now);
            assert!(state.park_persistence_for_test(now));
        });
        main.step().unwrap();
        assert!(fw.eeprom_write_count() > writes_before);
        let saved = fw
            .with_effects(|effects| effects.eeprom().read_image::<320>())
            .unwrap();
        assert_eq!(&saved[4..6], &500_i16.to_be_bytes());
        assert_eq!(gain(&pkg), 600);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn latest_wins_for_more_than_sixteen_mixed_length_tunes() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        main.step().unwrap();
        let before = pkg.with_state(FloatOutBoyPackageState::serialized_config);
        for len in [
            12, 94, 13, 16, 15, 72, 14, 28, 12, 93, 15, 64, 13, 32, 94, 14, 26,
        ] {
            send(&pkg, Cmd::RtTune, &[0x57; 94][..len]);
        }
        send(&pkg, Cmd::RtTune, &[0x46; 12]);
        main.step().unwrap();
        assert_eq!(gain(&pkg), 210);
        // A superseded packet must not leak its extended fields into the short tune.
        let after = pkg.with_state(FloatOutBoyPackageState::serialized_config);
        assert_eq!(&after[18..24], &before[18..24]);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn tune_bursts_leave_all_sixteen_ordinary_command_slots_usable() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        main.step().unwrap();
        for kp in 300..340 {
            tune(&pkg, kp);
        }
        fill(&pkg, 16);
        assert_eq!(pkg.shared().main_cmd_queue.len(), 16);
        main.step().unwrap();
        assert_eq!(pkg.shared().main_cmd_queue.len(), 0);
        assert_eq!(gain(&pkg), 339);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn ordinary_full_does_not_block_newest_tune_and_updates_resume_after_drain() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        main.step().unwrap();
        fill(&pkg, 16);
        assert_eq!(pkg.shared().main_cmd_queue.len(), 16);
        tune(&pkg, 345);
        tune(&pkg, 456);
        assert_eq!(pkg.shared().main_cmd_queue.len(), 16);
        main.step().unwrap();
        assert_eq!(gain(&pkg), 456);
        tune(&pkg, 567);
        tune(&pkg, 578);
        main.step().unwrap();
        assert_eq!(gain(&pkg), 578);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn custom_config_writes_remain_independent_of_tune_and_command_bursts() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
        let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
        main.step().unwrap();
        for kp in 345..365 {
            tune(&pkg, kp);
        }
        fill(&pkg, 16);
        let mut incoming = default_float_out_boy_config_bytes();
        incoming[incoming.len() - 1] = 0;
        for kp in 301_i16..=306 {
            incoming[4..6].copy_from_slice(&kp.to_be_bytes());
            assert_eq!(pkg.set_custom_config(&incoming), Ok(()));
            assert_eq!(pkg.get_custom_config(false), incoming);
        }
        assert_eq!(pkg.shared().main_cmd_queue.len(), 16);
        main.step().unwrap();
        // Main consumes the pending settings before the queued volatile changes.
        assert_eq!(gain(&pkg), 364);
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }
}

/// Use the registered callbacks and the actual worker order. The command-only
/// test helper omits the ride decision between command drain and persistence.
fn check_mode_exit(
    mode: crate::protocol::FloatOutBoyMode,
    pitch: Angle,
    enter: &[u8],
    exit: &[u8],
) {
    use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};

    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_analog_voltages(0.0, 0.0);
    fw.set_imu_attitude(Angle::ZERO, pitch, Angle::ZERO);
    let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
    let mut main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
    let mut tick = || {
        fw.advance_us(2_000);
        assert!(pkg.dispatch_imu_read(stationary_imu_sample(pitch)));
        main.step().unwrap();
    };
    let ride = || pkg.with_state(|s| s.all_data_payloads().ride_state());
    for _ in 0..120 {
        tick();
    }
    assert_eq!(ride().run_state(), FloatOutBoyRunState::Ready);
    let normal = pkg.get_custom_config(false);
    pkg.dispatch_app_data(enter).unwrap();
    tick();
    assert_eq!(ride().mode(), mode);
    assert_ne!(pkg.get_custom_config(false), normal);

    // Both pads activate on the tick which exits the temporary mode.
    fw.set_analog_voltages(3.0, 3.0);
    pkg.dispatch_app_data(exit).unwrap();
    tick();
    assert_eq!(ride().mode(), FloatOutBoyMode::Normal);
    if mode == FloatOutBoyMode::Flywheel {
        assert_eq!(ride().run_state(), FloatOutBoyRunState::Ready);
        assert!(pkg.with_state(|s| s.all_data_payloads().balance_pitch().as_degrees()) > 70.0);
        tick();
        assert_eq!(ride().run_state(), FloatOutBoyRunState::Ready);
    }
    assert_eq!(pkg.get_custom_config(false), normal);
    assert_eq!(
        pkg.with_state(FloatOutBoyPackageState::pending_restores),
        (None, false)
    );
    assert_eq!(
        pkg.with_state(FloatOutBoyPackageState::serialized_config)
            .as_slice(),
        normal
    );
    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
}

#[test]
fn handtest_exit_restores_normal_settings_before_engagement() {
    use crate::protocol::{FloatOutBoyAppDataCommand, FloatOutBoyMode};
    let cmd = FloatOutBoyAppDataCommand::Handtest.id();
    check_mode_exit(
        FloatOutBoyMode::Handtest,
        Angle::ZERO,
        &[101, cmd, 1],
        &[101, cmd, 0],
    );
}

#[test]
fn flywheel_exit_restores_normal_settings_before_engagement() {
    use crate::protocol::{FloatOutBoyAppDataCommand, FloatOutBoyMode};
    let cmd = FloatOutBoyAppDataCommand::Flywheel.id();
    check_mode_exit(
        FloatOutBoyMode::Flywheel,
        Angle::from_degrees(80.0),
        &[101, cmd, 0x81, 90, 50, 30, 20, 1],
        &[101, cmd, 0x80, 0, 0, 0, 0, 0],
    );
}

struct SaveOrderHarness<'a> {
    fw: &'a FirmwareTest,
    pkg: &'a vescpkg_rs::test_support::TestPackage<crate::FloatOutBoyPackage>,
    main:
        vescpkg_rs::test_support::TestWorker<'a, crate::FloatOutBoyPackage, FloatOutBoyMainWorker>,
    pitch: Angle,
}

fn with_save_order_harness(
    pitch: Angle,
    warmup_ticks: usize,
    run: impl FnOnce(&mut SaveOrderHarness<'_>),
) {
    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_imu_attitude(Angle::ZERO, pitch, Angle::ZERO);
    fw.set_analog_voltages(0.0, 0.0);
    let pkg = fw.start_package::<crate::FloatOutBoyPackage>().unwrap();
    let main = pkg.worker::<FloatOutBoyMainWorker>().unwrap();
    let mut harness = SaveOrderHarness {
        fw: &fw,
        pkg: &pkg,
        main,
        pitch,
    };
    harness.step(warmup_ticks);
    run(&mut harness);
    drop(harness);
    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
}

impl SaveOrderHarness<'_> {
    fn step(&mut self, count: usize) {
        for _ in 0..count {
            self.fw.advance_us(2_000);
            assert!(
                self.pkg
                    .dispatch_imu_read(stationary_imu_sample(self.pitch))
            );
            self.main.step().unwrap();
        }
    }

    fn send(&self, cmd: crate::protocol::FloatOutBoyAppDataCommand, payload: &[u8]) {
        let mut packet = std::vec![crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, cmd.id()];
        packet.extend_from_slice(payload);
        self.pkg.dispatch_app_data(&packet).unwrap();
    }

    fn tune_kp(&mut self, kp: i16) {
        let mut tune = [0_u8; super::app_data::RT_TUNE_FULL_MAX_LEN];
        tune[26..28].copy_from_slice(&kp.to_be_bytes());
        self.send(crate::protocol::FloatOutBoyAppDataCommand::RtTune, &tune);
    }

    fn seed_legacy_imu(&self) {
        self.fw.with_effects(|io| {
            let s = io.settings();
            s.set_imu_mahony_proportional_gain(
                vescpkg_rs::ImuMahonyProportionalGain::try_new(2.0).unwrap(),
            )
            .unwrap();
            s.set_imu_mahony_integral_gain(
                vescpkg_rs::ImuMahonyIntegralGain::try_new(0.25).unwrap(),
            )
            .unwrap();
            s.set_imu_acceleration_confidence_decay(vescpkg_rs::Ratio::from_ratio_const(0.8))
                .unwrap();
        });
        self.fw.clear_settings_write_observations();
    }

    fn run_state(&self) -> crate::protocol::FloatOutBoyRunState {
        self.pkg
            .with_state(|s| s.all_data_payloads().ride_state().run_state())
    }

    fn kp(&self) -> [u8; 2] {
        self.pkg.with_state(|s| {
            let cfg = s.serialized_config();
            [cfg[4], cfg[5]]
        })
    }

    fn eeprom_kp(&self) -> [u8; 2] {
        let persisted = self
            .fw
            .with_effects(|io| io.eeprom().read_image::<320>())
            .unwrap();
        [persisted[4], persisted[5]]
    }
}

#[test]
fn cfg_save_uses_current_tick_footpads_and_flushes_once_per_tick() {
    use crate::protocol::{FloatOutBoyAppDataCommand as Cmd, FloatOutBoyRunState};

    for (step_on, saves, expected_state, expected_writes) in [
        (false, 1, FloatOutBoyRunState::Ready, 81),
        (true, 0, FloatOutBoyRunState::Running, 0),
        (true, 1, FloatOutBoyRunState::Running, 0),
        (false, 3, FloatOutBoyRunState::Ready, 81),
    ] {
        with_save_order_harness(Angle::ZERO, 1_200, |h| {
            assert_eq!(h.run_state(), FloatOutBoyRunState::Ready);
            h.seed_legacy_imu();
            let before = h.fw.eeprom_write_count();

            if step_on {
                h.fw.set_analog_voltages(3.0, 3.0);
            }
            for _ in 0..saves {
                h.send(Cmd::CfgSave, &[]);
            }
            h.step(1);
            assert_eq!(
                h.run_state(),
                expected_state,
                "step_on={step_on} saves={saves}"
            );
            assert_eq!(h.fw.eeprom_write_count() - before, expected_writes);
            assert_eq!(h.fw.float_setting_write_count(), 0);

            // A save deferred by step-on flushes once parked again and migrates IMU settings.
            if step_on && saves > 0 {
                h.fw.set_analog_voltages(0.0, 0.0);
                h.step(1_200);
                assert_eq!(h.run_state(), FloatOutBoyRunState::Ready);
                assert_eq!(h.fw.eeprom_write_count() - before, 81);
                assert_eq!(h.fw.float_setting_write_count(), 3);
            }
        });
    }
}

#[test]
fn step_on_save_then_volatile_edit_defers_original_snapshot_and_migrates_later() {
    use crate::protocol::{FloatOutBoyAppDataCommand as Cmd, FloatOutBoyRunState};

    with_save_order_harness(Angle::ZERO, 1_200, |h| {
        let default_kp = h.kp();
        h.tune_kp(345);
        h.step(1);
        assert_eq!(h.kp(), 345_i16.to_be_bytes());
        h.seed_legacy_imu();
        let before = h.fw.eeprom_write_count();

        h.fw.set_analog_voltages(3.0, 3.0);
        h.send(Cmd::CfgSave, &[]);
        h.send(Cmd::TuneDefaults, &[]);
        h.step(1);
        assert_eq!(h.run_state(), FloatOutBoyRunState::Running);
        assert_eq!(h.kp(), default_kp);
        assert_eq!(h.fw.eeprom_write_count(), before);
        assert_eq!(h.fw.float_setting_write_count(), 0);

        h.fw.set_analog_voltages(0.0, 0.0);
        h.step(1_200);
        assert_eq!(h.fw.eeprom_write_count() - before, 81);
        assert_eq!(h.fw.float_setting_write_count(), 3);
        assert_eq!(h.eeprom_kp(), 345_i16.to_be_bytes());
        assert_eq!(h.kp(), default_kp);
    });
}

#[test]
fn same_drain_save_then_restore_or_lock_preserves_command_order() {
    use crate::protocol::{FloatOutBoyAppDataCommand as Cmd, FloatOutBoyRunState};

    for (lock, step_on) in [(false, false), (true, false), (false, true), (true, true)] {
        with_save_order_harness(Angle::ZERO, 1_200, |h| {
            let mut old_cfg = default_float_out_boy_config_bytes();
            old_cfg[4..6].copy_from_slice(&111_i16.to_be_bytes());
            h.fw.with_effects(|io| {
                io.eeprom()
                    .write_signature_committed_prefix::<320>(&old_cfg)
                    .unwrap();
            });
            h.tune_kp(345);
            h.step(1);
            h.seed_legacy_imu();
            let before = h.fw.eeprom_write_count();

            if step_on {
                h.fw.set_analog_voltages(3.0, 3.0);
            }
            h.send(Cmd::CfgSave, &[]);
            h.send(Cmd::TuneDefaults, &[]);
            if lock {
                h.send(Cmd::Lock, &[1]);
            } else {
                h.send(Cmd::CfgRestore, &[]);
            }
            h.step(1);

            if step_on {
                assert_eq!(h.run_state(), FloatOutBoyRunState::Running, "lock={lock}");
                assert_eq!(h.fw.eeprom_write_count(), before, "lock={lock}");
                assert_eq!(h.fw.float_setting_write_count(), 0, "lock={lock}");
                let expected = if lock {
                    (Some(true), false)
                } else {
                    (None, true)
                };
                assert_eq!(
                    h.pkg.with_state(FloatOutBoyPackageState::pending_restores),
                    expected,
                    "lock={lock}"
                );
            } else {
                assert_eq!(h.fw.eeprom_write_count() - before, 81, "lock={lock}");
                assert_eq!(h.fw.float_setting_write_count(), 3, "lock={lock}");
                assert_eq!(
                    h.pkg.with_state(FloatOutBoyPackageState::pending_restores),
                    (None, false),
                    "lock={lock}"
                );
                assert_eq!(h.eeprom_kp(), 345_i16.to_be_bytes(), "lock={lock}");
                assert_eq!(h.kp(), 345_i16.to_be_bytes(), "lock={lock}");
                assert_eq!(
                    h.pkg
                        .with_state(|s| s.active_config_image().metadata().disabled()),
                    lock,
                    "lock={lock}"
                );
            }
        });
    }
}

#[test]
fn special_mode_save_ordering_handles_exit_and_step_on() {
    use crate::protocol::{FloatOutBoyAppDataCommand as Cmd, FloatOutBoyMode};

    for flywheel in [false, true] {
        let (pitch, enter_cmd, enter_payload, exit_payload) = if flywheel {
            (
                Angle::from_degrees(80.0),
                Cmd::Flywheel,
                &[0x81, 90, 50, 30, 20, 1][..],
                &[0x80, 0, 0, 0, 0, 0][..],
            )
        } else {
            (Angle::ZERO, Cmd::Handtest, &[1][..], &[0][..])
        };
        with_save_order_harness(pitch, 120, |h| {
            let normal = h.pkg.with_state(FloatOutBoyPackageState::serialized_config);
            h.fw.with_effects(|io| {
                io.eeprom()
                    .write_signature_committed_prefix::<320>(&normal)
                    .unwrap();
            });

            for (save_before_exit, step_on) in [(true, false), (false, true)] {
                h.fw.set_analog_voltages(0.0, 0.0);
                h.send(enter_cmd, enter_payload);
                h.step(1);
                let before = h.fw.eeprom_write_count();
                if step_on {
                    h.fw.set_analog_voltages(3.0, 3.0);
                }
                if save_before_exit {
                    h.send(Cmd::CfgSave, &[]);
                    h.send(enter_cmd, exit_payload);
                } else {
                    h.send(enter_cmd, exit_payload);
                    h.send(Cmd::CfgSave, &[]);
                }
                h.step(1);
                assert_eq!(
                    h.pkg
                        .with_state(|s| s.all_data_payloads().ride_state().mode()),
                    FloatOutBoyMode::Normal,
                    "flywheel={flywheel} save_before_exit={save_before_exit}"
                );
                assert_eq!(
                    h.pkg.with_state(FloatOutBoyPackageState::serialized_config),
                    normal,
                    "flywheel={flywheel} save_before_exit={save_before_exit}"
                );
                assert_eq!(
                    h.fw.eeprom_write_count(),
                    before,
                    "flywheel={flywheel} save_before_exit={save_before_exit}"
                );
            }
        });
    }
}
