use super::super::test_support::{
    board, edit_config, sample_all_data_payloads_with_ride_state, tick,
};
use super::FloatOutBoyPackageState;
use crate::package::RideData;
use crate::protocol::{
    FloatOutBoyDarkRideState, FloatOutBoyMode, FloatOutBoyRunState, FloatOutBoyStopCondition,
};
use vescpkg_rs::prelude::*;
use vescpkg_rs::test_support::FirmwareTest;

fn ready_darkride_payloads() -> RideData {
    // C map: darkride READY fixtures keep the same startup payload shape
    // while forcing `FloatOutBoyDarkRideState::Active` for the READY branch in
    // `third_party/float-out-boy/src/main.c:1038-1054`.
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    );
    let ride_state = payloads
        .ride_state()
        .with_darkride(FloatOutBoyDarkRideState::Active);
    payloads
        .with_balance_pitch(Angle::ZERO)
        .with_ride_state(ride_state)
}

fn configure_ready_darkride_imu(firmware: &FirmwareTest) {
    // C map: Float Out Boy's darkride READY gate wants a near-upside-down roll
    // sample while pitch and yaw stay neutral.
    firmware.set_imu_ready(true);
    firmware.set_imu_attitude(Angle::from_degrees(170.0), Angle::ZERO, Angle::ZERO);
}

#[test]
fn darkride_ready_cannot_engage_until_imu_recovery_settles() {
    let fw = FirmwareTest::new();
    configure_ready_darkride_imu(&fw);
    let mut state = FloatOutBoyPackageState::new(ready_darkride_payloads());
    state.initialize_imu_timeout(SystemInstant::from_ticks(10_000));
    // Keep samples fresh and isolate the strict 200 ms recovery threshold.
    for (at, expected) in [
        (12_000, FloatOutBoyRunState::Ready),
        (12_001, FloatOutBoyRunState::Running),
    ] {
        state
            .imu_timeout
            .record_sample(SystemInstant::from_ticks(at));
        tick(&mut state, &fw, at);
        let ride = state.all_data_payloads().ride_state();
        assert_eq!(ride.darkride(), FloatOutBoyDarkRideState::Active);
        assert_eq!(ride.run_state(), expected);
    }
}

#[test]
fn app_data_ready_darkride_engages_on_both_sides_of_roll_grace_boundary_like_float_out_boy() {
    let telemetry = FirmwareTest::new();
    configure_ready_darkride_imu(&telemetry);
    // READY darkride ignores roll during the first second after disengage,
    // then engages with an upside-down roll after the grace period.
    for (ticks, boundary) in [(5_000, "inside grace"), (10_001, "after grace")] {
        let mut state = FloatOutBoyPackageState::new(ready_darkride_payloads());
        tick(&mut state, &telemetry, ticks);

        let ride_state = state.all_data_payloads().ride_state();
        assert_eq!(
            ride_state.run_state(),
            FloatOutBoyRunState::Running,
            "{boundary}"
        );
        assert_eq!(ride_state.stop_condition(), FloatOutBoyStopCondition::None);
    }
}

#[test]
fn app_data_ready_darkride_reverse_stop_blocks_first_second_even_upside_down() {
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(Angle::from_degrees(180.0), Angle::ZERO, Angle::ZERO);
    let payloads = ready_darkride_payloads();
    let payloads = payloads.with_ride_state(
        payloads
            .ride_state()
            .with_stop_condition(FloatOutBoyStopCondition::ReverseStop),
    );

    let mut within_grace = FloatOutBoyPackageState::new(payloads);
    tick(&mut within_grace, &telemetry, 5_000);
    let within_ride_state = within_grace.all_data_payloads().ride_state();
    assert_eq!(within_ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        within_ride_state.stop_condition(),
        FloatOutBoyStopCondition::ReverseStop
    );

    let mut after_grace = FloatOutBoyPackageState::new(payloads);
    tick(&mut after_grace, &telemetry, 10_001);
    let after_ride_state = after_grace.all_data_payloads().ride_state();
    assert_eq!(after_ride_state.run_state(), FloatOutBoyRunState::Running);
    assert_eq!(
        after_ride_state.stop_condition(),
        FloatOutBoyStopCondition::None
    );
}

#[test]
fn ready_darkride_disables_and_alerts_after_ten_seconds_like_float_out_boy() {
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(Angle::from_degrees(90.0), Angle::ZERO, Angle::ZERO);

    for (ticks, expected_darkride, expected_first_high) in [
        (100_000, FloatOutBoyDarkRideState::Active, None),
        (100_001, FloatOutBoyDarkRideState::Upright, Some(52)),
    ] {
        let mut state = FloatOutBoyPackageState::new(ready_darkride_payloads());
        assert!(state.config.edit_via_wire(|editor| editor.set(
            crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
            true
        )));
        state.apply_config_runtime_state();

        tick(&mut state, &telemetry, ticks);

        let ride_state = state.all_data_payloads().ride_state();
        assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
        assert_eq!(ride_state.darkride(), expected_darkride);
        assert_eq!(
            (1..=600).find(|_| matches!(
                state.tick_beeper(),
                Some(crate::beeper::FloatOutBoyBeeperLevel::High)
            )),
            expected_first_high,
        );
    }
}

#[test]
fn ready_darkride_timeout_prevents_same_tick_reactivation_like_float_out_boy() {
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(Angle::from_degrees(151.0), Angle::ZERO, Angle::ZERO);
    let mut state = board(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal);
    edit_config(&mut state, |config| {
        assert!(config.set(crate::config::FloatOutBoyFaultConfig::DARKRIDE_FIELD, true));
    });
    state.darkride.enable_for_test();

    super::super::test_support::tick(&mut state, &telemetry, 100_001);

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(ride_state.darkride(), FloatOutBoyDarkRideState::Upright);
}

#[test]
fn ready_darkride_engagement_rejects_nan_balance_pitch() {
    let payloads = ready_darkride_payloads();
    let disengage_ticks = SystemInstant::from_ticks(0);
    let now = SystemInstant::from_ticks(1_000);
    assert!(!super::darkride::DarkRide::ready_angles_allow_engagement(
        payloads.ride_state(),
        Angle::from_degrees(f32::NAN),
        Angle::from_degrees(5.0),
        Angle::from_degrees(180.0),
        Angle::from_degrees(15.0),
        disengage_ticks,
        now,
    ));
    assert!(super::darkride::DarkRide::ready_angles_allow_engagement(
        payloads.ride_state(),
        Angle::ZERO,
        Angle::from_degrees(5.0),
        Angle::from_degrees(180.0),
        Angle::from_degrees(15.0),
        disengage_ticks,
        now,
    ));
}
