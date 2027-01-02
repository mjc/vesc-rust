//! Coverage for Float Out Boy package motor-control state.

use super::{
    DriveSource, FiniteCurrent, IdleBrakeState, MotorCommand, MotorControl, ParkingBrakeMode,
    ToneState, ToneWave,
};
use crate::protocol::FloatOutBoyRunState;
use core::num::NonZeroU16;
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{BrakeCurrent, FirmwareMotorOutput, MotorCurrent};
use vescpkg_rs::{Current, Frequency, Rpm, SampleRate, SystemInstant, VescSeconds, WireByte};

impl IdleBrakeState {
    pub(in crate::package) const fn set_brake_timer_ticks(&mut self, ticks: SystemInstant) {
        self.brake_timer_ticks = ticks;
    }
}

impl MotorControl {
    #[must_use]
    #[inline]
    pub(in crate::package) fn apply(
        &mut self,
        motor: FirmwareMotorOutput,
        run_state: FloatOutBoyRunState,
        abs_erpm: Rpm,
        system_time_ticks: SystemInstant,
        (parking_brake_mode, brake_current): (ParkingBrakeMode, MotorCurrent),
        requested_current: Option<MotorCurrent>,
    ) -> bool {
        self.apply_command(
            motor,
            match (run_state, requested_current) {
                (FloatOutBoyRunState::Disabled, _) => MotorCommand::Disabled,
                (FloatOutBoyRunState::Running, Some(current)) => {
                    MotorCommand::Drive(DriveSource::Balance, current)
                }
                (_, Some(current)) => MotorCommand::Drive(DriveSource::Remote, current),
                (_, None) => MotorCommand::IdleBrake(BrakeCurrent::new(brake_current.current())),
            },
            parking_brake_mode,
            abs_erpm,
            system_time_ticks,
        )
    }
}

const IDLE_BRAKE: (ParkingBrakeMode, MotorCurrent) = (
    ParkingBrakeMode::IDLE,
    MotorCurrent::new(Current::from_amps(50.0)),
);

#[test]
fn parking_brake_mode_preserves_unknown_firmware_values() {
    assert_eq!(u8::from(ParkingBrakeMode::from(0xff)), 0xff);
}

#[test]
fn shared_motor_control_applies_supplied_current_and_idle_parking_brake() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();

    assert!(control.apply(
        firmware.motor(),
        FloatOutBoyRunState::Ready,
        Rpm::ZERO,
        SystemInstant::from_ticks(5_000),
        IDLE_BRAKE,
        Some(MotorCurrent::new(Current::from_amps(5.0))),
    ));
    assert_eq!(firmware.reset_timeout_count(), 1);
    assert_eq!(firmware.current_off_delay_count(), 1);
    assert_eq!(
        firmware.commanded_current_off_delay(),
        VescSeconds::from_seconds(0.05)
    );
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 5.0);

    assert!(control.apply(
        firmware.motor(),
        FloatOutBoyRunState::Ready,
        Rpm::ZERO,
        SystemInstant::from_ticks(5_000),
        IDLE_BRAKE,
        None,
    ));
    assert_eq!(firmware.duty_command_count(), 1);
}

#[test]
fn startup_and_ready_both_apply_idle_parking_brake_policy() {
    for run_state in [FloatOutBoyRunState::Startup, FloatOutBoyRunState::Ready] {
        let firmware = FirmwareTest::new();
        let mut control = MotorControl::default();

        assert!(control.apply(
            firmware.motor(),
            run_state,
            Rpm::ZERO,
            SystemInstant::from_ticks(0),
            IDLE_BRAKE,
            None,
        ));
        assert_eq!(firmware.duty_command_count(), 1);
    }
}

#[test]
fn shared_motor_control_sets_zero_once_while_disabled() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();

    assert!(control.apply(
        firmware.motor(),
        FloatOutBoyRunState::Disabled,
        Rpm::ZERO,
        SystemInstant::from_ticks(0),
        IDLE_BRAKE,
        None,
    ));
    assert_eq!(firmware.current_command_count(), 1);
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 0.0);
    assert!(!control.apply(
        firmware.motor(),
        FloatOutBoyRunState::Disabled,
        Rpm::ZERO,
        SystemInstant::from_ticks(0),
        IDLE_BRAKE,
        None,
    ));
    assert_eq!(firmware.current_command_count(), 1);
}

#[test]
fn shared_motor_control_holds_above_10_erpm_and_does_not_reset_expired_timer_on_parking_brake() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();

    // Stationary > 1 s since default timer epoch: parking-brake entry must NOT reset the expired timer.
    assert!(control.apply(
        firmware.motor(),
        FloatOutBoyRunState::Ready,
        Rpm::ZERO,
        SystemInstant::from_ticks(20_000),
        IDLE_BRAKE,
        None,
    ));
    assert_eq!(firmware.reset_timeout_count(), 1);
    assert_eq!(firmware.current_command_count(), 1);
    assert_eq!(firmware.duty_command_count(), 0);
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 0.0);

    // Moving at 15 ERPM (> 10 ERPM threshold) refreshes the brake timer and engages duty-0 hold.
    assert!(control.apply(
        firmware.motor(),
        FloatOutBoyRunState::Ready,
        Rpm::from_revolutions_per_minute(15.0),
        SystemInstant::from_ticks(20_100),
        IDLE_BRAKE,
        None,
    ));
    assert_eq!(firmware.duty_command_count(), 1);
}

#[test]
fn shared_motor_control_modulates_requested_current_for_tones() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();
    control.play_tone(
        Frequency::from_hertz(70.0),
        MotorCurrent::new(Current::from_amps(2.0)),
        SampleRate::from_hertz(832.0),
    );

    for _ in 0..4 {
        assert!(control.apply(
            firmware.motor(),
            FloatOutBoyRunState::Running,
            Rpm::ZERO,
            SystemInstant::from_ticks(0),
            IDLE_BRAKE,
            Some(MotorCurrent::new(Current::from_amps(5.0))),
        ));
        assert_f32_eq!(firmware.commanded_current().current().as_amps(), 3.0);
    }

    assert!(control.apply(
        firmware.motor(),
        FloatOutBoyRunState::Running,
        Rpm::ZERO,
        SystemInstant::from_ticks(0),
        IDLE_BRAKE,
        Some(MotorCurrent::new(Current::from_amps(5.0))),
    ));
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 7.0);

    control.stop_tone();
    assert!(control.apply(
        firmware.motor(),
        FloatOutBoyRunState::Running,
        Rpm::ZERO,
        SystemInstant::from_ticks(0),
        IDLE_BRAKE,
        Some(MotorCurrent::new(Current::from_amps(5.0))),
    ));
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 5.0);
}

#[test]
fn continuous_tone_replaces_a_click_without_inheriting_its_stop_count() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();
    let rate = SampleRate::from_hertz(1_400.0);
    control.play_click(WireByte::new(6), rate);
    for (tick, expected) in [-6.0, 2.0, 2.0, -2.0, -2.0, 2.0, 2.0, -2.0]
        .into_iter()
        .enumerate()
    {
        if tick != 0 {
            control.play_tone(
                Frequency::from_hertz(350.0),
                MotorCurrent::new(Current::from_amps(2.0)),
                rate,
            );
        }
        assert!(control.apply(
            firmware.motor(),
            FloatOutBoyRunState::Running,
            Rpm::ZERO,
            SystemInstant::from_ticks(0),
            (ParkingBrakeMode::NEVER, MotorCurrent::ZERO),
            None,
        ));
        assert_f32_eq!(firmware.commanded_current().current().as_amps(), expected);
    }
}

#[test]
fn shared_motor_control_keeps_high_frequency_tones_alive() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();
    control.play_tone(
        Frequency::from_hertz(1_000.0),
        MotorCurrent::new(Current::from_amps(2.0)),
        SampleRate::from_hertz(500.0),
    );

    assert!(control.apply(
        firmware.motor(),
        FloatOutBoyRunState::Running,
        Rpm::ZERO,
        SystemInstant::from_ticks(0),
        (ParkingBrakeMode::NEVER, MotorCurrent::ZERO),
        Some(MotorCurrent::new(Current::ZERO)),
    ));
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 2.0);
}

#[test]
fn shared_motor_control_preserves_long_tone_half_periods_above_255_ticks() {
    let mut control = MotorControl::default();
    control.play_tone(
        Frequency::from_hertz(10.0),
        MotorCurrent::new(Current::from_amps(1.0)),
        SampleRate::from_hertz(10_000.0),
    );

    let firmware = FirmwareTest::new();
    for tick in 1..=500 {
        assert!(control.apply(
            firmware.motor(),
            FloatOutBoyRunState::Running,
            Rpm::ZERO,
            SystemInstant::from_ticks(tick),
            (ParkingBrakeMode::NEVER, MotorCurrent::ZERO),
            None,
        ));
        let expected = if tick == 500 { 1.0 } else { -1.0 };
        assert_f32_eq!(firmware.commanded_current().current().as_amps(), expected);
    }
}

#[test]
fn play_click_handles_zero_current_and_invalid_sample_rate() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();
    let rate = SampleRate::from_hertz(1_400.0);

    control.play_tone(
        Frequency::from_hertz(70.0),
        MotorCurrent::new(Current::from_amps(2.0)),
        rate,
    );
    let active_tone = control;
    control.play_click(WireByte::new(0), rate);
    assert_eq!(control, active_tone);

    control.play_click(WireByte::new(6), SampleRate::from_hertz(0.0));
    assert!(control.apply(
        firmware.motor(),
        FloatOutBoyRunState::Running,
        Rpm::ZERO,
        SystemInstant::from_ticks(0),
        (ParkingBrakeMode::NEVER, MotorCurrent::ZERO),
        Some(MotorCurrent::new(Current::from_amps(5.0))),
    ));
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 5.0);

    control.play_click(WireByte::new(6), rate);
    for expected in [-6.0, 6.0, 6.0, -6.0, -6.0, -6.0, 0.0] {
        assert!(control.apply(
            firmware.motor(),
            FloatOutBoyRunState::Running,
            Rpm::ZERO,
            SystemInstant::from_ticks(0),
            (ParkingBrakeMode::NEVER, MotorCurrent::ZERO),
            Some(MotorCurrent::new(Current::ZERO)),
        ));
        assert_f32_eq!(firmware.commanded_current().current().as_amps(), expected);
    }
}

#[test]
fn shared_motor_control_stops_tone_on_invalid_frequency_rate_or_intensity() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();

    for (freq, intensity, rate) in [
        (0.0, 2.0, 500.0),
        (-100.0, 2.0, 500.0),
        (f32::NAN, 2.0, 500.0),
        (f32::INFINITY, 2.0, 500.0),
        (200.0, 2.0, 0.0),
        (200.0, 2.0, -500.0),
        (200.0, 2.0, f32::NAN),
        (200.0, f32::NAN, 500.0),
        (200.0, f32::INFINITY, 500.0),
    ] {
        control.play_tone(
            Frequency::from_hertz(350.0),
            MotorCurrent::new(Current::from_amps(2.0)),
            SampleRate::from_hertz(500.0),
        );
        control.play_tone(
            Frequency::from_hertz(freq),
            MotorCurrent::new(Current::from_amps(intensity)),
            SampleRate::from_hertz(rate),
        );
        assert!(control.apply(
            firmware.motor(),
            FloatOutBoyRunState::Running,
            Rpm::ZERO,
            SystemInstant::from_ticks(0),
            (ParkingBrakeMode::NEVER, MotorCurrent::ZERO),
            Some(MotorCurrent::new(Current::from_amps(5.0))),
        ));
        assert_f32_eq!(firmware.commanded_current().current().as_amps(), 5.0);
    }
}

#[test]
fn non_finite_requested_current_while_running_never_falls_through_to_idle_brake() {
    for mode in [
        ParkingBrakeMode::ALWAYS,
        ParkingBrakeMode::IDLE,
        ParkingBrakeMode::NEVER,
    ] {
        for amps in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let firmware = FirmwareTest::new();
            let mut control = MotorControl::default();

            assert!(!control.apply(
                firmware.motor(),
                FloatOutBoyRunState::Running,
                Rpm::ZERO,
                SystemInstant::from_ticks(0),
                (mode, MotorCurrent::new(Current::from_amps(50.0))),
                Some(MotorCurrent::new(Current::from_amps(amps))),
            ));
            assert_eq!(firmware.reset_timeout_count(), 1);
            assert_eq!(firmware.current_command_count(), 1);
            assert_f32_eq!(firmware.commanded_current().current().as_amps(), 0.0);
            assert_eq!(firmware.duty_command_count(), 0);
            assert_eq!(firmware.brake_current_command_count(), 0);
        }
    }
}

#[test]
fn idle_brake_holds_at_rest_and_refreshes_while_moving() {
    let firmware = FirmwareTest::new();
    let mut idle_brake = IdleBrakeState::released_at(SystemInstant::from_ticks(5_000));
    assert!(idle_brake.apply(
        firmware.motor(),
        Rpm::ZERO,
        ParkingBrakeMode::IDLE,
        BrakeCurrent::new(Current::from_amps(50.0)),
        SystemInstant::from_ticks(5_500),
    ));
    assert_eq!(firmware.duty_command_count(), 1);
    assert_eq!(firmware.brake_current_command_count(), 0);

    // Moving past 2000 ERPM switches from duty-0 hold to configured brake current.
    assert!(idle_brake.apply(
        firmware.motor(),
        Rpm::from_revolutions_per_minute(2_500.0),
        ParkingBrakeMode::IDLE,
        BrakeCurrent::new(Current::from_amps(50.0)),
        SystemInstant::from_ticks(5_600),
    ));
    assert_eq!(firmware.brake_current_command_count(), 1);
    assert_eq!(
        idle_brake.brake_timer_ticks(),
        SystemInstant::from_ticks(5_600)
    );
}

#[test]
fn apply_command_validates_finiteness_after_tone_mixing_and_disabled_ignores_tone() {
    for mode in [
        ParkingBrakeMode::ALWAYS,
        ParkingBrakeMode::IDLE,
        ParkingBrakeMode::NEVER,
    ] {
        let firmware = FirmwareTest::new();
        let mut control = MotorControl {
            tone: ToneState::Continuous {
                wave: ToneWave {
                    half_period: NonZeroU16::MIN,
                    remaining: NonZeroU16::MIN,
                    high: false,
                    intensity: MotorCurrent::new(Current::from_amps(f32::NAN)),
                },
            },
            ..MotorControl::default()
        };

        assert!(!control.apply_command(
            firmware.motor(),
            MotorCommand::Drive(
                DriveSource::Balance,
                MotorCurrent::new(Current::from_amps(5.0))
            ),
            mode,
            Rpm::ZERO,
            SystemInstant::from_ticks(0),
        ));
        assert_eq!(firmware.reset_timeout_count(), 1);
        assert_eq!(firmware.current_command_count(), 1);
        assert_f32_eq!(firmware.commanded_current().current().as_amps(), 0.0);
        assert_eq!(firmware.duty_command_count(), 0);
        assert_eq!(firmware.brake_current_command_count(), 0);
    }

    {
        let overflow_firmware = FirmwareTest::new();
        let mut overflow_control = MotorControl::default();
        overflow_control.play_tone(
            Frequency::from_hertz(350.0),
            MotorCurrent::new(Current::from_amps(f32::MAX)),
            SampleRate::from_hertz(500.0),
        );
        assert!(!overflow_control.apply_command(
            overflow_firmware.motor(),
            MotorCommand::Drive(
                DriveSource::Balance,
                MotorCurrent::new(Current::from_amps(f32::MAX))
            ),
            ParkingBrakeMode::ALWAYS,
            Rpm::ZERO,
            SystemInstant::from_ticks(0),
        ));
        assert_eq!(overflow_firmware.reset_timeout_count(), 1);
        assert_eq!(overflow_firmware.current_command_count(), 1);
        assert_f32_eq!(
            overflow_firmware.commanded_current().current().as_amps(),
            0.0
        );
        assert_eq!(overflow_firmware.duty_command_count(), 0);
        assert_eq!(overflow_firmware.brake_current_command_count(), 0);
    }

    {
        let disabled_firmware = FirmwareTest::new();
        let mut disabled_control = MotorControl::default();
        disabled_control.play_tone(
            Frequency::from_hertz(350.0),
            MotorCurrent::new(Current::from_amps(2.0)),
            SampleRate::from_hertz(500.0),
        );
        assert!(disabled_control.apply_command(
            disabled_firmware.motor(),
            MotorCommand::Disabled,
            ParkingBrakeMode::IDLE,
            Rpm::ZERO,
            SystemInstant::from_ticks(0),
        ));
        assert_eq!(disabled_firmware.reset_timeout_count(), 0);
        assert_eq!(disabled_firmware.current_command_count(), 1);
        assert_f32_eq!(
            disabled_firmware.commanded_current().current().as_amps(),
            0.0
        );
        assert!(!disabled_control.apply_command(
            disabled_firmware.motor(),
            MotorCommand::Disabled,
            ParkingBrakeMode::IDLE,
            Rpm::ZERO,
            SystemInstant::from_ticks(0),
        ));
        assert_eq!(disabled_firmware.current_command_count(), 1);
    }
}

#[test]
fn finite_current_try_new_rejects_non_finite_values() {
    for amps in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let raw = MotorCurrent::new(Current::from_amps(amps));
        assert!(FiniteCurrent::try_new(raw).is_none());
    }

    for amps in [0.0, 5.0, -5.0, f32::MAX, f32::MIN] {
        let raw = MotorCurrent::new(Current::from_amps(amps));
        let finite = FiniteCurrent::try_new(raw).expect("finite current");
        assert_eq!(finite.get(), raw);
    }

    let firmware = FirmwareTest::new();
    let mut idle_nan_tone = MotorControl {
        tone: ToneState::Continuous {
            wave: ToneWave {
                half_period: NonZeroU16::MIN,
                remaining: NonZeroU16::MIN,
                high: false,
                intensity: MotorCurrent::new(Current::from_amps(f32::NAN)),
            },
        },
        ..MotorControl::default()
    };
    assert!(!idle_nan_tone.apply_command(
        firmware.motor(),
        MotorCommand::IdleBrake(BrakeCurrent::new(Current::from_amps(50.0))),
        ParkingBrakeMode::ALWAYS,
        Rpm::ZERO,
        SystemInstant::from_ticks(0),
    ));
    assert_eq!(firmware.reset_timeout_count(), 1);
    assert_eq!(firmware.current_command_count(), 1);
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 0.0);
    assert_eq!(firmware.duty_command_count(), 0);
    assert_eq!(firmware.brake_current_command_count(), 0);
}
