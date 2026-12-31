use super::*;
use vescpkg_rs::leds::dma::{ONE_PULSE, RESET_PULSE, ZERO_PULSE, encode_byte};

const fn snapshot() -> StatusLedSnapshot {
    StatusLedSnapshot::from_activity(
        LedActivity::Disarmed {
            footpads: FootpadState::None,
        },
        false,
        Ratio::from_ratio_const(0.5),
    )
}

const fn status(activity: LedActivity, fault: bool, battery: Ratio) -> StatusLedSnapshot {
    StatusLedSnapshot::from_activity(activity, fault, battery)
}

#[test]
fn footpad_state_uses_refloat_strict_two_volt_threshold_and_bit_values() {
    use vescpkg_rs::Voltage;

    assert_eq!(
        FootpadState::from_adc([Voltage::from_volts(2.0); 2]),
        FootpadState::None
    );
    assert_eq!(
        FootpadState::from_adc([Voltage::from_volts(2.01), Voltage::ZERO]),
        FootpadState::Left
    );
    assert_eq!(
        FootpadState::from_adc([Voltage::ZERO, Voltage::from_volts(2.01)]),
        FootpadState::Right
    );
    assert_eq!(
        FootpadState::from_adc([Voltage::from_volts(2.01); 2]),
        FootpadState::Both
    );
    assert_eq!(FootpadState::None.bits(), 0);
    assert_eq!(FootpadState::Left.bits(), 1);
    assert_eq!(FootpadState::Right.bits(), 2);
    assert_eq!(FootpadState::Both.bits(), 3);
}

#[test]
fn pad_overlay_blends_by_the_stronger_sensor_and_uses_saved_lights_on_brightness() {
    assert_eq!(STATUS_BRIGHTNESS_PERCENT, 20);
    assert_eq!(
        Color::rgb(100, 50, 0).blend(Color::rgb(0, 100, 200), 128),
        Color::rgb(50, 75, 100)
    );

    let mut pixels = [[0; 3]; LED_COUNT];
    encode_status_bar_with_levels(
        status(
            LedActivity::ArmedIdle {
                footpads: FootpadState::Left,
            },
            false,
            Ratio::from_ratio_const(0.5),
        ),
        (0.5, 0.0),
        &mut pixels,
    );
    // The inactive side blends toward black; the active side blends toward its
    // 20%-brightness blue sensor color, with the inner pixel at 60% intensity.
    assert_eq!(pixels[0], [0, 10, 13]);
    assert_eq!(pixels[4], [0, 95, 8]);
    assert_eq!(pixels[9], [0, 0, 0]);
}

#[test]
fn footpad_fades_use_elapsed_time_and_warnings_faults_and_disarm_suppress_overlay() {
    use vescpkg_rs::SystemInstant;

    let left = LedActivity::ArmedIdle {
        footpads: FootpadState::Both,
    };
    let mut fade = FootpadFade::default();
    fade.update(
        status(left, false, Ratio::ZERO),
        SystemInstant::from_ticks(0),
    );
    fade.update(
        status(left, false, Ratio::ZERO),
        SystemInstant::from_ticks(1_000),
    );
    assert_eq!(fade.levels(), (1.0, 1.0));

    fade.update(
        status(
            LedActivity::ArmedIdle {
                footpads: FootpadState::Left,
            },
            false,
            Ratio::ZERO,
        ),
        SystemInstant::from_ticks(1_100),
    );
    assert!((fade.right - 0.9).abs() < 0.001);

    let mut pixels = [[0; 3]; LED_COUNT];
    let warning = status(
        LedActivity::Driving {
            ride_mode: true,
            warning: true,
            footpads: FootpadState::Both,
        },
        false,
        Ratio::ZERO,
    );
    encode_status_bar_with_levels(warning, fade.levels(), &mut pixels);
    assert_eq!(pixels, [[255, 72, 0]; LED_COUNT]);
    encode_status_bar_with_levels(StatusLedSnapshot::Fault, fade.levels(), &mut pixels);
    assert_eq!(pixels, [[255, 0, 0]; LED_COUNT]);

    fade.update(
        status(
            LedActivity::Disarmed {
                footpads: FootpadState::Both,
            },
            false,
            Ratio::ZERO,
        ),
        SystemInstant::from_ticks(1_200),
    );
    assert_eq!(fade.levels(), (1.0, 1.0));
    fade.update(StatusLedSnapshot::Fault, SystemInstant::from_ticks(1_300));
    assert_eq!(fade.levels(), (0.0, 0.0));
}

#[test]
fn disarmed_pads_indicate_pressure_without_motor_engagement() {
    let mut pixels = [[0; 3]; LED_COUNT];
    for (footpads, expected_left, expected_right) in [
        (FootpadState::None, false, false),
        (FootpadState::Left, true, false),
        (FootpadState::Right, false, true),
        (FootpadState::Both, true, true),
    ] {
        encode_status_bar(
            status(LedActivity::Disarmed { footpads }, false, Ratio::ZERO),
            &mut pixels,
        );
        assert_eq!(pixels[0] == [0, 38, 51], expected_left);
        assert_eq!(pixels[9] == [0, 38, 51], expected_right);
    }
}

#[test]
fn status_colors_cover_priority_and_modes() {
    let mut pixels = [[0; 3]; LED_COUNT];
    encode_status_bar(StatusLedSnapshot::Fault, &mut pixels);
    assert_eq!(pixels, [[255, 0, 0]; LED_COUNT]);

    encode_status_bar(
        status(
            LedActivity::Driving {
                ride_mode: false,
                warning: true,
                footpads: FootpadState::Both,
            },
            false,
            Ratio::ZERO,
        ),
        &mut pixels,
    );
    assert_eq!(pixels, [[255, 72, 0]; LED_COUNT]);

    encode_status_bar(
        status(
            LedActivity::Disarmed {
                footpads: FootpadState::None,
            },
            false,
            Ratio::from_ratio_const(0.3),
        ),
        &mut pixels,
    );
    assert_eq!(pixels[0], [55, 37, 0]);
    assert_eq!(pixels[3], [55, 37, 0]);
    assert_eq!(pixels[4], OFF);

    encode_status_bar(
        status(
            LedActivity::ArmedIdle {
                footpads: FootpadState::Left,
            },
            false,
            Ratio::from_ratio_const(0.5),
        ),
        &mut pixels,
    );
    assert_eq!(pixels[..4], [[0, 38, 51]; 4]);
    assert_eq!(pixels[4], [0, 23, 31]);
    encode_status_bar(
        status(
            LedActivity::ArmedIdle {
                footpads: FootpadState::Right,
            },
            false,
            Ratio::from_ratio_const(0.5),
        ),
        &mut pixels,
    );
    assert_eq!(pixels[5], [0, 23, 31]);
    assert_eq!(pixels[6..], [[0, 38, 51]; 4]);
    encode_status_bar(
        status(
            LedActivity::ArmedIdle {
                footpads: FootpadState::Both,
            },
            false,
            Ratio::from_ratio_const(0.5),
        ),
        &mut pixels,
    );
    assert_eq!(&pixels[..4], &[[0, 38, 51]; 4]);
    assert_eq!(pixels[4..6], [[0, 23, 31]; 2]);
    assert_eq!(&pixels[6..], &[[0, 38, 51]; 4]);
    encode_status_bar(
        status(
            LedActivity::ArmedIdle {
                footpads: FootpadState::None,
            },
            false,
            Ratio::ZERO,
        ),
        &mut pixels,
    );
    assert_eq!(pixels, [OFF; LED_COUNT]);

    encode_status_bar(
        status(
            LedActivity::Driving {
                ride_mode: false,
                warning: false,
                footpads: FootpadState::None,
            },
            false,
            Ratio::ZERO,
        ),
        &mut pixels,
    );
    assert!(
        pixels
            .iter()
            .all(|pixel| pixel[0] <= 89 && pixel[1] <= 89 && pixel[2] <= 89)
    );
    assert_eq!(pixels, [[48, 80, 64]; LED_COUNT]);
}

#[test]
fn pulse_encoding_uses_expected_length_and_timings() {
    let fw = vescpkg_rs::testing::FirmwareTest::new();
    let dma = vescpkg_rs::leds::DmaBuffer::<STATUS_LED_DMA_PULSES>::new();
    let mut leds = StatusLeds::new();
    assert_eq!(dma.capacity(), LED_COUNT * 24 + 1);
    assert!(leds.open(*fw.firmware(), OutputPin::B6, Some(&dma)));
    #[cfg(not(feature = "alloc"))]
    assert!(dma.is_claimed());
    let opened_at = leds.last_paint.expect("open records initial paint time");
    let ready = vescpkg_rs::SystemInstant::from_ticks(opened_at.as_ticks().wrapping_add(200));
    assert!(leds.paint(StatusLedSnapshot::Fault, ready));

    let pulses = leds.strip.as_ref().expect("strip open").pulses_for_test();
    assert_eq!(pulses.len(), LED_COUNT * 24 + 1);
    assert_eq!(ZERO_PULSE, 31);
    assert_eq!(ONE_PULSE, 72);
    const { assert!(ONE_PULSE > ZERO_PULSE * 2) };
    assert_eq!(&pulses[..8], &encode_byte(0)); // first GRB channel is green
    assert_eq!(&pulses[8..16], &encode_byte(255)); // red
    assert_eq!(&pulses[16..24], &encode_byte(0)); // blue
    assert_eq!(pulses[LED_COUNT * 24], RESET_PULSE);
    assert!(leds.close());
    assert!(!dma.is_claimed());
}

#[test]
#[cfg(not(feature = "alloc"))]
fn failed_teardown_keeps_fixed_dma_storage_claimed_until_retry_succeeds() {
    let fw = vescpkg_rs::testing::FirmwareTest::new();
    let dma = vescpkg_rs::leds::DmaBuffer::<STATUS_LED_DMA_PULSES>::new();
    let mut leds = StatusLeds::new();
    assert!(leds.open(*fw.firmware(), OutputPin::B6, Some(&dma)));
    #[cfg(not(feature = "alloc"))]
    assert!(dma.is_claimed());
    vescpkg_rs::stm32::ws2812::set_host_fail_teardown(true);
    assert!(!leds.close());
    assert!(dma.is_claimed());
    vescpkg_rs::stm32::ws2812::set_host_fail_teardown(false);
    assert!(leds.close());
    assert!(!dma.is_claimed());
}

#[test]
fn starts_closed_and_paint_is_a_noop() {
    let mut leds = StatusLeds::new();
    assert!(leds.strip.is_none());
    assert!(!leds.paint(snapshot(), vescpkg_rs::SystemInstant::from_ticks(0)));
    assert!(leds.close());
    assert!(leds.strip.is_none());
}

#[test]
fn driving_ride_mode_keeps_its_existing_color() {
    let mut pixels = [[0; 3]; LED_COUNT];
    encode_status_bar(
        status(
            LedActivity::Driving {
                ride_mode: true,
                warning: false,
                footpads: FootpadState::None,
            },
            false,
            Ratio::ZERO,
        ),
        &mut pixels,
    );
    assert_eq!(pixels, [[42, 89, 65]; LED_COUNT]);
}

#[test]
fn ride_pad_sensors_light_their_own_blue_half_without_hiding_warnings() {
    let mut pixels = [[0; 3]; LED_COUNT];
    let driving = |pad_left, pad_right, warning| {
        status(
            LedActivity::Driving {
                ride_mode: true,
                warning,
                footpads: match (pad_left, pad_right) {
                    (false, false) => FootpadState::None,
                    (true, false) => FootpadState::Left,
                    (false, true) => FootpadState::Right,
                    (true, true) => FootpadState::Both,
                },
            },
            false,
            Ratio::ZERO,
        )
    };

    encode_status_bar(driving(true, false, false), &mut pixels);
    assert_eq!(pixels[..4], [[0, 38, 51]; 4]);
    assert_eq!(pixels[4], [0, 23, 31]);
    assert_eq!(pixels[5..], [OFF; 5]);

    encode_status_bar(driving(false, true, true), &mut pixels);
    assert_eq!(pixels, [[255, 72, 0]; LED_COUNT]);

    encode_status_bar(driving(true, true, true), &mut pixels);
    assert_eq!(pixels, [[255, 72, 0]; LED_COUNT]);

    encode_status_bar(driving(true, true, false), &mut pixels);
    assert_eq!(pixels, [[42, 89, 65]; LED_COUNT]);
    encode_status_bar(driving(false, false, false), &mut pixels);
    assert_eq!(pixels, [[42, 89, 65]; LED_COUNT]);

    encode_status_bar(StatusLedSnapshot::Fault, &mut pixels);
    assert_eq!(pixels, [[255, 0, 0]; LED_COUNT]);
}

#[test]
fn paint_waits_for_min_interval_after_open_and_previous_paint() {
    let fw = vescpkg_rs::testing::FirmwareTest::new();
    let dma = vescpkg_rs::leds::DmaBuffer::<STATUS_LED_DMA_PULSES>::new();
    let mut leds = StatusLeds::new();
    assert!(leds.open(*fw.firmware(), OutputPin::B6, Some(&dma)));
    let opened_at = leds.last_paint.expect("open records initial paint time");

    // Within 20 ms of open, paint skips DMA so the initial off frame finishes.
    let too_soon = vescpkg_rs::SystemInstant::from_ticks(opened_at.as_ticks().wrapping_add(50));
    assert!(leds.paint(StatusLedSnapshot::Fault, too_soon));
    assert_eq!(leds.last_paint, Some(opened_at));

    // At 20 ms (200 ticks @ 10 kHz), paint runs and advances last_paint.
    let ready = vescpkg_rs::SystemInstant::from_ticks(opened_at.as_ticks().wrapping_add(200));
    assert!(leds.paint(StatusLedSnapshot::Fault, ready));
    assert_eq!(leds.last_paint, Some(ready));
    assert!(leds.close());
}
