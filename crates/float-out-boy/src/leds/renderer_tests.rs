use super::{FloatOutBoyLedColor, FloatOutBoyLedColorOrder, FloatOutBoyLedStripFrame};
use vescpkg_rs::{Ratio, VescSeconds};

const fn rgba(pixel: u32) -> [u8; 4] {
    let [w, r, g, b] = pixel.to_be_bytes();
    [r, g, b, w]
}

const fn from_rgba(channels: [u8; 4]) -> u32 {
    u32::from_be_bytes([channels[3], channels[0], channels[1], channels[2]])
}

fn bar_solid(color: FloatOutBoyLedColor) -> super::FloatOutBoyLedBarConfig {
    super::FloatOutBoyLedBarConfig {
        primary_color: color,
        ..Default::default()
    }
}

fn strip_first(count: u8) -> super::FloatOutBoyLedStripConfig {
    crate::package::test_support::strip_of(super::FloatOutBoyLedStripOrder::First, count)
}

fn set_logical_pixel(frame: &mut FloatOutBoyLedStripFrame, index: usize, pixel: u32) -> bool {
    if index >= frame.len() {
        return false;
    }
    let Some(target) = frame.pixels.get_mut(index) else {
        return false;
    };
    *target = pixel;
    true
}

fn white_led_config(idle_timeout_seconds: u16) -> super::FloatOutBoyLedsConfig {
    let bar = bar_solid(FloatOutBoyLedColor::WhiteRgb);
    let status = super::FloatOutBoyStatusBarConfig {
        idle_timeout: idle_timeout_seconds,
        brightness_headlights_off: super::FadeUnit::from_bps(5_000),
        ..Default::default()
    };
    super::FloatOutBoyLedsConfig {
        on: true,
        headlights: bar,
        taillights: bar,
        front: bar,
        rear: bar,
        status,
        status_idle: bar,
        ..Default::default()
    }
}

fn ride_only(ride: super::FloatOutBoyLedUpdate) -> super::FloatOutBoyLedUpdate {
    super::FloatOutBoyLedUpdate {
        moving: true,
        ..ride
    }
}

fn hardware_with_strip_counts(
    status_count: u8,
    front_count: u8,
    rear_count: u8,
) -> crate::leds::FloatOutBoyHardwareLedsConfig {
    crate::leds::FloatOutBoyHardwareLedsConfig {
        mode: crate::leds::FloatOutBoyLedMode::Internal,
        status: strip_first(status_count),
        front: strip_first(front_count),
        rear: strip_first(rear_count),
        ..Default::default()
    }
}

fn renderer_with_strip_count(
    config: super::FloatOutBoyLedsConfig,
    status_count: u8,
    front_count: u8,
    rear_count: u8,
) -> super::FloatOutBoyLedRenderer {
    let hardware = hardware_with_strip_counts(status_count, front_count, rear_count);
    super::FloatOutBoyLedRenderer::new(hardware, config, 0.0)
}

fn secs(seconds: f32) -> VescSeconds {
    VescSeconds::from_seconds(seconds)
}

fn headlights_snapshot(renderer: &super::FloatOutBoyLedRenderer) -> (f32, bool, bool) {
    let transitioning = renderer.headlights_time.is_some();
    (
        renderer.headlights_split,
        renderer.headlights_on && !transitioning,
        transitioning,
    )
}

#[test]
fn hue_pixels_match_vesc_leds_hsv_for_every_byte() {
    for hue in 0_u8..=u8::MAX {
        let expected = vescpkg_rs::leds::Color::from_hsv(hue, u8::MAX).to_wwrrggbb();
        assert_eq!(super::refloat_hue_to_pixel(hue), expected, "hue={hue}");
    }
}

#[test]
fn named_led_colors_match_refloat_1_2_1_rgba_channels() {
    let cases = [
        (FloatOutBoyLedColor::Black, [0x00, 0x00, 0x00, 0x00]),
        (FloatOutBoyLedColor::WhiteFull, [0xff, 0xff, 0xff, 0xff]),
        (FloatOutBoyLedColor::WhiteRgb, [0xff, 0xff, 0xff, 0x00]),
        (FloatOutBoyLedColor::WhiteSingle, [0x00, 0x00, 0x00, 0xff]),
        (FloatOutBoyLedColor::Red, [0xff, 0x00, 0x00, 0x00]),
        (FloatOutBoyLedColor::Ferrari, [0xff, 0x38, 0x00, 0x00]),
        (FloatOutBoyLedColor::Flame, [0xff, 0x50, 0x00, 0x00]),
        (FloatOutBoyLedColor::Coral, [0xff, 0x60, 0x40, 0x00]),
        (FloatOutBoyLedColor::Sunset, [0xff, 0x78, 0x30, 0x00]),
        (FloatOutBoyLedColor::Sunrise, [0xff, 0x90, 0x40, 0x00]),
        (FloatOutBoyLedColor::Gold, [0xff, 0x80, 0x20, 0x00]),
        (FloatOutBoyLedColor::Orange, [0xff, 0x78, 0x00, 0x00]),
        (FloatOutBoyLedColor::Yellow, [0xff, 0xa0, 0x00, 0x00]),
        (FloatOutBoyLedColor::Banana, [0xff, 0xb0, 0x40, 0x00]),
        (FloatOutBoyLedColor::Lime, [0xff, 0xff, 0x00, 0x00]),
        (FloatOutBoyLedColor::Acid, [0xa0, 0xff, 0x00, 0x00]),
        (FloatOutBoyLedColor::Sage, [0xa0, 0xff, 0x50, 0x00]),
        (FloatOutBoyLedColor::Green, [0x00, 0xff, 0x00, 0x00]),
        (FloatOutBoyLedColor::Mint, [0x00, 0xff, 0x50, 0x00]),
        (FloatOutBoyLedColor::Tiffany, [0x00, 0xff, 0xc0, 0x00]),
        (FloatOutBoyLedColor::Cyan, [0x00, 0xff, 0xff, 0x00]),
        (FloatOutBoyLedColor::Steel, [0x90, 0xc0, 0xff, 0x00]),
        (FloatOutBoyLedColor::Sky, [0x70, 0xd0, 0xff, 0x00]),
        (FloatOutBoyLedColor::Azure, [0x00, 0xa0, 0xff, 0x00]),
        (FloatOutBoyLedColor::Sapphire, [0x00, 0x70, 0xff, 0x00]),
        (FloatOutBoyLedColor::Blue, [0x00, 0x00, 0xff, 0x00]),
        (FloatOutBoyLedColor::Violet, [0x80, 0x00, 0xff, 0x00]),
        (FloatOutBoyLedColor::Amethyst, [0xa0, 0x60, 0xff, 0x00]),
        (FloatOutBoyLedColor::Magenta, [0xff, 0x00, 0xff, 0x00]),
        (FloatOutBoyLedColor::Pink, [0xff, 0x00, 0xc0, 0x00]),
        (FloatOutBoyLedColor::Fuchsia, [0xff, 0x00, 0x70, 0x00]),
        (FloatOutBoyLedColor::Lavender, [0xff, 0x70, 0xa0, 0x00]),
    ];

    for (color, channels) in cases {
        assert_eq!(rgba(super::color_pixel(color)), channels);
    }
}

#[test]
fn led_config_enum_ids_match_refloat_1_2_1_settings() {
    assert_eq!(
        [
            super::FloatOutBoyLedPin::B6.id(),
            super::FloatOutBoyLedPin::B7.id(),
            super::FloatOutBoyLedPin::C9.id(),
        ],
        [0, 1, 2]
    );
    assert_eq!(
        [
            super::FloatOutBoyLedPinConfig::PullupTo5v.id(),
            super::FloatOutBoyLedPinConfig::NoPullup.id(),
        ],
        [0, 1]
    );
    assert_eq!(
        [
            FloatOutBoyLedColorOrder::Grb.id(),
            FloatOutBoyLedColorOrder::Grbw.id(),
            FloatOutBoyLedColorOrder::Rgb.id(),
            FloatOutBoyLedColorOrder::Wrgb.id(),
        ],
        [0, 1, 2, 3]
    );
    assert_eq!(
        [
            super::FloatOutBoyLedAnimationMode::Solid.id(),
            super::FloatOutBoyLedAnimationMode::Fade.id(),
            super::FloatOutBoyLedAnimationMode::Pulse.id(),
            super::FloatOutBoyLedAnimationMode::Strobe.id(),
            super::FloatOutBoyLedAnimationMode::KnightRider.id(),
            super::FloatOutBoyLedAnimationMode::Felony.id(),
            super::FloatOutBoyLedAnimationMode::RainbowCycle.id(),
            super::FloatOutBoyLedAnimationMode::RainbowFade.id(),
            super::FloatOutBoyLedAnimationMode::RainbowRoll.id(),
        ],
        [0, 1, 2, 3, 4, 5, 6, 7, 8]
    );
    assert_eq!(
        [
            super::FloatOutBoyLedTransition::Fade.id(),
            super::FloatOutBoyLedTransition::FadeOutIn.id(),
            super::FloatOutBoyLedTransition::Cipher.id(),
            super::FloatOutBoyLedTransition::MonoCipher.id(),
        ],
        [0, 1, 2, 3]
    );
    assert_eq!(
        [
            super::FloatOutBoyLedStripOrder::None.id(),
            super::FloatOutBoyLedStripOrder::First.id(),
            super::FloatOutBoyLedStripOrder::Second.id(),
            super::FloatOutBoyLedStripOrder::Third.id(),
        ],
        [0, 1, 2, 3]
    );

    let colors = [
        FloatOutBoyLedColor::Black,
        FloatOutBoyLedColor::WhiteFull,
        FloatOutBoyLedColor::WhiteRgb,
        FloatOutBoyLedColor::WhiteSingle,
        FloatOutBoyLedColor::Red,
        FloatOutBoyLedColor::Ferrari,
        FloatOutBoyLedColor::Flame,
        FloatOutBoyLedColor::Coral,
        FloatOutBoyLedColor::Sunset,
        FloatOutBoyLedColor::Sunrise,
        FloatOutBoyLedColor::Gold,
        FloatOutBoyLedColor::Orange,
        FloatOutBoyLedColor::Yellow,
        FloatOutBoyLedColor::Banana,
        FloatOutBoyLedColor::Lime,
        FloatOutBoyLedColor::Acid,
        FloatOutBoyLedColor::Sage,
        FloatOutBoyLedColor::Green,
        FloatOutBoyLedColor::Mint,
        FloatOutBoyLedColor::Tiffany,
        FloatOutBoyLedColor::Cyan,
        FloatOutBoyLedColor::Steel,
        FloatOutBoyLedColor::Sky,
        FloatOutBoyLedColor::Azure,
        FloatOutBoyLedColor::Sapphire,
        FloatOutBoyLedColor::Blue,
        FloatOutBoyLedColor::Violet,
        FloatOutBoyLedColor::Amethyst,
        FloatOutBoyLedColor::Magenta,
        FloatOutBoyLedColor::Pink,
        FloatOutBoyLedColor::Fuchsia,
        FloatOutBoyLedColor::Lavender,
    ];
    for (expected, color) in (0_u8..).zip(colors) {
        assert_eq!(color.id(), expected, "wrong ID for {color:?}");
    }
}

fn physical_channels(pixel: u32, order: FloatOutBoyLedColorOrder) -> std::vec::Vec<u8> {
    let [white, red, green, blue] = pixel.to_be_bytes().map(|c| vesc_math::scale_u8(c, c));
    match order {
        FloatOutBoyLedColorOrder::Grb => std::vec![green, red, blue],
        FloatOutBoyLedColorOrder::Grbw => std::vec![green, red, blue, white],
        FloatOutBoyLedColorOrder::Rgb => std::vec![red, green, blue],
        FloatOutBoyLedColorOrder::Wrgb => std::vec![white, red, green, blue],
    }
}

fn blend_colors(first: u32, second: u32, blend: f32) -> u32 {
    if blend.is_nan() {
        return 0;
    }
    super::blend_pixel_q8(
        first,
        second,
        super::Q8_ONE,
        super::strip_frame::ratio_f32_to_q8(blend),
    )
}

#[test]
fn physical_channels_apply_refloat_gamma_and_color_order() {
    let pixel = from_rgba([16, 64, 128, 255]);

    assert_eq!(
        physical_channels(pixel, FloatOutBoyLedColorOrder::Grb),
        [16, 1, 64]
    );
    assert_eq!(
        physical_channels(pixel, FloatOutBoyLedColorOrder::Grbw),
        [16, 1, 64, 255]
    );
    assert_eq!(
        physical_channels(pixel, FloatOutBoyLedColorOrder::Rgb),
        [1, 16, 64]
    );
    assert_eq!(
        physical_channels(pixel, FloatOutBoyLedColorOrder::Wrgb),
        [255, 1, 16, 64]
    );
}

#[test]
fn physical_channels_match_exact_square_gamma_for_every_input() {
    for channel in 0_u8..=u8::MAX {
        let pixel = from_rgba([channel; 4]);
        let widened = u16::from(channel);
        let expected = widened
            .checked_mul(widened)
            .and_then(|square| square.checked_add(127))
            .and_then(|value| u8::try_from(value / 255).ok())
            .expect("gamma stays in u8");

        assert_eq!(
            physical_channels(pixel, FloatOutBoyLedColorOrder::Wrgb),
            [expected; 4]
        );
    }
}

#[test]
fn pixel_blend_matches_refloat_channel_math_for_every_byte_pair() {
    let expected_channel = |first: u8, second: u8, blend: f32| {
        if blend <= 0.0 {
            first
        } else if blend >= 1.0 {
            second
        } else {
            crate::protocol::saturating_trunc_f32_to_u8(
                f32::from(first) * (1.0 - blend) + f32::from(second) * blend,
            )
        }
    };
    // Pack 4 consecutive `second` values into the 4 independent pixel lanes so every
    // `(first, second, blend)` combination (256 * 256 * 10 = 655,360) is checked in 1/4 the calls.
    // Dyadic fractions (`0`, `0.25`, `0.5`, `0.75`, `1.0`) and out-of-range/NaN inputs match
    // Refloat float truncation bit-for-bit; non-dyadic fractions stay within 1 LSB (Q0.8).
    for (blend, max_diff) in [
        (f32::NAN, 0_u8),
        (-1.0, 0),
        (0.0, 0),
        (0.1, 1),
        (0.25, 0),
        (0.5, 0),
        (0.75, 0),
        (0.999, 1),
        (1.0, 0),
        (2.0, 0),
    ] {
        for first in 0_u8..=u8::MAX {
            let first_px = from_rgba([first; 4]);
            for base in (0_u8..=u8::MAX).step_by(4) {
                let second_channels = [base, base + 1, base + 2, base + 3];
                let expected = second_channels.map(|second| expected_channel(first, second, blend));
                let actual = rgba(blend_colors(first_px, from_rgba(second_channels), blend));
                for (a, e) in actual.into_iter().zip(expected) {
                    assert!(
                        a.abs_diff(e) <= max_diff,
                        "first={first}, second={second_channels:?}, blend={blend}: actual={actual:?}, expected={expected:?}",
                    );
                }
            }
        }
    }
}

#[test]
fn strip_frame_reset_clears_the_new_active_prefix() {
    let mut frame = FloatOutBoyLedStripFrame::new(4);
    frame.pixels_mut().fill(0x00ff_ffff);
    frame.reset(2);
    assert_eq!(frame.pixels(), &[0, 0]);

    frame.pixels_mut().fill(0x00ff_ffff);
    frame.reset(4);
    assert_eq!(frame.pixels(), &[0; 4]);
}

#[test]
fn strip_frame_maps_logical_pixels_to_checked_physical_order() {
    let mut frame = FloatOutBoyLedStripFrame::new(3);
    let red = super::color_pixel(FloatOutBoyLedColor::Red);
    let blue = super::color_pixel(FloatOutBoyLedColor::Blue);

    assert!(set_logical_pixel(&mut frame, 0, red));
    assert!(set_logical_pixel(&mut frame, 2, blue));
    assert!(!set_logical_pixel(&mut frame, 3, red));
    assert!(frame.physical_pixels(5, true).eq([blue, 0, red, 0, 0]));
    assert!(frame.physical_pixels(2, true).eq([blue, 0]));
    assert!(frame.physical_pixels(5, false).eq([red, 0, blue, 0, 0]));
    assert_eq!(frame.physical_pixel(0, true), blue);
    assert_eq!(frame.physical_pixel(1, true), 0);
    assert_eq!(frame.physical_pixel(2, true), red);
    assert_eq!(frame.physical_pixel(3, true), 0);
    assert_eq!(frame.physical_pixel(0, false), red);
    assert_eq!(frame.physical_pixel(2, false), blue);
    assert_eq!(frame.pixels(), &[red, 0, blue]);
}

#[test]
fn solid_bar_applies_brightness_on_off_fade_and_blend_like_refloat() {
    let mut frame = FloatOutBoyLedStripFrame::new(2);
    let blue = super::color_pixel(FloatOutBoyLedColor::Blue);
    assert!(set_logical_pixel(&mut frame, 0, blue));
    assert!(set_logical_pixel(&mut frame, 1, blue));
    let bar = super::FloatOutBoyLedBarConfig {
        brightness: super::FadeUnit::from_bps(5_000),
        primary_color: FloatOutBoyLedColor::Red,
        ..Default::default()
    };

    frame.render_target_q8(
        super::color_pixel(bar.primary_color),
        super::mul_q8(bar.brightness.to_q8(), 128),
        128,
    );

    let expected = from_rgba([32, 0, 127, 0]);
    assert_eq!(frame.physical_pixel(0, false), expected);
    assert_eq!(frame.physical_pixel(1, false), expected);
}

#[test]
fn fade_and_strobe_match_refloat_time_boundaries() {
    let fade = super::FloatOutBoyLedBarConfig {
        primary_color: FloatOutBoyLedColor::Red,
        secondary_color: FloatOutBoyLedColor::Blue,
        animation_mode: super::FloatOutBoyLedAnimationMode::Fade,
        ..Default::default()
    };
    let strobe = super::FloatOutBoyLedBarConfig {
        animation_mode: super::FloatOutBoyLedAnimationMode::Strobe,
        ..fade
    };

    let mut frame = FloatOutBoyLedStripFrame::new(1);
    frame.render_bar_q8(&fade, super::Q8_ONE, 0.0);
    assert_eq!(
        frame.physical_pixel(0, false),
        super::color_pixel(FloatOutBoyLedColor::Blue)
    );
    frame.render_bar_q8(&fade, super::Q8_ONE, 0.5);
    assert_eq!(frame.physical_pixel(0, false), from_rgba([127, 0, 127, 0]));
    frame.render_bar_q8(&fade, super::Q8_ONE, 1.0);
    assert_eq!(
        frame.physical_pixel(0, false),
        super::color_pixel(FloatOutBoyLedColor::Red)
    );

    frame.render_bar_q8(&strobe, super::Q8_ONE, 0.999);
    assert_eq!(
        frame.physical_pixel(0, false),
        super::color_pixel(FloatOutBoyLedColor::Red)
    );
    frame.render_bar_q8(&strobe, super::Q8_ONE, 1.0);
    assert_eq!(
        frame.physical_pixel(0, false),
        super::color_pixel(FloatOutBoyLedColor::Blue)
    );
    frame.render_bar_q8(&strobe, super::Q8_ONE, 2.0);
    assert_eq!(
        frame.physical_pixel(0, false),
        super::color_pixel(FloatOutBoyLedColor::Red)
    );
}

#[test]
fn felony_preserves_odd_center_blackout_across_all_three_phases() {
    let bar = super::FloatOutBoyLedBarConfig {
        primary_color: FloatOutBoyLedColor::Red,
        secondary_color: FloatOutBoyLedColor::Blue,
        animation_mode: super::FloatOutBoyLedAnimationMode::Felony,
        ..Default::default()
    };
    let red = super::color_pixel(FloatOutBoyLedColor::Red);
    let blue = super::color_pixel(FloatOutBoyLedColor::Blue);
    let mut frame = FloatOutBoyLedStripFrame::new(5);

    frame.render_bar_q8(&bar, super::Q8_ONE, 0.0);
    assert_eq!(frame.pixels(), &[red, red, 0, 0, 0]);
    frame.render_bar_q8(&bar, super::Q8_ONE, 0.051);
    assert_eq!(frame.pixels(), &[0, 0, 0, blue, blue]);
    frame.render_bar_q8(&bar, super::Q8_ONE, 0.101);
    assert_eq!(frame.pixels(), &[blue, blue, 0, red, red]);
}

#[test]
fn rainbow_modes_match_refloat_hue_steps_and_strip_offsets() {
    let bar = |mode| super::FloatOutBoyLedBarConfig {
        animation_mode: mode,
        ..Default::default()
    };
    let mut frame = FloatOutBoyLedStripFrame::new(4);

    frame.render_bar_q8(
        &bar(super::FloatOutBoyLedAnimationMode::RainbowCycle),
        super::Q8_ONE,
        0.9,
    );
    assert_eq!(
        frame.physical_pixel(0, false),
        super::refloat_hue_to_pixel(9 * 25)
    );

    frame.render_bar_q8(
        &bar(super::FloatOutBoyLedAnimationMode::RainbowFade),
        super::Q8_ONE,
        0.25,
    );
    assert_eq!(
        frame.physical_pixel(0, false),
        super::refloat_hue_to_pixel(64)
    );

    frame.render_bar_q8(
        &bar(super::FloatOutBoyLedAnimationMode::RainbowRoll),
        super::Q8_ONE,
        0.0,
    );
    assert_eq!(
        core::array::from_fn(|index| frame.physical_pixel(index, false)),
        [0, 63, 127, 191].map(super::refloat_hue_to_pixel)
    );
}

#[test]
fn pulse_and_knight_rider_match_refloat_spatial_frames() {
    let bar = |mode| super::FloatOutBoyLedBarConfig {
        primary_color: FloatOutBoyLedColor::Red,
        secondary_color: FloatOutBoyLedColor::Blue,
        animation_mode: mode,
        ..Default::default()
    };

    let mut pulse = FloatOutBoyLedStripFrame::new(5);
    pulse.render_bar_q8(
        &bar(super::FloatOutBoyLedAnimationMode::Pulse),
        super::Q8_ONE,
        0.5,
    );
    assert_eq!(
        core::array::from_fn(|index| rgba(pulse.physical_pixel(index, false))),
        [
            [0x25, 0, 0xd9, 0],
            [0xbf, 0, 0x3f, 0],
            [0xbf, 0, 0x3f, 0],
            [0xbf, 0, 0x3f, 0],
            [0x25, 0, 0xd9, 0],
        ]
    );

    let mut knight_rider = FloatOutBoyLedStripFrame::new(6);
    knight_rider.render_bar_q8(
        &bar(super::FloatOutBoyLedAnimationMode::KnightRider),
        super::Q8_ONE,
        1.5,
    );
    assert_eq!(
        core::array::from_fn(|index| rgba(knight_rider.physical_pixel(index, false))),
        [
            [0x13, 0, 0xeb, 0],
            [0x13, 0, 0xeb, 0],
            [0x1b, 0, 0xe3, 0],
            [0x70, 0, 0x8e, 0],
            [0xc5, 0, 0x39, 0],
            [0xe5, 0, 0x19, 0],
        ]
    );
}

#[test]
fn all_transition_modes_match_refloat_frames() {
    let bar = |brightness: f32, primary, secondary, mode| {
        let [b0, b1, ..] =
            crate::protocol::saturating_trunc_f32_to_u32(brightness * 10_000.0 + 0.5).to_le_bytes();
        super::FloatOutBoyLedBarConfig {
            brightness: super::FadeUnit::from_bps(u16::from_le_bytes([b0, b1])),
            primary_color: primary,
            secondary_color: secondary,
            animation_mode: mode,
            ..Default::default()
        }
    };
    let from = bar(
        0.5,
        FloatOutBoyLedColor::Red,
        FloatOutBoyLedColor::Blue,
        super::FloatOutBoyLedAnimationMode::Solid,
    );
    let to = bar(
        1.0,
        FloatOutBoyLedColor::Green,
        FloatOutBoyLedColor::Yellow,
        super::FloatOutBoyLedAnimationMode::Fade,
    );

    let cases = [
        (
            super::FloatOutBoyLedTransition::Fade,
            -0.5,
            7,
            [[0x87, 0x19, 0, 0]; 4],
        ),
        (
            super::FloatOutBoyLedTransition::FadeOutIn,
            0.5,
            7,
            [[0x5f, 0x3c, 0, 0]; 4],
        ),
        (
            super::FloatOutBoyLedTransition::Cipher,
            0.0,
            7,
            [
                [0x61, 0xa9, 0xbf, 0],
                [0, 0, 0, 0],
                [0x61, 0xa9, 0xbf, 0],
                [0x74, 0xa7, 0xbf, 0],
            ],
        ),
        (
            super::FloatOutBoyLedTransition::MonoCipher,
            0.0,
            7,
            [
                [0xbf, 0x3f, 0, 0],
                [0, 0, 0, 0],
                [0xbf, 0x3f, 0, 0],
                [0xbf, 0x4b, 0, 0],
            ],
        ),
    ];

    for (transition, progress, seed, expected) in cases {
        let mut frame = FloatOutBoyLedStripFrame::new(4);
        let cipher_map = super::build_cipher_map(seed, frame.len());
        frame.render_bar_q8(&from, from.brightness.to_q8(), 0.0);
        frame.render_transition_inner(
            transition,
            progress,
            &cipher_map,
            (from.primary_color, from.brightness.to_q8()),
            &to,
            super::Q8_ONE,
        );
        assert_eq!(
            core::array::from_fn(|index| rgba(frame.physical_pixel(index, false))),
            expected,
            "{transition:?}"
        );
    }
}

#[test]
fn footpad_and_status_progress_pixels_match_refloat() {
    let channels = |frame: &FloatOutBoyLedStripFrame| {
        core::array::from_fn(|index| rgba(frame.physical_pixel(index, false)))
    };

    let mut footpads = FloatOutBoyLedStripFrame::new(5);
    footpads
        .non_empty_strip()
        .expect("nonempty test strip")
        .render_footpads_q8(256, 128, false, 256, 256);
    assert_eq!(
        channels(&footpads),
        [
            [0, 0xc0, 0xff, 0],
            [0, 0xc0, 0xff, 0],
            [0, 0x73, 0x99, 0],
            [0, 0x60, 0x80, 0],
            [0, 0x60, 0x80, 0],
        ]
    );

    let mut battery = FloatOutBoyLedStripFrame::new(5);
    battery.render_status_progress(
        Ratio::from_ratio_const(0.45),
        super::COLOR_BATTERY,
        0,
        false,
        256,
        256,
    );
    assert_eq!(
        channels(&battery),
        [
            [0x90, 0x90, 0x90, 0],
            [0x90, 0x90, 0x90, 0],
            [0x19, 0x19, 0x19, 0],
            [0, 0, 0, 0],
            [0, 0, 0, 0],
        ]
    );

    let mut low_battery = FloatOutBoyLedStripFrame::new(5);
    low_battery
        .non_empty_strip()
        .expect("nonempty test strip")
        .render_battery_status(0.1, 0, false, 0.0, 256, 256);
    assert_eq!(
        channels(&low_battery),
        [
            [0x26, 0x0c, 0x08, 0],
            [0, 0, 0, 0],
            [0, 0, 0, 0],
            [0, 0, 0, 0],
            [0, 0, 0, 0],
        ]
    );

    let mut duty_reversed = FloatOutBoyLedStripFrame::new(5);
    let red_end_count = super::red_bar_count_u8(5, 4_000);
    duty_reversed.render_status_progress(
        Ratio::from_ratio_const(0.8),
        super::COLOR_DUTY,
        red_end_count,
        true,
        256,
        256,
    );
    assert_eq!(
        channels(&duty_reversed),
        [
            [0, 0, 0, 0],
            [0xff, 0x38, 0x28, 0],
            [0xff, 0xb0, 0x30, 0],
            [0xff, 0xb0, 0x30, 0],
            [0xff, 0xb0, 0x30, 0],
        ]
    );
}

#[test]
fn current_saturation_progress_pixels_match_refloat() {
    for (color, value, expected) in [
        (super::COLOR_MOTOR_CURRENT, 0.4, [0xff, 0x50, 0x90, 0]),
        (super::COLOR_BATTERY_CURRENT, 0.2, [0, 0xff, 0x80, 0]),
    ] {
        let mut frame = FloatOutBoyLedStripFrame::new(5);
        frame.render_status_progress(Ratio::from_ratio_const(value), color, 0, false, 256, 256);
        assert_eq!(rgba(frame.physical_pixel(0, false)), expected);
    }
}

#[test]
fn disabled_and_confirmation_pixels_match_refloat() {
    let channels = |frame: &FloatOutBoyLedStripFrame| {
        core::array::from_fn(|index| rgba(frame.physical_pixel(index, false)))
    };

    let mut disabled = FloatOutBoyLedStripFrame::new(5);
    disabled.render_disabled_q8(super::Q8_ONE, 1.0);
    assert_eq!(
        channels(&disabled),
        [
            [0x1d, 0, 0, 0],
            [0x3f, 0, 0, 0],
            [0x3f, 0, 0, 0],
            [0x3f, 0, 0, 0],
            [0x1d, 0, 0, 0],
        ]
    );

    let mut confirmation = FloatOutBoyLedStripFrame::new(5);
    confirmation
        .non_empty_strip()
        .expect("nonempty test strip")
        .render_confirmation_q8(super::Q8_ONE, 0.5);
    assert_eq!(
        channels(&confirmation),
        [
            [0, 0, 0, 0],
            [0x4e, 0x1f, 0x7d, 0],
            [0xa0, 0x40, 0xff, 0],
            [0x4e, 0x1f, 0x7d, 0],
            [0, 0, 0, 0],
        ]
    );
}

#[test]
fn front_rear_bar_selection_matches_refloat_direction_roles() {
    let config = super::FloatOutBoyLedsConfig {
        headlights: bar_solid(FloatOutBoyLedColor::WhiteRgb),
        taillights: bar_solid(FloatOutBoyLedColor::Red),
        front: bar_solid(FloatOutBoyLedColor::Blue),
        rear: bar_solid(FloatOutBoyLedColor::Green),
        ..Default::default()
    };

    for (headlights_on, direction_forward, expected) in [
        (
            false,
            true,
            (FloatOutBoyLedColor::Blue, FloatOutBoyLedColor::Green),
        ),
        (
            false,
            false,
            (FloatOutBoyLedColor::Blue, FloatOutBoyLedColor::Green),
        ),
        (
            true,
            true,
            (FloatOutBoyLedColor::WhiteRgb, FloatOutBoyLedColor::Red),
        ),
        (
            true,
            false,
            (FloatOutBoyLedColor::Red, FloatOutBoyLedColor::WhiteRgb),
        ),
    ] {
        let (front, rear) =
            super::select_front_rear_bars(&config, headlights_on, direction_forward);
        assert_eq!(
            (front.primary_color, rear.primary_color),
            expected,
            "headlights={headlights_on} forward={direction_forward}"
        );
    }
}

#[test]
fn front_rear_renderer_composes_headlight_and_direction_transitions() {
    let config = super::FloatOutBoyLedsConfig {
        on: true,
        headlights_on: true,
        headlights: bar_solid(FloatOutBoyLedColor::WhiteRgb),
        taillights: bar_solid(FloatOutBoyLedColor::Red),
        front: bar_solid(FloatOutBoyLedColor::Blue),
        rear: bar_solid(FloatOutBoyLedColor::Green),
        ..Default::default()
    };
    let input = |run_state, distance| super::FloatOutBoyLedUpdate {
        run_state,
        pitch_degrees: 1.0,
        distance,
        moving: true,
        ..Default::default()
    };
    let first = |frame: &FloatOutBoyLedStripFrame| rgba(frame.physical_pixel(0, false));

    let mut renderer = renderer_with_strip_count(config, 3, 3, 3);
    for tick in 1..=10 {
        renderer.update(
            &config,
            Some(&input(crate::FloatOutBoyRunState::Ready, 0.0)),
            secs(f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0),
        );
    }
    assert_eq!(first(renderer.front_frame()), [0, 0, 0xff, 0]);
    assert_eq!(first(renderer.rear_frame()), [0, 0xff, 0, 0]);

    renderer.update(
        &config,
        Some(&input(crate::FloatOutBoyRunState::Running, 0.0)),
        secs(11.0 / 30.0),
    );
    for tick in 12..=42 {
        renderer.update(
            &config,
            Some(&input(crate::FloatOutBoyRunState::Running, 0.0)),
            secs(f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0),
        );
    }
    assert_eq!(first(renderer.front_frame()), [0xff, 0xff, 0xff, 0]);
    assert_eq!(first(renderer.rear_frame()), [0xff, 0, 0, 0]);

    renderer.update(
        &config,
        Some(&input(crate::FloatOutBoyRunState::Running, -1.0)),
        secs(43.0 / 30.0),
    );
    assert_eq!(first(renderer.front_frame()), [0xff, 0, 0, 0]);
    assert_eq!(first(renderer.rear_frame()), [0xff, 0xff, 0xff, 0]);

    let mut cancelled = renderer_with_strip_count(config, 3, 3, 3);
    for tick in 1..=10 {
        cancelled.update(
            &config,
            Some(&input(crate::FloatOutBoyRunState::Ready, 0.0)),
            secs(f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0),
        );
    }
    cancelled.update(
        &config,
        Some(&input(crate::FloatOutBoyRunState::Running, 0.0)),
        secs(11.0 / 30.0),
    );
    cancelled.update(
        &config,
        Some(&input(crate::FloatOutBoyRunState::Running, 0.0)),
        secs(12.0 / 30.0),
    );
    cancelled.update(
        &config,
        Some(&input(crate::FloatOutBoyRunState::Ready, 0.0)),
        secs(13.0 / 30.0),
    );
    assert_eq!(first(cancelled.front_frame()), [0, 0, 0xff, 0]);
    assert_eq!(first(cancelled.rear_frame()), [0, 0xff, 0, 0]);
}

#[test]
fn cipher_map_is_cached_across_transition_frames_and_cleared_on_completion() {
    let config = super::FloatOutBoyLedsConfig {
        on: true,
        headlights_on: true,
        headlights_transition: super::FloatOutBoyLedTransition::Cipher,
        headlights: bar_solid(FloatOutBoyLedColor::WhiteRgb),
        taillights: bar_solid(FloatOutBoyLedColor::Red),
        front: bar_solid(FloatOutBoyLedColor::Blue),
        rear: bar_solid(FloatOutBoyLedColor::Green),
        ..Default::default()
    };
    let input = |run_state| {
        Some(super::FloatOutBoyLedUpdate {
            run_state,
            pitch_degrees: 1.0,
            moving: true,
            ..Default::default()
        })
    };
    let mut renderer = renderer_with_strip_count(config, 0, 6, 4);
    assert_eq!(renderer.cipher_seed, None);

    renderer.update(
        &config,
        input(crate::FloatOutBoyRunState::Ready).as_ref(),
        secs(7.0),
    );
    renderer.update(
        &config,
        input(crate::FloatOutBoyRunState::Running).as_ref(),
        secs(7.1),
    );
    assert_eq!(renderer.cipher_seed, Some(7));
    let expected_front = super::build_cipher_map(7, 6);
    let expected_rear = super::build_cipher_map(7, 4);
    assert_eq!(renderer.front_cipher_map, expected_front);
    assert_eq!(renderer.rear_cipher_map, expected_rear);

    renderer.update(
        &config,
        input(crate::FloatOutBoyRunState::Running).as_ref(),
        secs(7.4),
    );
    assert_eq!(renderer.cipher_seed, Some(7));
    assert_eq!(renderer.front_cipher_map, expected_front);

    renderer.update(
        &config,
        input(crate::FloatOutBoyRunState::Running).as_ref(),
        secs(8.5),
    );
    assert_eq!(renderer.cipher_seed, None);
}

fn strip_pixels(frame: &FloatOutBoyLedStripFrame) -> Vec<u32> {
    (0..frame.len())
        .map(|index| frame.physical_pixel(index, false))
        .collect()
}

fn cipher_transition_frames(
    renderer: &mut super::FloatOutBoyLedRenderer,
    config: &super::FloatOutBoyLedsConfig,
) -> Vec<(Vec<u32>, Vec<u32>)> {
    let input = |run_state| {
        Some(super::FloatOutBoyLedUpdate {
            run_state,
            pitch_degrees: 1.0,
            moving: true,
            ..Default::default()
        })
    };
    renderer.update(
        config,
        input(crate::FloatOutBoyRunState::Ready).as_ref(),
        secs(7.0),
    );
    (1_u16..=60)
        .map(|tick| {
            renderer.update(
                config,
                input(crate::FloatOutBoyRunState::Running).as_ref(),
                secs(7.0 + f32::from(tick) / 30.0),
            );
            (
                strip_pixels(renderer.front_frame()),
                strip_pixels(renderer.rear_frame()),
            )
        })
        .collect()
}

#[test]
fn equal_strip_lengths_render_rear_with_the_front_cipher_map() {
    let config = super::FloatOutBoyLedsConfig {
        on: true,
        headlights_on: true,
        headlights_transition: super::FloatOutBoyLedTransition::Cipher,
        headlights: bar_solid(FloatOutBoyLedColor::WhiteRgb),
        taillights: bar_solid(FloatOutBoyLedColor::WhiteRgb),
        front: bar_solid(FloatOutBoyLedColor::Blue),
        rear: bar_solid(FloatOutBoyLedColor::Blue),
        ..Default::default()
    };
    let mut renderer = renderer_with_strip_count(config, 0, 6, 6);

    let frames = cipher_transition_frames(&mut renderer, &config);

    assert!(
        frames
            .iter()
            .any(|(front, _)| front.iter().any(|&p| p != 0))
    );
    for (front, rear) in &frames {
        assert_eq!(front, rear);
    }
}

#[test]
fn reset_rebuilds_cipher_and_strip_state_like_a_fresh_renderer() {
    let config = super::FloatOutBoyLedsConfig {
        on: true,
        headlights_on: true,
        headlights_transition: super::FloatOutBoyLedTransition::Cipher,
        headlights: bar_solid(FloatOutBoyLedColor::WhiteRgb),
        taillights: bar_solid(FloatOutBoyLedColor::Red),
        front: bar_solid(FloatOutBoyLedColor::Blue),
        rear: bar_solid(FloatOutBoyLedColor::Green),
        ..Default::default()
    };
    let mut renderer = renderer_with_strip_count(config, 0, 6, 4);
    cipher_transition_frames(&mut renderer, &config);

    renderer.reset(&hardware_with_strip_counts(0, 3, 2), &config, 0.0);
    let mut shrunk = renderer_with_strip_count(config, 0, 3, 2);
    let shrunk_frames = cipher_transition_frames(&mut renderer, &config);
    assert!(
        shrunk_frames
            .iter()
            .any(|(front, rear)| front.iter().chain(rear).any(|&p| p != 0))
    );
    assert_eq!(
        shrunk_frames,
        cipher_transition_frames(&mut shrunk, &config)
    );

    renderer.reset(&hardware_with_strip_counts(0, 6, 4), &config, 0.0);
    let mut regrown = renderer_with_strip_count(config, 0, 6, 4);
    assert_eq!(
        cipher_transition_frames(&mut renderer, &config),
        cipher_transition_frames(&mut regrown, &config)
    );
}

#[test]
#[expect(
    clippy::too_many_lines,
    reason = "one sequential trace proves the coupled status fade, duty blend, and confirmation layers"
)]
fn composed_status_frame_layers_battery_duty_footpads_and_confirmation() {
    let config = super::FloatOutBoyLedsConfig {
        on: true,
        headlights: bar_solid(FloatOutBoyLedColor::WhiteRgb),
        taillights: bar_solid(FloatOutBoyLedColor::Red),
        status: super::FloatOutBoyStatusBarConfig {
            duty_threshold_bps: 2_000,
            red_bar_percentage_bps: 4_000,
            ..Default::default()
        },
        status_idle: bar_solid(FloatOutBoyLedColor::Blue),
        ..Default::default()
    };
    let input = |footpad, duty_cycle, motor_current_saturation, battery_current_saturation| {
        Some(super::FloatOutBoyLedUpdate {
            run_state: crate::FloatOutBoyRunState::Running,
            footpad,
            battery_level: 0.45,
            duty_cycle,
            motor_current_saturation,
            battery_current_saturation,
            moving: true,
            ..Default::default()
        })
    };
    let channels = |renderer: &super::FloatOutBoyLedRenderer| {
        core::array::from_fn(|index| rgba(renderer.status_frame().physical_pixel(index, false)))
    };

    let mut renderer = renderer_with_strip_count(config, 5, 0, 0);
    for tick in 1..=10 {
        renderer.update(
            &config,
            input(crate::FloatOutBoyFootpadState::None, 0.0, 0.0, 0.0).as_ref(),
            secs(f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0),
        );
    }
    assert_eq!(
        channels(&renderer),
        [
            [0x90, 0x90, 0x90, 0],
            [0x90, 0x90, 0x90, 0],
            [0x19, 0x19, 0x19, 0],
            [0, 0, 0, 0],
            [0, 0, 0, 0],
        ]
    );

    for tick in 11..=17 {
        renderer.update(
            &config,
            input(crate::FloatOutBoyFootpadState::None, 0.9, 0.0, 0.0).as_ref(),
            secs(f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0),
        );
    }
    assert_eq!(
        channels(&renderer),
        [
            [0xff, 0xb0, 0x30, 0],
            [0xff, 0xb0, 0x30, 0],
            [0xff, 0xb0, 0x30, 0],
            [0xff, 0x38, 0x28, 0],
            [0xff, 0x38, 0x28, 0],
        ]
    );

    renderer.force_confirmation(secs(17.0 / 30.0));
    renderer.update(
        &config,
        input(crate::FloatOutBoyFootpadState::Both, 0.0, 0.0, 0.0).as_ref(),
        secs(17.0 / 30.0 + 0.4),
    );
    assert_eq!(
        channels(&renderer),
        [
            [0, 0, 0, 0],
            [0x4e, 0x1f, 0x7d, 0],
            [0xa0, 0x40, 0xff, 0],
            [0x4e, 0x1f, 0x7d, 0],
            [0, 0, 0, 0],
        ]
    );

    let mut motor_current = renderer_with_strip_count(config, 5, 0, 0);
    for tick in 1..=10 {
        motor_current.update(
            &config,
            input(crate::FloatOutBoyFootpadState::None, 0.7, 1.0, 0.9).as_ref(),
            secs(1.0 + f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0),
        );
    }
    assert_eq!(
        channels(&motor_current),
        [
            [0xff, 0x50, 0x90, 0],
            [0xff, 0x50, 0x90, 0],
            [0xff, 0x50, 0x90, 0],
            [0xff, 0x38, 0x28, 0],
            [0xff, 0x38, 0x28, 0],
        ]
    );

    let mut battery_current = renderer_with_strip_count(config, 5, 0, 0);
    for tick in 1..=10 {
        battery_current.update(
            &config,
            input(crate::FloatOutBoyFootpadState::None, 0.7, 0.9, 1.0).as_ref(),
            secs(2.0 + f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0),
        );
    }
    assert_eq!(
        channels(&battery_current),
        [
            [0, 0xff, 0x80, 0],
            [0, 0xff, 0x80, 0],
            [0, 0xff, 0x80, 0],
            [0xff, 0x38, 0x28, 0],
            [0xff, 0x38, 0x28, 0],
        ]
    );
}

#[test]
fn composed_status_idle_and_sensor_fade_follow_source_order() {
    let config = super::FloatOutBoyLedsConfig {
        on: true,
        headlights: bar_solid(FloatOutBoyLedColor::WhiteRgb),
        taillights: bar_solid(FloatOutBoyLedColor::Red),
        status: super::FloatOutBoyStatusBarConfig {
            idle_timeout: 1,
            ..Default::default()
        },
        status_idle: super::FloatOutBoyLedBarConfig {
            brightness: super::FadeUnit::from_bps(5_000),
            primary_color: FloatOutBoyLedColor::Blue,
            ..Default::default()
        },
        ..Default::default()
    };
    let frame = super::FloatOutBoyLedUpdate {
        run_state: crate::FloatOutBoyRunState::Ready,
        battery_level: 1.0,
        ..Default::default()
    };
    let pixel = |renderer: &super::FloatOutBoyLedRenderer| {
        rgba(renderer.status_frame().physical_pixel(0, false))
    };
    let mut renderer = renderer_with_strip_count(config, 2, 0, 0);

    renderer.update(&config, Some(&frame), secs(1.0));
    assert_eq!(pixel(&renderer), [2, 2, 2, 0]);

    for tick in 1..=40 {
        renderer.update(
            &config,
            Some(&frame),
            secs(1.0 + f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0),
        );
    }
    assert_eq!(pixel(&renderer), [0, 0, 0x80, 0]);

    let with_footpad = |footpad| Some(super::FloatOutBoyLedUpdate { footpad, ..frame });
    for tick in 41..=43 {
        renderer.update(
            &config,
            with_footpad(crate::FloatOutBoyFootpadState::Left).as_ref(),
            secs(1.0 + f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0),
        );
    }
    assert_eq!(pixel(&renderer), [0, 0x3a, 0x4d, 0]);

    renderer.update(&config, Some(&frame), secs(1.0 + 44.0 / 30.0));
    assert_eq!(pixel(&renderer), [0x1c, 0x3c, 0x46, 0]);
}

#[test]
fn lifted_status_blends_onto_front_then_idles_and_restores_bars() {
    let config = super::FloatOutBoyLedsConfig {
        on: true,
        lifted: super::FloatOutBoyLiftedLedsConfig {
            lights_off: true,
            status_on_front: true,
        },
        headlights: bar_solid(FloatOutBoyLedColor::WhiteRgb),
        taillights: bar_solid(FloatOutBoyLedColor::Red),
        front: bar_solid(FloatOutBoyLedColor::Blue),
        rear: bar_solid(FloatOutBoyLedColor::Red),
        status_idle: bar_solid(FloatOutBoyLedColor::Green),
        ..Default::default()
    };
    let frame = |pitch_degrees| {
        Some(super::FloatOutBoyLedUpdate {
            run_state: crate::FloatOutBoyRunState::Ready,
            pitch_degrees,
            battery_level: 1.0,
            ..Default::default()
        })
    };
    let pixel = |strip: &FloatOutBoyLedStripFrame| rgba(strip.physical_pixel(0, false));
    let mut renderer = renderer_with_strip_count(config, 0, 2, 2);

    for tick in 1..=10 {
        renderer.update(
            &config,
            frame(61.0).as_ref(),
            secs(f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0),
        );
    }
    assert_eq!(pixel(renderer.front_frame()), [0x90, 0x90, 0x90, 0]);
    assert_eq!(pixel(renderer.rear_frame()), [0, 0, 0, 0]);

    let idle_boundary = 1.0 / 30.0 + 3.0;
    renderer.update(&config, frame(61.0).as_ref(), secs(idle_boundary));
    assert_eq!(pixel(renderer.front_frame()), [0x90, 0x90, 0x90, 0]);
    for tick in 1..=10 {
        renderer.update(
            &config,
            frame(61.0).as_ref(),
            secs(idle_boundary + f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0),
        );
    }
    assert_eq!(pixel(renderer.front_frame()), [0, 0, 0, 0]);

    for tick in 11..=20 {
        renderer.update(
            &config,
            frame(49.0).as_ref(),
            secs(idle_boundary + f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0),
        );
    }
    assert_eq!(pixel(renderer.front_frame()), [0, 0, 0xff, 0]);
    assert_eq!(pixel(renderer.rear_frame()), [0xff, 0, 0, 0]);
}

#[test]
fn headlight_transition_uses_elapsed_time_like_refloat() {
    let mut config = white_led_config(0);
    config.headlights_on = true;
    let running = super::FloatOutBoyLedUpdate {
        run_state: crate::FloatOutBoyRunState::Running,
        mode: crate::FloatOutBoyMode::Normal,
        travel_direction: super::FloatOutBoyLedTravelDirection::Normal,
        footpad: crate::FloatOutBoyFootpadState::None,
        pitch_degrees: 0.0,
        distance: 0.0,
        battery_level: 0.0,
        duty_cycle: 0.0,
        motor_current_saturation: 0.0,
        battery_current_saturation: 0.0,
        moving: true,
    };
    let mut renderer = renderer_with_strip_count(config, 0, 0, 0);

    renderer.update(&config, Some(&running), secs(10.0));
    renderer.update(&config, Some(&running), secs(10.25));

    assert_eq!(headlights_snapshot(&renderer), (-0.5, false, true));
}

#[test]
fn fully_faded_leds_freeze_hidden_transitions_like_refloat() {
    let mut config = white_led_config(0);
    config.headlights_on = true;
    let mut off = config;
    off.on = false;
    let running = super::FloatOutBoyLedUpdate {
        run_state: crate::FloatOutBoyRunState::Running,
        mode: crate::FloatOutBoyMode::Normal,
        travel_direction: super::FloatOutBoyLedTravelDirection::Normal,
        footpad: crate::FloatOutBoyFootpadState::None,
        pitch_degrees: 0.0,
        distance: 0.0,
        battery_level: 0.0,
        duty_cycle: 0.0,
        motor_current_saturation: 0.0,
        battery_current_saturation: 0.0,
        moving: true,
    };
    let mut renderer = renderer_with_strip_count(config, 0, 0, 0);

    renderer.update(&config, Some(&running), secs(1.0));
    renderer.update(&off, Some(&running), secs(1.01));
    let faded_out = headlights_snapshot(&renderer);
    assert!(faded_out.0 > -1.0);
    renderer.update(&off, Some(&running), secs(2.0));

    assert_eq!(headlights_snapshot(&renderer), faded_out);

    let mut hidden = renderer_with_strip_count(off, 0, 0, 0);
    assert!(!hidden.needs_frame(&off));
    assert!(!hidden.update(&off, None, secs(2.0)));
    for run_state in [crate::FloatOutBoyRunState::Startup, running.run_state] {
        let input = super::FloatOutBoyLedUpdate {
            run_state,
            ..running
        };
        assert!(!hidden.update(&off, Some(&input), secs(2.0)));
    }
}

#[test]
fn disabled_front_stays_dark_while_lifted_like_refloat() {
    let mut config = white_led_config(0);
    config.lifted.lights_off = true;
    let hardware = crate::leds::FloatOutBoyHardwareLedsConfig {
        mode: crate::leds::FloatOutBoyLedMode::Internal,
        front: strip_first(1),
        ..Default::default()
    };
    let frame = |run_state| {
        Some(ride_only(super::FloatOutBoyLedUpdate {
            run_state,
            mode: crate::FloatOutBoyMode::Normal,
            travel_direction: super::FloatOutBoyLedTravelDirection::Normal,
            footpad: crate::FloatOutBoyFootpadState::None,
            pitch_degrees: 61.0,
            distance: 0.0,
            battery_level: 0.0,
            duty_cycle: 0.0,
            motor_current_saturation: 0.0,
            battery_current_saturation: 0.0,
            moving: true,
        }))
    };
    let mut renderer = super::FloatOutBoyLedRenderer::new(hardware, config, 0.0);
    for tick in 1..=12 {
        renderer.update(
            &config,
            frame(crate::FloatOutBoyRunState::Ready).as_ref(),
            secs(f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0),
        );
    }
    renderer.update(
        &config,
        frame(crate::FloatOutBoyRunState::Disabled).as_ref(),
        secs(13.0 / 30.0),
    );
    renderer.update(
        &config,
        frame(crate::FloatOutBoyRunState::Disabled).as_ref(),
        secs(14.0 / 30.0),
    );

    assert_eq!(
        rgba(renderer.front_frame().physical_pixel(0, false)),
        [0; 4]
    );
}

#[test]
fn first_ready_resets_animation_and_idle_epochs_like_refloat() {
    let config = white_led_config(1);
    let hardware = crate::leds::FloatOutBoyHardwareLedsConfig {
        mode: crate::leds::FloatOutBoyLedMode::Internal,
        ..Default::default()
    };
    let frame = |run_state| {
        Some(ride_only(super::FloatOutBoyLedUpdate {
            run_state,
            mode: crate::FloatOutBoyMode::Normal,
            travel_direction: super::FloatOutBoyLedTravelDirection::Normal,
            footpad: crate::FloatOutBoyFootpadState::None,
            pitch_degrees: 0.0,
            distance: 0.0,
            battery_level: 0.0,
            duty_cycle: 0.0,
            motor_current_saturation: 0.0,
            battery_current_saturation: 0.0,
            moving: true,
        }))
    };
    let mut renderer = super::FloatOutBoyLedRenderer::new(hardware, config, 0.0);

    renderer.update(
        &config,
        frame(crate::FloatOutBoyRunState::Startup).as_ref(),
        secs(100.0),
    );
    renderer.update(
        &config,
        frame(crate::FloatOutBoyRunState::Ready).as_ref(),
        secs(100.25),
    );

    assert_eq!(
        (
            renderer.anim_start,
            renderer.idle_time,
            renderer.idle_blend.raw(),
        ),
        (100.25, 100.25, 0)
    );
}

#[test]
#[expect(
    clippy::too_many_lines,
    reason = "one sequential trace verifies the coupled Refloat state-machine boundaries"
)]
fn led_dynamics_match_refloat_rate_hysteresis_and_mode_gates() {
    let mut current_time = 0.0_f32;
    macro_rules! update {
        ($state:expr, $config:expr, $run:expr, $mode:expr, $travel:expr, $footpad:expr, $pitch:expr, $distance:expr $(,)?) => {{
            current_time += 1.0 / 30.0;
            $state.update(
                &$config,
                Some(&super::FloatOutBoyLedUpdate {
                    run_state: $run,
                    mode: $mode,
                    travel_direction: $travel,
                    footpad: $footpad,
                    pitch_degrees: $pitch,
                    distance: $distance,
                    battery_level: 0.0,
                    duty_cycle: 0.0,
                    motor_current_saturation: 0.0,
                    battery_current_saturation: 0.0,
                    moving: true,
                }),
                secs(current_time),
            )
        }};
    }
    let bar = bar_solid(FloatOutBoyLedColor::WhiteRgb);
    let status = super::FloatOutBoyStatusBarConfig {
        brightness_headlights_off: super::FadeUnit::from_bps(5_000),
        ..Default::default()
    };
    let config = super::FloatOutBoyLedsConfig {
        on: true,
        headlights_on: true,
        headlights: bar,
        taillights: bar,
        front: bar,
        rear: bar,
        status,
        status_idle: bar,
        ..Default::default()
    };
    let mut renderer = renderer_with_strip_count(config, 0, 0, 0);

    let normal = super::FloatOutBoyLedTravelDirection::Normal;
    let reversed = super::FloatOutBoyLedTravelDirection::Reversed;

    update!(
        renderer,
        config,
        crate::FloatOutBoyRunState::Startup,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::Left,
        70.0,
        0.0,
    );
    assert_eq!(renderer.on_off_fade.raw(), 0);
    assert!(!renderer.board_is_upright);

    update!(
        renderer,
        config,
        crate::FloatOutBoyRunState::Ready,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::Left,
        61.0,
        0.0,
    );
    assert_eq!(renderer.on_off_fade.raw(), 3_000);
    assert_eq!(renderer.left_sensor.raw(), 10_000);
    assert!(renderer.board_is_upright);

    update!(
        renderer,
        config,
        crate::FloatOutBoyRunState::Ready,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::None,
        50.0,
        0.0,
    );
    assert!(renderer.board_is_upright);
    update!(
        renderer,
        config,
        crate::FloatOutBoyRunState::Ready,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::None,
        49.0,
        0.0,
    );
    assert!(!renderer.board_is_upright);

    update!(
        renderer,
        config,
        crate::FloatOutBoyRunState::Running,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::Both,
        -1.0,
        0.0,
    );
    assert_eq!(
        (renderer.direction_split, renderer.direction_forward),
        (-1.0, false)
    );
    assert_eq!(renderer.left_sensor.raw(), 0);
    assert_eq!(headlights_snapshot(&renderer), (-1.0, false, true));

    update!(
        renderer,
        config,
        crate::FloatOutBoyRunState::Running,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::None,
        -1.0,
        0.0,
    );
    assert!(headlights_snapshot(&renderer).0 > -1.0);
    update!(
        renderer,
        config,
        crate::FloatOutBoyRunState::Ready,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::None,
        -1.0,
        0.0,
    );
    assert_eq!(headlights_snapshot(&renderer), (-1.0, false, false));

    update!(
        renderer,
        config,
        crate::FloatOutBoyRunState::Running,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::None,
        -1.0,
        0.0,
    );
    for _ in 0..31 {
        update!(
            renderer,
            config,
            crate::FloatOutBoyRunState::Running,
            crate::FloatOutBoyMode::Normal,
            normal,
            crate::FloatOutBoyFootpadState::None,
            -1.0,
            0.0,
        );
    }
    assert_eq!(headlights_snapshot(&renderer), (1.0, true, false));

    update!(
        renderer,
        config,
        crate::FloatOutBoyRunState::Running,
        crate::FloatOutBoyMode::Normal,
        reversed,
        crate::FloatOutBoyFootpadState::None,
        -1.0,
        1.0,
    );
    assert_eq!(
        (renderer.direction_split, renderer.direction_forward),
        (-1.0, false)
    );

    let mut showing_config = super::FloatOutBoyLedsConfig {
        on: true,
        headlights: bar,
        taillights: bar,
        front: bar,
        rear: bar,
        status,
        status_idle: bar,
        ..Default::default()
    };
    showing_config.status.show_sensors_while_running = true;
    let mut showing = renderer_with_strip_count(showing_config, 0, 0, 0);
    update!(
        showing,
        showing_config,
        crate::FloatOutBoyRunState::Running,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::Both,
        0.0,
        0.0,
    );
    assert_eq!(
        (showing.left_sensor, showing.right_sensor),
        (super::FadeUnit::ZERO, super::FadeUnit::ZERO)
    );
}

#[test]
fn ready_to_running_headlights_off_uses_accumulated_travel_and_reversed_polarity_on_flip() {
    let mut config = white_led_config(0);
    config.headlights_on = false;

    let frame = |run_state, travel_direction, pitch_degrees, distance| {
        Some(super::FloatOutBoyLedUpdate {
            run_state,
            mode: crate::FloatOutBoyMode::Normal,
            travel_direction,
            footpad: crate::FloatOutBoyFootpadState::None,
            pitch_degrees,
            distance,
            battery_level: 0.0,
            duty_cycle: 0.0,
            motor_current_saturation: 0.0,
            battery_current_saturation: 0.0,
            moving: true,
        })
    };

    // Distance accumulated while Ready stays relative to `split_distance` once Running starts
    // with headlights off (no headlight transition resets `split_distance`).
    let mut upright = renderer_with_strip_count(config, 0, 0, 0);
    upright.update(
        &config,
        frame(
            crate::FloatOutBoyRunState::Ready,
            super::FloatOutBoyLedTravelDirection::Normal,
            -1.0,
            0.75,
        )
        .as_ref(),
        secs(1.0),
    );
    upright.update(
        &config,
        frame(
            crate::FloatOutBoyRunState::Running,
            super::FloatOutBoyLedTravelDirection::Normal,
            -1.0,
            0.75,
        )
        .as_ref(),
        secs(2.0),
    );
    // Initial pitch < 0 seeds direction_split = -1.0; +0.75 m delta adds +1.5 -> +0.5.
    assert_f32_eq!(upright.direction_split, 0.5);

    // Flipping polarity while deferred in Ready negates the accumulated distance on entry.
    let mut flipped = renderer_with_strip_count(config, 0, 0, 0);
    flipped.update(
        &config,
        frame(
            crate::FloatOutBoyRunState::Ready,
            super::FloatOutBoyLedTravelDirection::Normal,
            1.0,
            0.75,
        )
        .as_ref(),
        secs(1.0),
    );
    flipped.update(
        &config,
        frame(
            crate::FloatOutBoyRunState::Running,
            super::FloatOutBoyLedTravelDirection::Reversed,
            1.0,
            0.75,
        )
        .as_ref(),
        secs(2.0),
    );
    // Initial pitch > 0 seeds direction_split = +1.0; reversed +0.75 m subtracts 1.5 -> -0.5.
    assert_f32_eq!(flipped.direction_split, -0.5);
}

#[test]
fn knight_rider_keeps_pixels_behind_tail_at_backlight_across_strip_lengths() {
    for count in [6_u8, 10, 16, 24] {
        let bar = super::FloatOutBoyLedBarConfig {
            brightness: super::FadeUnit::FULL,
            primary_color: super::FloatOutBoyLedColor::Red,
            secondary_color: super::FloatOutBoyLedColor::Black,
            animation_mode: super::FloatOutBoyLedAnimationMode::KnightRider,
            animation_speed: 1.0,
        };
        let mut frame = FloatOutBoyLedStripFrame::new(count);
        // At t = 2.0 s, time * 0.7 = 1.4, x1 is near the far right and pixels at index 0 are behind the tail.
        frame.render_bar_q8(&bar, super::Q8_ONE, 2.0);
        let tail = f32::from((count / 3).saturating_add(1));
        let len_f = f32::from(count);
        let t = 2.0 * 0.7;
        let x1 = len_f * vesc_math::fmod(t, 2.0) - 0.5 * len_f - 1.0;
        let x2 = 1.5 * len_f - len_f * vesc_math::fmod(t - 1.0, 2.0);
        for (i, &px) in frame.pixels().iter().enumerate() {
            let idx = f32::from(u8::try_from(i).unwrap_or_default());
            let d1 = x1 - idx;
            let d2 = idx - x2;
            if d1 > tail && d2 > tail {
                let red = rgba(px)[0];
                // Behind both tails: must be backlight (~0.08 * 255 = 20), never saturated 255.
                assert!(
                    red <= 25,
                    "count={count} pixel={i} behind tail saturated to red={red}"
                );
            }
        }
    }
}

#[test]
fn rainbow_cycle_keeps_advancing_past_25_5_seconds_and_rainbow_roll_wraps_hues() {
    let cycle_bar = super::FloatOutBoyLedBarConfig {
        brightness: super::FadeUnit::FULL,
        primary_color: super::FloatOutBoyLedColor::Red,
        secondary_color: super::FloatOutBoyLedColor::Black,
        animation_mode: super::FloatOutBoyLedAnimationMode::RainbowCycle,
        animation_speed: 1.0,
    };
    let mut at_25_5 = FloatOutBoyLedStripFrame::new(8);
    at_25_5.render_bar_q8(&cycle_bar, super::Q8_ONE, 25.55);
    let mut at_25_8 = FloatOutBoyLedStripFrame::new(8);
    at_25_8.render_bar_q8(&cycle_bar, super::Q8_ONE, 25.85);
    assert_ne!(at_25_5.pixels()[0], at_25_8.pixels()[0]);

    let roll_bar = super::FloatOutBoyLedBarConfig {
        animation_mode: super::FloatOutBoyLedAnimationMode::RainbowRoll,
        ..cycle_bar
    };
    let mut rolled = FloatOutBoyLedStripFrame::new(8);
    rolled.render_bar_q8(&roll_bar, super::Q8_ONE, 0.5);
    // Pixels past halfway wrap modulo 256 instead of saturating to identical hue 255.
    assert_ne!(rolled.pixels()[5], rolled.pixels()[7]);
}

#[test]
fn battery_status_colors_low_bar_red_up_to_configured_red_bar_percentage() {
    let mut low = FloatOutBoyLedStripFrame::new(10);
    // 20% battery on 10 LEDs -> ceil(2.0) = 2 <= red_count(2) -> COLOR_RED_BAR (0xff, 0x38, 0x28).
    low.non_empty_strip()
        .expect("nonempty test strip")
        .render_battery_status(0.20, 2, false, 0.0, 256, 256);
    assert_eq!(low.pixels()[0], super::COLOR_RED_BAR);

    let mut normal = FloatOutBoyLedStripFrame::new(10);
    // 30% battery on 10 LEDs -> ceil(3.0) = 3 > red_count(2) -> grey battery color (0x90, 0x90, 0x90).
    normal
        .non_empty_strip()
        .expect("nonempty test strip")
        .render_battery_status(0.30, 2, false, 0.0, 256, 256);
    assert_eq!(normal.pixels()[0], super::COLOR_BATTERY);
}

#[test]
fn duty_threshold_equality_at_0_15_does_not_enable_utilization_bar() {
    let config = super::FloatOutBoyLedsConfig {
        on: true,
        status: super::FloatOutBoyStatusBarConfig {
            duty_threshold_bps: 1_500,
            red_bar_percentage_bps: 0,
            ..Default::default()
        },
        ..Default::default()
    };
    let mut renderer = renderer_with_strip_count(config, 5, 0, 0);
    let input = Some(super::FloatOutBoyLedUpdate {
        run_state: crate::FloatOutBoyRunState::Running,
        battery_level: 1.0,
        motor_current_saturation: 0.15_f32,
        ..Default::default()
    });
    for tick in 0_u8..12 {
        renderer.update(&config, input.as_ref(), secs(f32::from(tick) / 30.0));
    }
    // Strict `>` comparison must stay on the battery bar (grey), not motor-current saturation.
    assert_eq!(renderer.status_frame().pixels()[0], super::COLOR_BATTERY);
}

#[test]
fn headlights_midflight_cancel_and_paused_direction_transition_keep_blended_frames() {
    let hardware = super::FloatOutBoyHardwareLedsConfig {
        mode: super::FloatOutBoyLedMode::Internal,
        status: super::FloatOutBoyLedStripConfig::default(),
        front: strip_first(2),
        rear: super::FloatOutBoyLedStripConfig {
            order: super::FloatOutBoyLedStripOrder::Second,
            ..strip_first(2)
        },
        ..Default::default()
    };
    let config = super::FloatOutBoyLedsConfig {
        on: true,
        headlights_on: true,
        headlights_transition: super::FloatOutBoyLedTransition::Fade,
        direction_transition: super::FloatOutBoyLedTransition::Fade,
        front: bar_solid(FloatOutBoyLedColor::Blue),
        headlights: bar_solid(FloatOutBoyLedColor::WhiteRgb),
        taillights: bar_solid(FloatOutBoyLedColor::Red),
        ..Default::default()
    };

    let mut renderer = super::FloatOutBoyLedRenderer::new(hardware, config, 0.0);
    let make_input = |run_state, distance| {
        Some(super::FloatOutBoyLedUpdate {
            run_state,
            pitch_degrees: 1.0,
            distance,
            battery_level: 0.8,
            ..Default::default()
        })
    };

    // Ramp on_off_fade to full in Ready.
    for tick in 1_u8..=25 {
        renderer.update(
            &config,
            make_input(crate::FloatOutBoyRunState::Ready, 0.0).as_ref(),
            secs(f32::from(tick) * 0.03),
        );
    }
    // Start headlights transition on in Running at t=1.0, advance halfway to t=1.5.
    renderer.update(
        &config,
        make_input(crate::FloatOutBoyRunState::Running, 0.0).as_ref(),
        secs(1.0),
    );
    renderer.update(
        &config,
        make_input(crate::FloatOutBoyRunState::Running, 0.0).as_ref(),
        secs(1.5),
    );
    let halfway_red = rgba(renderer.front_frame().pixels()[0])[0];
    assert!(
        halfway_red > 50,
        "expected blended white/blue, got {halfway_red}"
    );

    // Cancel mid-flight (drop back to Ready at t=1.6): split retreats smoothly, still blended.
    renderer.update(
        &config,
        make_input(crate::FloatOutBoyRunState::Ready, 0.0).as_ref(),
        secs(1.6),
    );
    let retreating_red = rgba(renderer.front_frame().pixels()[0])[0];
    assert!(
        retreating_red > 20 && retreating_red < halfway_red,
        "mid-flight cancel should smoothly reverse (halfway={halfway_red}, retreating={retreating_red})"
    );

    // Complete headlights transition on, then move backward 0.5 m to reach direction split 0.0,
    // then stop moving: paused frame must stay blended between white and red!
    renderer.update(
        &config,
        make_input(crate::FloatOutBoyRunState::Running, 0.0).as_ref(),
        secs(3.0),
    );
    renderer.update(
        &config,
        make_input(crate::FloatOutBoyRunState::Running, 0.0).as_ref(),
        secs(4.5),
    );
    renderer.update(
        &config,
        make_input(crate::FloatOutBoyRunState::Running, -0.5).as_ref(),
        secs(4.6),
    );
    let mid_dir_pixel = renderer.front_frame().pixels()[0];
    renderer.update(
        &config,
        make_input(crate::FloatOutBoyRunState::Running, -0.5).as_ref(),
        secs(4.7),
    );
    assert_eq!(
        renderer.front_frame().pixels()[0],
        mid_dir_pixel,
        "paused mid-split direction transition must stay blended instead of snapping"
    );
}

#[cfg(not(target_arch = "arm"))]
mod proptests {
    use proptest::prelude::{
        Just, ProptestConfig, Strategy, any, prop_assert, prop_assert_eq, prop_oneof, proptest,
    };
    use vescpkg_rs::{Ratio, VescSeconds};

    use super::super::{
        FloatOutBoyHardwareLedsConfig, FloatOutBoyLedAnimationMode, FloatOutBoyLedBarConfig,
        FloatOutBoyLedColor, FloatOutBoyLedColorOrder, FloatOutBoyLedMode, FloatOutBoyLedPin,
        FloatOutBoyLedPinConfig, FloatOutBoyLedRenderer, FloatOutBoyLedStripConfig,
        FloatOutBoyLedStripFrame, FloatOutBoyLedStripOrder, FloatOutBoyLedTransition,
        FloatOutBoyLedTravelDirection, FloatOutBoyLedUpdate, FloatOutBoyLedsConfig,
        FloatOutBoyLiftedLedsConfig, FloatOutBoyStatusBarConfig, MAX_LED_STRIP_PIXELS,
        MAX_LED_STRIP_PIXELS_U8, build_cipher_map, map_strip_index,
    };

    fn arb_led_mode() -> impl Strategy<Value = FloatOutBoyLedMode> {
        (0_u8..=3)
            .prop_map(|id| FloatOutBoyLedMode::try_from(id).unwrap_or(FloatOutBoyLedMode::Off))
    }

    fn arb_strip_order() -> impl Strategy<Value = FloatOutBoyLedStripOrder> {
        (0_u8..=3).prop_map(|id| {
            FloatOutBoyLedStripOrder::try_from(id).unwrap_or(FloatOutBoyLedStripOrder::None)
        })
    }

    fn arb_color_order() -> impl Strategy<Value = FloatOutBoyLedColorOrder> {
        (0_u8..=3).prop_map(|id| {
            FloatOutBoyLedColorOrder::try_from(id).unwrap_or(FloatOutBoyLedColorOrder::Grb)
        })
    }

    fn arb_color() -> impl Strategy<Value = FloatOutBoyLedColor> {
        (0_u8..=31)
            .prop_map(|id| FloatOutBoyLedColor::try_from(id).unwrap_or(FloatOutBoyLedColor::Black))
    }

    fn arb_animation_mode() -> impl Strategy<Value = FloatOutBoyLedAnimationMode> {
        (0_u8..=8).prop_map(|id| {
            FloatOutBoyLedAnimationMode::try_from(id).unwrap_or(FloatOutBoyLedAnimationMode::Solid)
        })
    }

    fn arb_transition() -> impl Strategy<Value = FloatOutBoyLedTransition> {
        (0_u8..=3).prop_map(|id| {
            FloatOutBoyLedTransition::try_from(id).unwrap_or(FloatOutBoyLedTransition::Fade)
        })
    }

    fn arb_run_state() -> impl Strategy<Value = crate::FloatOutBoyRunState> {
        prop_oneof![
            Just(crate::FloatOutBoyRunState::Disabled),
            Just(crate::FloatOutBoyRunState::Startup),
            Just(crate::FloatOutBoyRunState::Ready),
            Just(crate::FloatOutBoyRunState::Running),
        ]
    }

    fn arb_package_mode() -> impl Strategy<Value = crate::FloatOutBoyMode> {
        prop_oneof![
            Just(crate::FloatOutBoyMode::Normal),
            Just(crate::FloatOutBoyMode::Handtest),
            Just(crate::FloatOutBoyMode::Flywheel),
        ]
    }

    fn arb_footpad_state() -> impl Strategy<Value = crate::FloatOutBoyFootpadState> {
        prop_oneof![
            Just(crate::FloatOutBoyFootpadState::None),
            Just(crate::FloatOutBoyFootpadState::Left),
            Just(crate::FloatOutBoyFootpadState::Right),
            Just(crate::FloatOutBoyFootpadState::Both),
        ]
    }

    fn arb_travel_direction() -> impl Strategy<Value = FloatOutBoyLedTravelDirection> {
        prop_oneof![
            Just(FloatOutBoyLedTravelDirection::Normal),
            Just(FloatOutBoyLedTravelDirection::Reversed),
        ]
    }

    fn arb_strip_config() -> impl Strategy<Value = FloatOutBoyLedStripConfig> {
        (
            arb_strip_order(),
            any::<u8>(),
            arb_color_order(),
            any::<bool>(),
        )
            .prop_map(
                |(order, count, color_order, reverse)| FloatOutBoyLedStripConfig {
                    order,
                    count,
                    color_order,
                    reverse,
                },
            )
    }

    fn arb_bar_config() -> impl Strategy<Value = FloatOutBoyLedBarConfig> {
        (
            0_u16..=10_000,
            arb_color(),
            arb_color(),
            arb_animation_mode(),
            any::<f32>(),
        )
            .prop_map(
                |(brightness, primary_color, secondary_color, animation_mode, animation_speed)| {
                    FloatOutBoyLedBarConfig {
                        brightness: super::super::FadeUnit::from_bps(brightness),
                        primary_color,
                        secondary_color,
                        animation_mode,
                        animation_speed,
                    }
                },
            )
    }

    fn arb_leds_config() -> impl Strategy<Value = FloatOutBoyLedsConfig> {
        (
            (
                any::<bool>(),
                any::<bool>(),
                arb_transition(),
                arb_transition(),
                any::<bool>(),
                any::<bool>(),
            ),
            (
                arb_bar_config(),
                arb_bar_config(),
                arb_bar_config(),
                arb_bar_config(),
                arb_bar_config(),
            ),
            (
                any::<u16>(),
                0_u16..=10_000,
                0_u16..=10_000,
                any::<bool>(),
                0_u16..=10_000,
                0_u16..=10_000,
            ),
        )
            .prop_map(|(flags, bars, status)| FloatOutBoyLedsConfig {
                on: flags.0,
                headlights_on: flags.1,
                headlights_transition: flags.2,
                direction_transition: flags.3,
                lifted: FloatOutBoyLiftedLedsConfig {
                    lights_off: flags.4,
                    status_on_front: flags.5,
                },
                front: bars.0,
                rear: bars.1,
                headlights: bars.2,
                taillights: bars.3,
                status: FloatOutBoyStatusBarConfig {
                    idle_timeout: status.0,
                    duty_threshold_bps: status.1,
                    red_bar_percentage_bps: status.2,
                    show_sensors_while_running: status.3,
                    brightness_headlights_on: super::super::FadeUnit::from_bps(status.4),
                    brightness_headlights_off: super::super::FadeUnit::from_bps(status.5),
                },
                status_idle: bars.4,
            })
    }

    fn arb_hardware_config() -> impl Strategy<Value = FloatOutBoyHardwareLedsConfig> {
        (
            arb_led_mode(),
            arb_strip_config(),
            arb_strip_config(),
            arb_strip_config(),
        )
            .prop_map(
                |(mode, status, front, rear)| FloatOutBoyHardwareLedsConfig {
                    mode,
                    pin: FloatOutBoyLedPin::B7,
                    pin_config: FloatOutBoyLedPinConfig::PullupTo5v,
                    status,
                    front,
                    rear,
                },
            )
    }

    fn arb_led_update() -> impl Strategy<Value = FloatOutBoyLedUpdate> {
        (
            (
                arb_run_state(),
                arb_package_mode(),
                arb_travel_direction(),
                arb_footpad_state(),
                any::<bool>(),
            ),
            (
                any::<f32>(),
                any::<f32>(),
                any::<f32>(),
                any::<f32>(),
                any::<f32>(),
                any::<f32>(),
            ),
        )
            .prop_map(|(discrete, telemetry)| FloatOutBoyLedUpdate {
                run_state: discrete.0,
                mode: discrete.1,
                travel_direction: discrete.2,
                footpad: discrete.3,
                pitch_degrees: telemetry.0,
                distance: telemetry.1,
                battery_level: telemetry.2,
                duty_cycle: telemetry.3,
                motor_current_saturation: telemetry.4,
                battery_current_saturation: telemetry.5,
                moving: discrete.4,
            })
    }

    proptest! {
        #![proptest_config(ProptestConfig {
            cases: 128,
            failure_persistence: None,
            ..ProptestConfig::default()
        })]

        #[test]
        fn map_strip_index_is_involution_and_strip_frame_clamps_pixel_count(
            len in 1_usize..=MAX_LED_STRIP_PIXELS,
            raw_index in 0_usize..MAX_LED_STRIP_PIXELS,
            reverse in any::<bool>(),
            strip_cfg in arb_strip_config(),
        ) {
            let index = raw_index % len;
            let mapped = map_strip_index(index, len, reverse);
            prop_assert!(
                mapped < len,
                "mapped index {mapped} must stay inside strip length {len}"
            );
            prop_assert_eq!(
                map_strip_index(mapped, len, reverse),
                index,
                "map_strip_index must be an involution"
            );

            let mut frame = FloatOutBoyLedStripFrame::new(strip_cfg.count);
            let clamped = usize::from(strip_cfg.count.min(MAX_LED_STRIP_PIXELS_U8));
            prop_assert_eq!(
                frame.len(),
                clamped,
                "len must clamp raw strip count to MAX_LED_STRIP_PIXELS"
            );
            prop_assert!(
                frame.len() <= MAX_LED_STRIP_PIXELS,
                "strip pixel count exceeded MAX_LED_STRIP_PIXELS"
            );
            prop_assert!(
                frame.pixels_mut().len() <= MAX_LED_STRIP_PIXELS,
                "mutable pixel slice exceeded MAX_LED_STRIP_PIXELS"
            );
            prop_assert_eq!(
                frame.physical_pixel(clamped, reverse),
                0,
                "physical_pixel at effective end {} must be 0",
                clamped
            );
            prop_assert_eq!(
                frame.physical_pixel(MAX_LED_STRIP_PIXELS, reverse),
                0,
                "physical_pixel at MAX_LED_STRIP_PIXELS must be 0"
            );
        }

        #[test]
        fn renderer_handles_arbitrary_strips_modes_and_float_telemetry_within_bounds(
            hardware in arb_hardware_config(),
            config in arb_leds_config(),
            first_update in arb_led_update(),
            second_update in arb_led_update(),
            confirm_time in any::<f32>(),
            first_time in any::<f32>(),
            second_time in any::<f32>(),
            trigger_confirm in any::<bool>(),
        ) {
            let mut renderer = FloatOutBoyLedRenderer::new(
                hardware,
                config,
                first_update.distance,
            );
            if trigger_confirm {
                renderer.force_confirmation(VescSeconds::from_seconds(confirm_time));
            }
            let _ = renderer.update(
                &config,
                Some(&first_update),
                VescSeconds::from_seconds(first_time),
            );
            let _ = renderer.update(
                &config,
                Some(&second_update),
                VescSeconds::from_seconds(second_time),
            );

            for (name, frame, strip_cfg) in [
                ("status", &mut renderer.status, hardware.status),
                ("front", &mut renderer.front, hardware.front),
                ("rear", &mut renderer.rear, hardware.rear),
            ] {
                let len = frame.len();
                prop_assert!(
                    len <= MAX_LED_STRIP_PIXELS,
                    "{name} strip emitted {len} > MAX_LED_STRIP_PIXELS"
                );
                prop_assert!(
                    frame.pixels_mut().len() <= MAX_LED_STRIP_PIXELS,
                    "{name} pixel buffer exceeded MAX_LED_STRIP_PIXELS"
                );
                prop_assert_eq!(
                    frame.physical_pixel(MAX_LED_STRIP_PIXELS, strip_cfg.reverse),
                    0,
                    "{} strip must not expose pixels beyond MAX_LED_STRIP_PIXELS",
                    name
                );
                for idx in 0..len {
                    let pixel = frame.physical_pixel(idx, strip_cfg.reverse);
                    let channel_len = super::physical_channels(pixel, strip_cfg.color_order).len();
                    prop_assert!(
                        (3..=4).contains(&channel_len),
                        "physical channel width must be 3 or 4, got {channel_len}"
                    );
                }
            }
        }

        #[test]
        fn strip_frame_direct_animations_and_transitions_stay_within_bounds(
            strip_cfg in arb_strip_config(),
            from_bar in arb_bar_config(),
            to_bar in arb_bar_config(),
            transition in arb_transition(),
            seed in any::<u32>(),
            fade_scalar in any::<f32>(),
            time in any::<f32>(),
            progress in any::<f32>(),
        ) {
            let mut frame = FloatOutBoyLedStripFrame::new(strip_cfg.count);
            let fade = Ratio::clamped(fade_scalar);
            let cipher_map = build_cipher_map(seed, frame.len());

            let fade_q8 = super::super::strip_frame::ratio_f32_to_q8(fade.as_ratio());
            frame.render_bar_q8(&from_bar, fade_q8, time);
            frame.render_transition_inner(
                transition,
                progress,
                &cipher_map,
                (from_bar.primary_color, from_bar.brightness.to_q8()),
                &to_bar,
                fade_q8,
            );
            frame.render_disabled_q8(fade_q8, time);
            if let Some(mut strip) = frame.non_empty_strip() {
                strip.render_confirmation_q8(fade_q8, progress);
            }

            let len = frame.len();
            prop_assert!(
                len <= MAX_LED_STRIP_PIXELS,
                "direct strip render emitted {len} > MAX_LED_STRIP_PIXELS"
            );
            prop_assert!(
                frame.pixels_mut().len() <= MAX_LED_STRIP_PIXELS,
                "direct strip buffer exceeded MAX_LED_STRIP_PIXELS"
            );
            prop_assert_eq!(
                frame.physical_pixel(MAX_LED_STRIP_PIXELS, strip_cfg.reverse),
                0,
                "direct strip render must return 0 at MAX_LED_STRIP_PIXELS"
            );
        }
    }
}
