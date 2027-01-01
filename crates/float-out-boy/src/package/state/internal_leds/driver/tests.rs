#![allow(unsafe_code, reason = "host mock reset clears retained test DMA state")]

use crate::{
    FloatOutBoyRunState,
    leds::{FloatOutBoyHardwareLedsConfig, FloatOutBoyLedMode},
    leds::{
        FloatOutBoyLedBarConfig, FloatOutBoyLedColor, FloatOutBoyLedColorOrder, FloatOutBoyLedPin,
        FloatOutBoyLedPinConfig, FloatOutBoyLedRenderer, FloatOutBoyLedStripConfig,
        FloatOutBoyLedStripOrder, FloatOutBoyLedUpdate, FloatOutBoyLedsConfig,
        FloatOutBoyStatusBarConfig,
    },
};
use vescpkg_rs::VescSeconds;
use vescpkg_rs::leds::OutputDrive;
use vescpkg_rs::leds::dma::{ONE_PULSE, RESET_PULSE, ZERO_PULSE};
use vescpkg_rs::stm32::ws2812::{
    host_last_setup, host_quiesce_count, host_restart_count, host_setup_count, host_teardown_count,
    reset_host_state, set_host_fail_quiesce, set_host_fail_setup, set_host_fail_teardown,
};
use vescpkg_rs::test_support::FirmwareTest;

use super::{FloatOutBoyInternalLedDriver, FloatOutBoyLedStripRole, OrderedStrip, checked_layout};

thread_local! {
    static TEST_DMA_BUFFER: &'static vescpkg_rs::leds::DmaBuffer<{
        crate::leds::MAX_INTERNAL_LED_DMA_PULSES
    }> = Box::leak(Box::new(vescpkg_rs::leds::DmaBuffer::new()));
}

pub(super) fn dma_buffer()
-> &'static vescpkg_rs::leds::DmaBuffer<{ crate::leds::MAX_INTERNAL_LED_DMA_PULSES }> {
    TEST_DMA_BUFFER.with(|buffer| *buffer)
}

struct HostWs2812Guard {
    _firmware: FirmwareTest,
}

impl HostWs2812Guard {
    fn new() -> Self {
        let firmware = FirmwareTest::new();
        reset_host_state();
        Self {
            _firmware: firmware,
        }
    }
}

impl Drop for HostWs2812Guard {
    fn drop(&mut self) {
        reset_host_state();
        // SAFETY: resetting the mock backend proves no host DMA owns this test buffer.
        if dma_buffer().is_claimed() {
            unsafe { dma_buffer().release_after_stop() };
        }
    }
}

fn solid_bar(color: FloatOutBoyLedColor) -> FloatOutBoyLedBarConfig {
    FloatOutBoyLedBarConfig {
        primary_color: color,
        ..Default::default()
    }
}

fn enabled_config() -> FloatOutBoyLedsConfig {
    let black = solid_bar(FloatOutBoyLedColor::Black);
    FloatOutBoyLedsConfig {
        on: true,
        front: solid_bar(FloatOutBoyLedColor::Red),
        status: FloatOutBoyStatusBarConfig {
            duty_threshold_bps: 5_000,
            red_bar_percentage_bps: 2_000,
            brightness_headlights_on: crate::leds::FadeUnit::from_bps(2_000),
            brightness_headlights_off: crate::leds::FadeUnit::from_bps(5_000),
            ..Default::default()
        },
        headlights: black,
        taillights: black,
        rear: black,
        status_idle: black,
        ..Default::default()
    }
}

use crate::package::test_support::strip_of;

fn disabled_strip() -> FloatOutBoyLedStripConfig {
    strip_of(FloatOutBoyLedStripOrder::None, 0)
}

fn first_strip_hardware() -> FloatOutBoyHardwareLedsConfig {
    FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        status: disabled_strip(),
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        rear: disabled_strip(),
        ..Default::default()
    }
}

#[test]
fn ordered_strips_matches_refloat_priority_for_every_order_assignment() {
    let orders = [
        FloatOutBoyLedStripOrder::None,
        FloatOutBoyLedStripOrder::First,
        FloatOutBoyLedStripOrder::Second,
        FloatOutBoyLedStripOrder::Third,
    ];

    for status_order in orders {
        for front_order in orders {
            for rear_order in orders {
                let hardware = FloatOutBoyHardwareLedsConfig {
                    mode: FloatOutBoyLedMode::Internal,
                    status: strip_of(status_order, 2),
                    front: strip_of(front_order, 3),
                    rear: strip_of(rear_order, 5),
                    ..Default::default()
                };
                let candidates = [
                    (FloatOutBoyLedStripRole::Status, status_order, 2),
                    (FloatOutBoyLedStripRole::Front, front_order, 3),
                    (FloatOutBoyLedStripRole::Rear, rear_order, 5),
                ];
                let expected: std::vec::Vec<_> = [
                    FloatOutBoyLedStripOrder::First,
                    FloatOutBoyLedStripOrder::Second,
                    FloatOutBoyLedStripOrder::Third,
                ]
                .into_iter()
                .filter_map(|order| {
                    candidates
                        .into_iter()
                        .find(|(_, candidate, _)| *candidate == order)
                })
                .map(|(role, _, count)| (role, count))
                .collect();
                let actual: std::vec::Vec<_> = checked_layout(&hardware)
                    .into_iter()
                    .flat_map(|layout| layout.strips)
                    .flatten()
                    .map(|strip| (strip.role, strip.count.get()))
                    .collect();

                assert_eq!(actual, expected);
            }
        }
    }
}

#[test]
fn ordered_strips_ignores_disabled_counts_and_duplicate_orders() {
    let disabled = strip_of(FloatOutBoyLedStripOrder::None, u8::MAX);
    let first = strip_of(FloatOutBoyLedStripOrder::First, 2);
    let duplicate_first = FloatOutBoyLedStripConfig {
        order: FloatOutBoyLedStripOrder::First,
        count: u8::MAX,
        color_order: FloatOutBoyLedColorOrder::Grbw,
        reverse: false,
    };
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        status: first,
        front: duplicate_first,
        rear: disabled,
        ..Default::default()
    };

    assert_eq!(
        FloatOutBoyInternalLedDriver::required_pulse_count(hardware),
        Some(49)
    );
    let ordered: std::vec::Vec<_> = checked_layout(&hardware)
        .unwrap()
        .strips
        .into_iter()
        .flatten()
        .collect();
    assert_eq!(
        ordered,
        [OrderedStrip {
            role: FloatOutBoyLedStripRole::Status,
            count: core::num::NonZeroU8::new(first.count).unwrap(),
            color_order: first.color_order,
            reversed: first.reverse,
        }]
    );
}

#[test]
fn setup_builds_source_sized_zero_pulse_buffer() {
    let _guard = HostWs2812Guard::new();
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        pin: FloatOutBoyLedPin::C9,
        pin_config: FloatOutBoyLedPinConfig::NoPullup,
        status: disabled_strip(),
        front: FloatOutBoyLedStripConfig {
            order: FloatOutBoyLedStripOrder::First,
            count: 2,
            color_order: FloatOutBoyLedColorOrder::Grbw,
            reverse: false,
        },
        rear: disabled_strip(),
    };
    let mut driver = FloatOutBoyInternalLedDriver::new();

    assert!(driver.open(&hardware));

    let expected_pin = FloatOutBoyLedPin::C9
        .ws2812_pin()
        .expect("C9 resolves to TIM3_CH4");
    assert_eq!(
        host_last_setup(),
        Some((
            expected_pin,
            OutputDrive::from(FloatOutBoyLedPinConfig::NoPullup),
            65,
        ))
    );
    assert_eq!(driver.pulses()[..64], [ZERO_PULSE; 64]);
    assert_eq!(driver.pulses()[64], RESET_PULSE);
    assert!(driver.is_operational());
}

#[test]
fn reopening_after_count_change_uses_the_new_frame_size() {
    let _guard = HostWs2812Guard::new();
    let mut hardware = first_strip_hardware();
    let mut driver = FloatOutBoyInternalLedDriver::new();
    assert!(driver.open(&hardware));
    assert_eq!(host_last_setup().map(|(_, _, count)| count), Some(25));
    assert!(driver.close());

    hardware.front.count = 2;
    assert!(driver.open(&hardware));
    assert_eq!(host_last_setup().map(|(_, _, count)| count), Some(49));
    assert!(driver.close());
}

#[test]
fn setup_rejects_zero_and_out_of_range_strip_counts_without_touching_hardware() {
    let _guard = HostWs2812Guard::new();
    let zero = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        status: disabled_strip(),
        front: disabled_strip(),
        rear: disabled_strip(),
        ..Default::default()
    };
    let too_many = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        status: strip_of(FloatOutBoyLedStripOrder::First, 31),
        ..Default::default()
    };

    for hardware in [zero, too_many] {
        let mut driver = FloatOutBoyInternalLedDriver::new();
        assert!(!driver.open(&hardware));
        assert!(!driver.is_operational());
        assert!(driver.active_strip().is_none());
    }
    assert_eq!(host_setup_count(), 0);
    assert_eq!(host_teardown_count(), 0);
}

#[test]
fn paint_encodes_gamma_ordered_renderer_pixels_and_restarts_once() {
    let _guard = HostWs2812Guard::new();
    let hardware = first_strip_hardware();
    let config = enabled_config();
    let mut renderer = FloatOutBoyLedRenderer::new(hardware, config, 0.0);
    let frame = FloatOutBoyLedUpdate {
        run_state: FloatOutBoyRunState::Ready,
        battery_level: 1.0,
        ..Default::default()
    };
    for _ in 0..10 {
        renderer.update(&config, Some(&frame), VescSeconds::from_seconds(0.0));
    }
    let mut driver = FloatOutBoyInternalLedDriver::new();
    assert!(driver.active_strip().is_none());
    assert!(driver.open(&hardware));

    let active_strip = driver
        .active_strip()
        .expect("opened driver has an active strip");
    assert!(active_strip.render(&renderer));

    assert_eq!(host_restart_count(), 1);
    assert_eq!(driver.pulses()[..8], [ZERO_PULSE; 8]);
    assert_eq!(driver.pulses()[8..16], [ONE_PULSE; 8]);
    assert_eq!(driver.pulses()[16..24], [ZERO_PULSE; 8]);
    assert_eq!(driver.pulses()[24], RESET_PULSE);
}

#[test]
fn failed_setup_skips_teardown_and_successful_destroy_tears_down_once() {
    let _guard = HostWs2812Guard::new();
    let hardware = first_strip_hardware();
    let mut failed = FloatOutBoyInternalLedDriver::new();

    set_host_fail_setup(true);
    assert!(!failed.open(&hardware));
    set_host_fail_setup(false);
    assert!(failed.close());
    assert_eq!(host_teardown_count(), 0);

    let mut active = FloatOutBoyInternalLedDriver::new();
    assert!(active.open(&hardware));
    assert!(active.close());
    assert!(active.close());
    assert_eq!(host_teardown_count(), 1);
    assert!(!active.is_operational());
}

#[test]
fn failed_destroy_retains_dma_storage_and_can_retry() {
    let _guard = HostWs2812Guard::new();
    let hardware = first_strip_hardware();
    let mut driver = FloatOutBoyInternalLedDriver::new();
    assert!(driver.open(&hardware));
    let pulse_count = driver.pulses().len();

    set_host_fail_teardown(true);
    assert!(!driver.close());
    set_host_fail_teardown(false);
    assert!(!driver.is_operational());
    assert!(driver.active_strip().is_none());
    assert!(pulse_count > 0);
    assert_eq!(driver.pulses().len(), pulse_count);
    assert!(driver.close());
    assert_eq!(host_teardown_count(), 2);
    assert_eq!(driver.pulses(), []);
}

#[test]
fn paint_quiesces_before_mutating_pulses_and_faults_still_teardown() {
    let _guard = HostWs2812Guard::new();
    let hardware = first_strip_hardware();
    let config = enabled_config();
    let renderer = FloatOutBoyLedRenderer::new(hardware, config, 0.0);
    let mut driver = FloatOutBoyInternalLedDriver::new();
    assert!(driver.open(&hardware));
    let before = driver.pulses().to_vec();

    set_host_fail_quiesce(true);
    assert!(!driver.active_strip().unwrap().render(&renderer));
    set_host_fail_quiesce(false);
    assert_eq!(host_quiesce_count(), 1);
    assert_eq!(host_restart_count(), 0);
    assert_eq!(driver.pulses(), before.as_slice());
    assert!(!driver.is_operational());
    assert!(driver.active_strip().is_none());

    assert!(driver.close());
    assert!(driver.close());
    assert_eq!(host_teardown_count(), 1);
}

#[cfg(not(target_arch = "arm"))]
mod proptests {
    use super::*;
    use crate::leds::FloatOutBoyLedColorOrder;
    use proptest::prelude::*;

    fn proptest_config() -> ProptestConfig {
        ProptestConfig {
            cases: 128,
            failure_persistence: None,
            ..ProptestConfig::default()
        }
    }

    struct CountingSink(usize);

    impl vescpkg_rs::leds::PixelSink for CountingSink {
        type Error = vescpkg_rs::leds::Ws2812Error;
        fn write_wire_bytes(&mut self, bytes: &[u8]) -> Result<(), Self::Error> {
            self.0 = self.0.saturating_add(bytes.len());
            Ok(())
        }
    }

    proptest! {
        #![proptest_config(proptest_config())]

        #[test]
        fn required_pulses_match_emitted_rgb_and_rgbw_pulses(
            pixel_count in 1_u8..=30,
            order_index in 0_u8..4,
            colors in prop::collection::vec(any::<[u8; 4]>(), 0..=30),
        ) {
            let order = match order_index {
                0 => FloatOutBoyLedColorOrder::Grb,
                1 => FloatOutBoyLedColorOrder::Grbw,
                2 => FloatOutBoyLedColorOrder::Rgb,
                _ => FloatOutBoyLedColorOrder::Wrgb,
            };
            let unused_strip = FloatOutBoyLedStripConfig {
                order: FloatOutBoyLedStripOrder::None,
                count: 0,
                color_order: order,
                reverse: false,
            };
            let strip = FloatOutBoyLedStripConfig {
                order: FloatOutBoyLedStripOrder::First,
                count: pixel_count,
                color_order: order,
                reverse: false,
            };
            let hardware = FloatOutBoyHardwareLedsConfig {
                mode: FloatOutBoyLedMode::Internal,
                status: unused_strip,
                front: strip,
                rear: unused_strip,
                ..Default::default()
            };
            let renderer = FloatOutBoyLedRenderer::new(hardware, enabled_config(), 0.0);
            let required = FloatOutBoyInternalLedDriver::required_pulse_count(hardware);
            prop_assert!(required.is_some(), "valid strip configuration must fit the pulse buffer");
            let required = required.expect("checked above");
            let strips = super::checked_layout(&hardware).unwrap().strips;
            let mut sink = CountingSink(0);
            prop_assert!(super::super::encode(&strips, &renderer, &mut sink).is_ok());

            let channel_count = match order {
                FloatOutBoyLedColorOrder::Grb | FloatOutBoyLedColorOrder::Rgb => 3,
                FloatOutBoyLedColorOrder::Grbw | FloatOutBoyLedColorOrder::Wrgb => 4,
            };
            let expected = usize::from(pixel_count) * channel_count * 8 + 1;
            prop_assert_eq!(required, expected);
            prop_assert_eq!(sink.0 * 8 + 1, expected);

            let emitted_data_pulses: usize = colors.iter().take(usize::from(pixel_count))
                .map(|rgba| rgba.iter().take(channel_count).map(|_| 8_usize).sum::<usize>())
                .sum();
            prop_assert!(emitted_data_pulses <= usize::from(pixel_count) * channel_count * 8);
        }
    }
}
