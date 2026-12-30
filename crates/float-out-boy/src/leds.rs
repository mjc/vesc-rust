//! Float Out Boy LED support types, Refloat configuration, and 30 Hz strip
//! animation renderer.
//!
//! This module deliberately owns FOB-specific LED configuration and Refloat
//! parity rendering. Generic WS2812 drivers and reusable integer patterns live
//! in [`vescpkg_rs::leds`]. Raw config field packing stays at package/config
//! boundaries.

mod config;
mod hardware;
mod renderer;
mod strip_frame;

pub use self::config::{
    FloatOutBoyLedAnimationMode, FloatOutBoyLedBarConfig, FloatOutBoyLedColor,
    FloatOutBoyLedColorOrder, FloatOutBoyLedMode, FloatOutBoyLedPin, FloatOutBoyLedPinConfig,
    FloatOutBoyLedRuntimeStatus, FloatOutBoyLedStripConfig, FloatOutBoyLedStripOrder,
    FloatOutBoyLedTransition, FloatOutBoyLedTravelDirection, FloatOutBoyLedUpdate,
    FloatOutBoyLedsConfig,
};
#[cfg(test)]
pub use self::config::{FloatOutBoyLiftedLedsConfig, FloatOutBoyStatusBarConfig};
pub use self::hardware::FloatOutBoyHardwareLedsConfig;
pub use self::renderer::FloatOutBoyLedRenderer;
pub use self::strip_frame::FloatOutBoyLedStripFrame;

use self::config::color_pixel;
#[cfg(test)]
use self::renderer::{build_cipher_map, select_front_rear_bars};
#[cfg(test)]
use self::strip_frame::{
    Q8_ONE, blend_pixel_q8, map_strip_index, ratio_to_q8, refloat_hue_to_pixel,
};
use self::strip_frame::{red_bar_count_u8, refloat_random};

/// Fixed-point normalized fade/brightness weight in `0..=30_000` (`1.0 = 30_000`).
///
/// Using `30_000` makes every Refloat 30 Hz slew step (`3/30 = 3_000`,
/// `10/30 = 10_000`, `5/30 = 5_000`), every dyadic fraction (`0.25`, `0.5`,
/// `0.75`), and every XML `raw / 10_000` ratio an exact integer without float
/// slewing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
#[repr(transparent)]
pub(super) struct FadeUnit {
    raw: u16,
}

impl FadeUnit {
    pub(super) const ZERO: Self = Self { raw: 0 };
    pub(super) const FULL: Self = Self { raw: 30_000 };
    pub(super) const LED_STEP: Self = Self { raw: 3_000 };
    pub(super) const SENSOR_STEP: Self = Self { raw: 10_000 };
    pub(super) const UTILIZATION_STEP: Self = Self { raw: 5_000 };

    pub(super) fn zeroed_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(FadeUnit {
            zeroed {
                raw: vescpkg_rs::pin_init::zeroed(),
            }
        })
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn from_ratio(ratio: vescpkg_rs::Ratio) -> Self {
        let raw = crate::protocol::saturating_trunc_f32_to_u32(ratio.as_ratio() * 30_000.0 + 0.5);
        let [b0, b1, ..] = raw.min(30_000).to_le_bytes();
        Self {
            raw: u16::from_le_bytes([b0, b1]),
        }
    }

    #[inline]
    pub(super) const fn from_bool(on: bool) -> Self {
        if on { Self::FULL } else { Self::ZERO }
    }

    #[inline]
    pub(super) const fn is_zero(self) -> bool {
        self.raw == 0
    }

    #[inline]
    pub(super) const fn is_full(self) -> bool {
        self.raw >= Self::FULL.raw
    }

    #[inline]
    pub(super) const fn complement(self) -> Self {
        Self {
            raw: Self::FULL.raw.saturating_sub(self.raw),
        }
    }

    #[inline]
    pub(super) const fn min(self, rhs: Self) -> Self {
        if self.raw < rhs.raw { self } else { rhs }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn slew_toward(&mut self, target: Self, step: Self) {
        self.raw = if self.raw < target.raw {
            self.raw.saturating_add(step.raw).min(target.raw)
        } else {
            self.raw.saturating_sub(step.raw).max(target.raw)
        };
    }

    /// Convert to Q0.8 (`0..=256`, exact half-up rounding, no runtime division).
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn to_q8(self) -> u16 {
        use vesc_math::DivConst;
        let raw = ((u32::from(self.raw) << 8).wrapping_add(15_000)).div_const::<30_000>();
        let [b0, b1, ..] = raw.to_le_bytes();
        u16::from_le_bytes([b0, b1])
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn mul_to_q8(self, rhs: Self) -> u16 {
        use vesc_math::DivConst;
        let prod = u32::from(self.raw)
            .wrapping_mul(u32::from(rhs.raw))
            .wrapping_add(15_000)
            .div_const::<30_000>();
        let [b0, b1, ..] = prod.to_le_bytes();
        Self {
            raw: u16::from_le_bytes([b0, b1]),
        }
        .to_q8()
    }

    #[cfg(test)]
    pub(super) const fn raw(self) -> u16 {
        self.raw
    }
}

// Refloat's internal LED setup accepts at most 30 front, rear, or status
// pixels; keeping only that physical bound avoids oversized scratch frames on
// the firmware startup stack.
const MAX_LED_STRIP_PIXELS_U8: u8 = 30;
pub(crate) const MAX_LED_STRIP_PIXELS: usize = 30;

/// Packed pixel color in `0xWWRRGGBB` byte order (`to_be_bytes()` yields `[w, r, g, b]`).
pub(crate) type LedPixel = u32;

const fn pack_rgb(red: u8, green: u8, blue: u8) -> LedPixel {
    u32::from_be_bytes([0, red, green, blue])
}

const fn pack_rgbw(red: u8, green: u8, blue: u8, white: u8) -> LedPixel {
    u32::from_be_bytes([white, red, green, blue])
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn finite_or_zero(value: f32) -> f32 {
    if value.is_finite() { value } else { 0.0 }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn clamp_ratio(value: f32) -> vescpkg_rs::Ratio {
    vescpkg_rs::Ratio::clamped(value)
}

const COLOR_RED_BAR: LedPixel = pack_rgb(0xff, 0x38, 0x28);
const COLOR_LOW_BATTERY: LedPixel = pack_rgb(0xff, 0x50, 0x38);
const COLOR_BATTERY: LedPixel = pack_rgb(0x90, 0x90, 0x90);
const COLOR_DUTY: LedPixel = pack_rgb(0xff, 0xb0, 0x30);
const COLOR_MOTOR_CURRENT: LedPixel = pack_rgb(0xff, 0x50, 0x90);
const COLOR_BATTERY_CURRENT: LedPixel = pack_rgb(0, 0xff, 0x80);
const COLOR_FOOTPAD: LedPixel = pack_rgb(0, 0xc0, 0xff);
const COLOR_CONFIRM: LedPixel = pack_rgb(0xa0, 0x40, 0xff);
const COLOR_RED: LedPixel = pack_rgb(0xff, 0, 0);

#[cfg(test)]
mod renderer_tests;
