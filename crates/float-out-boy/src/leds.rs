//! Float Out Boy LED support types, Refloat configuration, and 30 Hz strip
//! animation renderer.
//!
//! This module deliberately owns FOB-specific LED configuration and Refloat
//! parity rendering. Generic WS2812 drivers and reusable integer patterns live
//! in [`vescpkg_rs::leds`]. Raw config field packing stays at package/config
//! boundaries.

mod config;
mod hardware;
#[cfg(any(test, feature = "alloc"))]
mod renderer;
#[cfg(any(test, feature = "alloc"))]
mod strip_frame;

pub use self::config::{
    FadeUnit, FloatOutBoyLedAnimationMode, FloatOutBoyLedBarConfig, FloatOutBoyLedColor,
    FloatOutBoyLedColorOrder, FloatOutBoyLedMode, FloatOutBoyLedPin, FloatOutBoyLedPinConfig,
    FloatOutBoyLedRuntimeStatus, FloatOutBoyLedStripConfig, FloatOutBoyLedStripOrder,
    FloatOutBoyLedTransition, FloatOutBoyLedTravelDirection, FloatOutBoyLedUpdate,
    FloatOutBoyLedsConfig,
};
#[cfg(test)]
pub use self::config::{FloatOutBoyLiftedLedsConfig, FloatOutBoyStatusBarConfig};
pub use self::hardware::FloatOutBoyHardwareLedsConfig;
#[cfg(any(test, feature = "alloc"))]
pub use self::renderer::FloatOutBoyLedRenderer;
#[cfg(any(test, feature = "alloc"))]
pub use self::strip_frame::FloatOutBoyLedStripFrame;

#[cfg(any(test, feature = "alloc"))]
use self::config::color_pixel;
#[cfg(test)]
use self::renderer::{build_cipher_map, select_front_rear_bars};
#[cfg(test)]
use self::strip_frame::{Q8_ONE, blend_pixel_q8, map_strip_index, refloat_hue_to_pixel};
#[cfg(any(test, feature = "alloc"))]
use self::strip_frame::{mul_q8, red_bar_count_u8, refloat_random};

#[cfg(any(test, feature = "alloc"))]
pub(crate) use palette::MAX_LED_STRIP_PIXELS;
#[cfg(any(test, feature = "alloc"))]
use palette::{
    COLOR_BATTERY, COLOR_BATTERY_CURRENT, COLOR_CONFIRM, COLOR_DUTY, COLOR_FOOTPAD,
    COLOR_LOW_BATTERY, COLOR_MOTOR_CURRENT, COLOR_RED, COLOR_RED_BAR, LedPixel,
    MAX_LED_STRIP_PIXELS_U8, finite_or_zero, pack_rgb, pack_rgbw,
};
#[cfg(any(test, feature = "alloc"))]
mod palette {
    // Refloat's internal LED setup accepts at most 30 front, rear, or status
    // pixels; keeping only that physical bound avoids oversized scratch frames on
    // the firmware startup stack.
    pub(super) const MAX_LED_STRIP_PIXELS_U8: u8 = 30;
    pub(crate) const MAX_LED_STRIP_PIXELS: usize = 30;

    /// Packed pixel color in `0xWWRRGGBB` byte order (`to_be_bytes()` yields `[w, r, g, b]`).
    pub(crate) type LedPixel = u32;

    pub(super) const fn pack_rgb(red: u8, green: u8, blue: u8) -> LedPixel {
        u32::from_be_bytes([0, red, green, blue])
    }

    pub(super) const fn pack_rgbw(red: u8, green: u8, blue: u8, white: u8) -> LedPixel {
        u32::from_be_bytes([white, red, green, blue])
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn finite_or_zero(value: f32) -> f32 {
        if value.is_finite() { value } else { 0.0 }
    }

    pub(super) const COLOR_RED_BAR: LedPixel = pack_rgb(0xff, 0x38, 0x28);
    pub(super) const COLOR_LOW_BATTERY: LedPixel = pack_rgb(0xff, 0x50, 0x38);
    pub(super) const COLOR_BATTERY: LedPixel = pack_rgb(0x90, 0x90, 0x90);
    pub(super) const COLOR_DUTY: LedPixel = pack_rgb(0xff, 0xb0, 0x30);
    pub(super) const COLOR_MOTOR_CURRENT: LedPixel = pack_rgb(0xff, 0x50, 0x90);
    pub(super) const COLOR_BATTERY_CURRENT: LedPixel = pack_rgb(0, 0xff, 0x80);
    pub(super) const COLOR_FOOTPAD: LedPixel = pack_rgb(0, 0xc0, 0xff);
    pub(super) const COLOR_CONFIRM: LedPixel = pack_rgb(0xa0, 0x40, 0xff);
    pub(super) const COLOR_RED: LedPixel = pack_rgb(0xff, 0, 0);
}

#[cfg(test)]
mod renderer_tests;
