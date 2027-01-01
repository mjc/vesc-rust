//! Allocation-free per-strip pixel buffer and Q0.8 SWAR integer strip
//! rasterizers backed by [`vescpkg_rs::leds`].

use core::num::{NonZeroU8, NonZeroU32};
use vesc_math::DivConst;
#[cfg(test)]
use vescpkg_rs::Ratio;
use vescpkg_rs::leds::{Color, Footpads, Pattern, PixelContext, tri_wave};

use super::{
    COLOR_BATTERY, COLOR_CONFIRM, COLOR_FOOTPAD, COLOR_LOW_BATTERY, COLOR_RED, COLOR_RED_BAR,
    FloatOutBoyLedAnimationMode, FloatOutBoyLedBarConfig, FloatOutBoyLedTransition, LedPixel,
    MAX_LED_STRIP_PIXELS, MAX_LED_STRIP_PIXELS_U8, color_pixel, pack_rgb,
};

/// Full unity weight (`1.0`) in Q0.8 fixed-point (`0..=256`).
pub(super) const Q8_ONE: u16 = 256;

/// Quantize a normalized `0.0..=1.0` float to Q0.8 `0..=256` (rounded half-up,
/// NaN -> 0). Dyadic fractions (`0.0`, `0.25`, `0.5`, `0.75`, `1.0`) are exact.
#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn ratio_f32_to_q8(value: f32) -> u16 {
    // The saturating conversion maps negative values and NaN to zero.
    let raw = crate::protocol::saturating_trunc_f32_to_u32(value * 256.0 + 0.5);
    let [lo, hi, ..] = raw.min(u32::from(Q8_ONE)).to_le_bytes();
    u16::from_le_bytes([lo, hi])
}

#[inline]
fn q8_to_u8(value: u16) -> u8 {
    if value >= Q8_ONE {
        u8::MAX
    } else {
        value.to_le_bytes()[0]
    }
}

#[inline]
pub(super) fn mul_q8(a: u16, b: u16) -> u16 {
    let raw = u32::from(a).wrapping_mul(u32::from(b)).wrapping_add(128) >> 8;
    let [b0, b1, ..] = raw.to_le_bytes();
    u16::from_le_bytes([b0, b1])
}

#[inline]
fn lerp_q8(from: u16, to: u16, t: u16) -> u16 {
    let t = if t > Q8_ONE { Q8_ONE } else { t };
    let inv = Q8_ONE.wrapping_sub(t);
    let raw = u32::from(from)
        .wrapping_mul(u32::from(inv))
        .wrapping_add(u32::from(to).wrapping_mul(u32::from(t)))
        .wrapping_add(128)
        >> 8;
    let [b0, b1, ..] = raw.to_le_bytes();
    u16::from_le_bytes([b0, b1])
}

/// Branchless Q0.8 (`0..=256`) SWAR scale (rounded half-up) + blend (truncated)
/// across all four packed `0xWWRRGGBB` channels, matching Refloat's channel
/// rounding with zero lane bleed (`255 * 256 + 128 = 65,408 <= u16::MAX`) and
/// zero division.
#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn blend_pixel_q8(
    original: LedPixel,
    target: LedPixel,
    brightness: u16,
    blend: u16,
) -> LedPixel {
    let b = u32::from(brightness.min(Q8_ONE));
    let a = u32::from(blend.min(Q8_ONE));
    let s_lo = ((target & 0x00ff_00ff)
        .wrapping_mul(b)
        .wrapping_add(0x0080_0080)
        >> 8)
        & 0x00ff_00ff;
    let s_hi = (((target >> 8) & 0x00ff_00ff)
        .wrapping_mul(b)
        .wrapping_add(0x0080_0080)
        >> 8)
        & 0x00ff_00ff;
    let inv = 256_u32.wrapping_sub(a);
    let lo = ((original & 0x00ff_00ff)
        .wrapping_mul(inv)
        .wrapping_add(s_lo.wrapping_mul(a))
        >> 8)
        & 0x00ff_00ff;
    let hi = ((original >> 8) & 0x00ff_00ff)
        .wrapping_mul(inv)
        .wrapping_add(s_hi.wrapping_mul(a))
        & 0xff00_ff00;
    lo | hi
}

#[inline]
fn blend_colors_q8(first: LedPixel, second: LedPixel, blend: u16) -> LedPixel {
    blend_pixel_q8(first, second, Q8_ONE, blend)
}

pub(super) const fn map_strip_index(index: usize, len: usize, reverse: bool) -> usize {
    if reverse {
        // Out-of-range indices wrap outside the active slice.
        len.wrapping_sub(1).wrapping_sub(index)
    } else {
        index
    }
}

pub(super) fn red_bar_count_u8(pixel_count: u8, red_bps: u16) -> u8 {
    u32::from(pixel_count)
        .wrapping_mul(u32::from(red_bps))
        .wrapping_add(5_000)
        .div_const::<10_000>()
        .to_le_bytes()[0]
}

pub(super) const fn refloat_random(seed: u32) -> u32 {
    seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223)
}

/// Smooth periodic Q0.8 (`0..=256`) wave over a 2.0-second cycle (`0` at 0.0,
/// `128` at 0.5, `256` at 1.0) using integer cubic smoothstep `t^2 * (3 - 2t)`.
#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn smooth_wave_q8(time: f32) -> u16 {
    let phase =
        crate::protocol::saturating_trunc_f32_to_u32(time.abs() * 128.0 + 0.5).to_le_bytes()[0];
    let tri = if phase <= 0x80 {
        u32::from(phase) << 1
    } else {
        u32::from(0_u8.wrapping_sub(phase)) << 1
    };
    let sq = (tri.wrapping_mul(tri).wrapping_add(128)) >> 8;
    let factor = 768_u32.wrapping_sub(tri << 1);
    let out = (sq.wrapping_mul(factor).wrapping_add(128)) >> 8;
    let [b0, b1, ..] = out.to_le_bytes();
    u16::from_le_bytes([b0, b1])
}

#[inline]
pub(super) const fn refloat_hue_to_pixel(hue: u8) -> LedPixel {
    Color::from_hsv(hue, u8::MAX).to_wwrrggbb()
}

fn transition_target(bar: &FloatOutBoyLedBarConfig) -> LedPixel {
    color_pixel(match bar.animation_mode {
        FloatOutBoyLedAnimationMode::Solid => bar.primary_color,
        FloatOutBoyLedAnimationMode::Fade
        | FloatOutBoyLedAnimationMode::Pulse
        | FloatOutBoyLedAnimationMode::Strobe
        | FloatOutBoyLedAnimationMode::KnightRider
        | FloatOutBoyLedAnimationMode::Felony
        | FloatOutBoyLedAnimationMode::RainbowCycle
        | FloatOutBoyLedAnimationMode::RainbowFade
        | FloatOutBoyLedAnimationMode::RainbowRoll => bar.secondary_color,
    })
}

/// Allocation-free packed pixels (`0xWWRRGGBB`) for one configured internal LED strip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FloatOutBoyLedStripFrame {
    pub(super) count: u8,
    pub(super) pixels: [LedPixel; MAX_LED_STRIP_PIXELS],
}

pub(super) struct NonEmptyStrip<'a> {
    frame: &'a mut FloatOutBoyLedStripFrame,
    count: NonZeroU8,
}

impl Default for FloatOutBoyLedStripFrame {
    fn default() -> Self {
        Self::new(0)
    }
}

impl FloatOutBoyLedStripFrame {
    /// Build a cleared frame for one strip length (clamped to [`MAX_LED_STRIP_PIXELS`]).
    #[must_use]
    pub const fn new(count: u8) -> Self {
        let count = if count > MAX_LED_STRIP_PIXELS_U8 {
            MAX_LED_STRIP_PIXELS_U8
        } else {
            count
        };
        Self {
            count,
            pixels: [0; MAX_LED_STRIP_PIXELS],
        }
    }

    /// Initialize an empty cleared frame directly in place.
    pub(crate) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(FloatOutBoyLedStripFrame {
            zeroed {
                count: vescpkg_rs::pin_init::zeroed(),
                pixels: vescpkg_rs::pin_init::zeroed(),
            }
        })
    }

    /// Reset pixel count and clear the active pixels in place.
    pub(crate) fn reset(&mut self, count: u8) {
        self.count = count.min(MAX_LED_STRIP_PIXELS_U8);
        self.pixels_mut().fill(0);
    }

    /// Return the active pixel count (at most [`MAX_LED_STRIP_PIXELS`]).
    #[must_use]
    pub(crate) fn len(&self) -> usize {
        usize::from(self.count)
    }

    #[inline]
    pub(super) fn non_empty_strip(&mut self) -> Option<NonEmptyStrip<'_>> {
        Some(NonEmptyStrip {
            count: NonZeroU8::new(self.count)?,
            frame: self,
        })
    }

    /// Return the active logical pixels in packed `0xWWRRGGBB` format.
    #[must_use]
    pub(crate) fn pixels(&self) -> &[LedPixel] {
        self.pixels.get(..self.len()).unwrap_or_default()
    }

    /// Emit the requested number of pixels in wire order, padding with black.
    pub(crate) fn physical_pixels(
        &self,
        count: usize,
        reversed: bool,
    ) -> impl Iterator<Item = LedPixel> {
        let active = self.pixels();
        let first = map_strip_index(0, active.len(), reversed);
        let step = if reversed { usize::MAX } else { 1 };
        core::iter::successors(Some(first), move |i| Some(i.wrapping_add(step)))
            .take(count)
            .map(move |i| active.get(i).copied().unwrap_or(0))
    }

    #[cfg(test)]
    pub(crate) fn physical_pixel(&self, index: usize, reversed: bool) -> LedPixel {
        self.physical_pixels(self.len(), reversed)
            .nth(index)
            .unwrap_or(0)
    }

    pub(super) fn pixels_mut(&mut self) -> &mut [LedPixel] {
        let len = self.len();
        self.pixels.get_mut(..len).unwrap_or_default()
    }

    /// Paint one status progress bar over this strip using Q8.8 fixed-point.
    #[cfg(test)]
    pub(super) fn render_status_progress(
        &mut self,
        value: Ratio,
        color: LedPixel,
        red_end_count: u8,
        reverse: bool,
        brightness: u16,
        blend: u16,
    ) {
        if let Some(mut strip) = self.non_empty_strip() {
            strip.render_status_progress_raw(
                f32::from(strip.count()) * value.as_ratio(),
                color,
                red_end_count,
                reverse,
                brightness,
                blend,
            );
        }
    }

    /// Paint Refloat's disabled red pulse.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn render_disabled_q8(&mut self, brightness: u16, time: f32) {
        if let Some(mut strip) = self.non_empty_strip() {
            strip.render_pulse_shape(COLOR_RED, 0, brightness, time * 0.5, true);
        }
    }

    pub(super) fn render_bar_q8(
        &mut self,
        bar: &FloatOutBoyLedBarConfig,
        brightness: u16,
        time: f32,
    ) {
        if let Some(mut strip) = self.non_empty_strip() {
            strip.render_bar_q8(bar, brightness, time);
        }
    }

    /// Render one transition over the existing source frame.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn render_transition_inner(
        &mut self,
        transition: FloatOutBoyLedTransition,
        progress: f32,
        cipher_map: &[u8],
        from: (super::config::FloatOutBoyLedColor, u16),
        to_bar: &FloatOutBoyLedBarConfig,
        fade_q8: u16,
    ) {
        let (from_primary_color, from_b) = from;
        let to_b = to_bar.brightness.to_q8();
        let target = transition_target(to_bar);
        match transition {
            FloatOutBoyLedTransition::Fade | FloatOutBoyLedTransition::FadeOutIn => {
                let (pixel, blend, b_progress) = if transition == FloatOutBoyLedTransition::Fade {
                    let blend = ratio_f32_to_q8(progress.midpoint(1.0));
                    (target, blend, blend)
                } else if progress <= 0.0 {
                    let blend = ratio_f32_to_q8(progress + 1.0);
                    (0, blend, blend)
                } else {
                    let p = ratio_f32_to_q8(progress);
                    (blend_colors_q8(0, target, p), Q8_ONE, p)
                };
                let brightness = mul_q8(lerp_q8(from_b, to_b, b_progress), fade_q8);
                self.render_target_q8(pixel, brightness, blend);
            }
            FloatOutBoyLedTransition::Cipher | FloatOutBoyLedTransition::MonoCipher => {
                self.render_cipher(
                    transition,
                    progress,
                    cipher_map,
                    color_pixel(from_primary_color),
                    mul_q8(from_b.midpoint(to_b), fade_q8),
                    mul_q8(to_b, fade_q8),
                    target,
                );
            }
        }
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "avoids staging a full FloatOutBoyLedBarConfig copy on the ARM stack"
    )]
    fn render_cipher(
        &mut self,
        transition: FloatOutBoyLedTransition,
        progress: f32,
        cipher_map: &[u8],
        from_primary: LedPixel,
        mid_brightness: u16,
        target_brightness: u16,
        target: LedPixel,
    ) {
        let len_i16 = i16::from(self.count);
        let stop = crate::protocol::saturating_trunc_f32_to_i16(progress * f32::from(self.count));

        for index in 1_i16.saturating_sub(len_i16)..=stop.min(0) {
            let source_index = usize::from(index.saturating_neg().to_le_bytes()[0]);
            let target_index = usize::from(cipher_map.get(source_index).copied().unwrap_or(0));
            let random_seed = u32::from(source_index.saturating_add(target_index).to_le_bytes()[0]);
            let random = refloat_random(random_seed).to_le_bytes()[0];
            let pixel = if refloat_random(random_seed.wrapping_add(17)) & 7 < 3 {
                0
            } else if transition == FloatOutBoyLedTransition::MonoCipher {
                // Map 0..=255 into Q0.8 0..=256 (rounding half-up: r + (r >> 7)).
                let blend = u16::from(random).wrapping_add(u16::from(random >> 7));
                blend_colors_q8(from_primary, target, blend)
            } else {
                let white = (refloat_random(random_seed.wrapping_add(23)) & 127).to_le_bytes()[0]
                    .wrapping_add(80);
                refloat_hue_to_pixel(random) | pack_rgb(white, white, white)
            };
            self.render_pixel_q8(target_index, pixel, mid_brightness, Q8_ONE);
        }
        if stop > 0 {
            let settled = usize::from(stop.to_le_bytes()[0]);
            for &target_u8 in cipher_map.iter().take(settled) {
                self.render_pixel_q8(usize::from(target_u8), target, target_brightness, Q8_ONE);
            }
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn render_pixel_q8(&mut self, index: usize, target: LedPixel, brightness: u16, blend: u16) {
        if let Some(pixel) = self.pixels.get_mut(index) {
            *pixel = blend_pixel_q8(*pixel, target, brightness, blend);
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn render_target_q8(&mut self, target: LedPixel, brightness: u16, blend: u16) {
        let pixels = self.pixels_mut();
        if blend == Q8_ONE {
            pixels.fill(blend_pixel_q8(0, target, brightness, Q8_ONE));
        } else {
            for pixel in pixels {
                *pixel = blend_pixel_q8(*pixel, target, brightness, blend);
            }
        }
    }
}

impl NonEmptyStrip<'_> {
    pub(super) const fn count(&self) -> u8 {
        self.count.get()
    }

    pub(super) fn fade_to_black(&mut self, brightness: u16, blend: u16) {
        self.frame.render_target_q8(0, brightness, blend);
    }

    pub(super) fn render_footpads_q8(
        &mut self,
        left_q8: u16,
        right_q8: u16,
        reverse_roles: bool,
        brightness: u16,
        blend: u16,
    ) {
        let (left_q8, right_q8) = if reverse_roles {
            (right_q8, left_q8)
        } else {
            (left_q8, right_q8)
        };
        let eff_blend = blend.min(left_q8.max(right_q8));
        let footpads = Footpads::new(
            q8_to_u8(left_q8),
            q8_to_u8(right_q8),
            Color::from_wwrrggbb(COLOR_FOOTPAD),
        )
        .with_inner_dim();
        for (idx, slot) in self.frame.pixels_mut().iter_mut().enumerate() {
            let color = footpads.sample(PixelContext {
                pos: idx.to_le_bytes()[0],
                len: self.count.get(),
                phase: 0,
            });
            *slot = blend_pixel_q8(*slot, color.to_wwrrggbb(), brightness, eff_blend);
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn render_status_progress_raw(
        &mut self,
        progress: f32,
        color: LedPixel,
        red_end_count: u8,
        reverse: bool,
        brightness: u16,
        blend: u16,
    ) {
        let count = self.count.get();
        let q8 = crate::protocol::saturating_trunc_f32_to_u32(progress * 256.0);
        let [frac, offset, ..] = q8.to_le_bytes();
        // Leading pixel is scaled to 70% (`179 / 256`) of its fractional fill.
        let remaining = mul_q8(u16::from(frac), 179);
        let red_offset = count.saturating_sub(red_end_count);

        for index in 0..count {
            let (target, dim) = if index <= offset {
                let target = if index >= red_offset {
                    COLOR_RED_BAR
                } else {
                    color
                };
                (target, if index == offset { remaining } else { Q8_ONE })
            } else {
                (0, Q8_ONE)
            };
            self.frame.render_pixel_q8(
                map_strip_index(usize::from(index), usize::from(count), reverse),
                target,
                mul_q8(brightness, dim),
                blend,
            );
        }
    }

    pub(super) fn render_battery_status(
        &mut self,
        battery: f32,
        red_count: u8,
        reverse: bool,
        current_time: f32,
        brightness: u16,
        blend: u16,
    ) {
        let progress = f32::from(self.count.get()) * battery;
        let color = if progress <= f32::from(red_count) {
            COLOR_RED_BAR
        } else {
            COLOR_BATTERY
        };
        self.render_status_progress_raw(progress, color, 0, reverse, brightness, blend);

        if progress <= 1.0 {
            let index = map_strip_index(0, usize::from(self.count()), reverse);
            // 0.15 + 0.85 * wave in Q0.8 => 38 + mul_q8(218, wave)
            let blink = 38_u16.wrapping_add(mul_q8(218, smooth_wave_q8(current_time * 2.0)));
            self.frame
                .render_pixel_q8(index, COLOR_LOW_BATTERY, mul_q8(brightness, blink), blend);
        }
    }

    /// Paint Refloat's status-confirm pulse over this strip using integer fixed-point math.
    pub(super) fn render_confirmation_q8(&mut self, brightness: u16, progress: f32) {
        let p_q10 = u32::from(ratio_f32_to_q8(progress)) << 2;
        let blend_raw = (p_q10.min(1024_u32.saturating_sub(p_q10)).wrapping_mul(17) >> 2).min(256);
        let shifted = p_q10.saturating_sub(61).min(963);
        let pulse_lin = shifted
            .min(963_u32.saturating_sub(shifted))
            .wrapping_mul(817)
            >> 8;
        let pulse_tri = pulse_lin.min(2048_u32.saturating_sub(pulse_lin));
        let pulse = (pulse_tri.wrapping_mul(pulse_tri).wrapping_add(2048)) >> 12;

        let len_q8 = u32::from(self.count.get()) << 8;
        // `0.1 + 0.275 * (1 - pulse) = 0.375 - 0.275 * pulse` (`3/8` exact, `282/1024 = 0.2754`).
        let offset_q8 = ((len_q8.wrapping_mul(3)) >> 3)
            .saturating_sub(((len_q8.wrapping_mul(282) >> 10).wrapping_mul(pulse)) >> 8);
        let [b0, b1, ..] = blend_raw.to_le_bytes();
        self.render_feathered_pulse_q8(
            offset_q8,
            Q8_ONE,
            0,
            COLOR_CONFIRM,
            brightness,
            u16::from_le_bytes([b0, b1]),
        );
    }

    /// Render one bar animation using Q0.8 SWAR color math and HSV rainbows.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn render_bar_q8(
        &mut self,
        bar: &FloatOutBoyLedBarConfig,
        brightness_q8: u16,
        time: f32,
    ) {
        let time = time * bar.speed();
        let primary = color_pixel(bar.primary_color);
        let secondary = color_pixel(bar.secondary_color);
        let target = match bar.animation_mode {
            FloatOutBoyLedAnimationMode::Felony => {
                return self.render_felony(primary, secondary, brightness_q8, time);
            }
            FloatOutBoyLedAnimationMode::RainbowCycle => {
                let step = crate::protocol::saturating_trunc_f32_to_u32(time * 10.0)
                    .rem_const::<10>()
                    .to_le_bytes()[0];
                refloat_hue_to_pixel(step.wrapping_mul(25))
            }
            FloatOutBoyLedAnimationMode::RainbowFade => {
                let hue =
                    crate::protocol::saturating_trunc_f32_to_u32(time * 256.0).to_le_bytes()[0];
                refloat_hue_to_pixel(hue)
            }
            FloatOutBoyLedAnimationMode::RainbowRoll => {
                let offset =
                    crate::protocol::saturating_trunc_f32_to_u32(time * 256.0).to_le_bytes()[0];
                let count = NonZeroU32::from(self.count);
                for index in 0..self.count.get() {
                    let delta = (u32::from(index).wrapping_mul(255) / count).to_le_bytes()[0];
                    let hue = offset.wrapping_add(delta);
                    self.frame.render_pixel_q8(
                        usize::from(index),
                        refloat_hue_to_pixel(hue),
                        brightness_q8,
                        Q8_ONE,
                    );
                }
                return;
            }
            FloatOutBoyLedAnimationMode::Pulse => {
                return self.render_pulse_shape(primary, secondary, brightness_q8, time, false);
            }
            FloatOutBoyLedAnimationMode::KnightRider => {
                return self.render_knight_rider(primary, secondary, brightness_q8, time);
            }
            FloatOutBoyLedAnimationMode::Solid => primary,
            FloatOutBoyLedAnimationMode::Fade => {
                blend_colors_q8(secondary, primary, smooth_wave_q8(time))
            }
            FloatOutBoyLedAnimationMode::Strobe => {
                if crate::protocol::saturating_trunc_f32_to_u32(time) & 1 != 0 {
                    secondary
                } else {
                    primary
                }
            }
        };
        self.frame.render_target_q8(target, brightness_q8, Q8_ONE);
    }

    fn render_feathered_pulse_q8(
        &mut self,
        offset_q8: u32,
        fade_q8: u16,
        from: LedPixel,
        to: LedPixel,
        brightness: u16,
        blend: u16,
    ) {
        // `feather = len * 0.25`, so `1 / feather` in Q8.8 is `1024 / len` (rounded half-up).
        let count = self.count.get();
        let count_u32 = u32::from(count);
        let inv_feather_q8 = 1024_u32.wrapping_add(count_u32 >> 1) / NonZeroU32::from(self.count);
        let len_q8 = count_u32 << 8;
        for index in 0..count {
            let idx_q8 = u32::from(index) << 8;
            let d_lo = idx_q8.wrapping_add(256).saturating_sub(offset_q8);
            let d_hi = len_q8.saturating_sub(offset_q8).saturating_sub(idx_q8);
            let pos = d_lo.min(d_hi);
            let raw_t = (pos.wrapping_mul(inv_feather_q8).wrapping_add(128) >> 8).min(256);
            let [t0, t1, ..] = raw_t.to_le_bytes();
            let t = mul_q8(u16::from_le_bytes([t0, t1]), fade_q8);
            self.frame.render_pixel_q8(
                usize::from(index),
                blend_colors_q8(from, to, t),
                brightness,
                blend,
            );
        }
    }

    fn render_pulse_shape(
        &mut self,
        primary: LedPixel,
        secondary: LedPixel,
        brightness: u16,
        time: f32,
        disabled: bool,
    ) {
        let len_q8 = u32::from(self.count.get()) << 8;
        let progress = u32::from(smooth_wave_q8(time));
        let time_q8 = crate::protocol::saturating_trunc_f32_to_u32(time * 256.0);
        let (length_q8, fade_q8) = if disabled {
            let fade = if time_q8 < 512 {
                let [b0, b1, ..] = (time_q8 >> 1).to_le_bytes();
                u16::from_le_bytes([b0, b1])
            } else {
                Q8_ONE
            };
            (len_q8.div_const::<6>(), fade)
        } else {
            let fade = if time_q8 < 171 {
                let [b0, b1, ..] = ((time_q8.wrapping_mul(384)) >> 8).min(256).to_le_bytes();
                u16::from_le_bytes([b0, b1])
            } else {
                Q8_ONE
            };
            ((len_q8.wrapping_mul(77)) >> 8, fade)
        };
        let offset_q8 = (length_q8.wrapping_mul(256_u32.saturating_sub(progress))) >> 8;
        self.render_feathered_pulse_q8(offset_q8, fade_q8, secondary, primary, brightness, Q8_ONE);
    }

    fn render_knight_rider(
        &mut self,
        primary: LedPixel,
        secondary: LedPixel,
        brightness: u16,
        time: f32,
    ) {
        // Integer triangle-bounce scan adapted from ferrous-wheel-lcm's KnightRider/PersonalScan.
        let phase =
            crate::protocol::saturating_trunc_f32_to_u32(time.max(0.0) * 90.0).to_le_bytes()[0];
        let head_q8 =
            u32::from(tri_wave(phase)).wrapping_mul(u32::from(self.count.get().saturating_sub(1)));
        let tail = NonZeroU32::MIN.saturating_add(u32::from(self.count.get().div_const::<3>()));
        let fade_step = 256_u32 / tail;
        let backlight = if time > 0.43 { 20_u32 } else { 0 };
        for index in 0..self.count.get() {
            let dist_q8 = (u32::from(index) << 8).abs_diff(head_q8);
            let weight = 256_u32
                .saturating_sub((dist_q8.wrapping_mul(fade_step)) >> 8)
                .max(backlight);
            let [b0, b1, ..] = weight.to_le_bytes();
            self.frame.render_pixel_q8(
                usize::from(index),
                blend_colors_q8(secondary, primary, u16::from_le_bytes([b0, b1])),
                brightness,
                Q8_ONE,
            );
        }
    }

    fn render_felony(
        &mut self,
        primary: LedPixel,
        secondary: LedPixel,
        brightness: u16,
        time: f32,
    ) {
        let phase_slot =
            crate::protocol::saturating_trunc_f32_to_u32(time.max(0.0) * 20.0).rem_const::<3>();
        let stop = self.count.get() >> 1;
        let start = stop.saturating_add(self.count.get() & 1);
        let (left_color, right_color) = match phase_slot {
            0 => (primary, 0),
            1 => (0, secondary),
            _ => (secondary, primary),
        };
        for index in 0..self.count.get() {
            let target = if index < stop {
                left_color
            } else if index >= start {
                right_color
            } else {
                0
            };
            self.frame
                .render_pixel_q8(usize::from(index), target, brightness, Q8_ONE);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{COLOR_CONFIRM, COLOR_RED, FloatOutBoyLedStripFrame, Q8_ONE};

    #[test]
    fn empty_strip_renderers_leave_the_backing_pixels_untouched() {
        let mut frame = FloatOutBoyLedStripFrame::new(0);
        frame.pixels.fill(0x1234_5678);
        let before = frame.pixels;
        assert!(frame.non_empty_strip().is_none());
        frame.render_cipher(
            super::FloatOutBoyLedTransition::Cipher,
            1.0,
            &[0],
            0,
            Q8_ONE,
            Q8_ONE,
            COLOR_RED,
        );
        frame.render_disabled_q8(Q8_ONE, 1.0);
        assert_eq!(frame.pixels, before);
    }

    #[test]
    fn one_pixel_strip_renders_full_disabled_and_confirmation_colors() {
        let mut frame = FloatOutBoyLedStripFrame::new(1);
        frame.render_disabled_q8(Q8_ONE, 4.0);
        assert_eq!(frame.pixels(), [COLOR_RED]);
        frame
            .non_empty_strip()
            .expect("one pixel")
            .render_confirmation_q8(Q8_ONE, 0.5);
        assert_eq!(frame.pixels(), [COLOR_CONFIRM]);
    }
}
