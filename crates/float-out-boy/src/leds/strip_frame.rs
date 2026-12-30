//! Allocation-free per-strip pixel buffer and Q0.8 SWAR integer strip
//! rasterizers backed by [`vescpkg_rs::leds`].

use vesc_math::DivConst;
use vescpkg_rs::Ratio;
use vescpkg_rs::leds::{Color, Footpads, Pattern, PixelContext};

#[cfg(test)]
use super::FloatOutBoyLedColorOrder;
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
    if value.is_nan() || value <= 0.0 {
        0
    } else {
        let raw = crate::protocol::saturating_trunc_f32_to_u32(value.min(1.0) * 256.0 + 0.5);
        let [b0, b1, ..] = raw.to_le_bytes();
        u16::from_le_bytes([b0, b1])
    }
}

#[inline]
pub(super) fn ratio_to_q8(ratio: Ratio) -> u16 {
    ratio_f32_to_q8(ratio.as_ratio())
}

#[inline]
const fn q8_to_u8(value: u16) -> u8 {
    if value >= Q8_ONE {
        u8::MAX
    } else {
        value.to_le_bytes()[0]
    }
}

#[inline]
fn mul_q8(a: u16, b: u16) -> u16 {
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

#[cfg(test)]
pub(super) fn blend_colors(first: LedPixel, second: LedPixel, blend: f32) -> LedPixel {
    if blend.is_nan() {
        return 0;
    }
    blend_pixel_q8(first, second, Q8_ONE, ratio_f32_to_q8(blend))
}

#[inline]
fn blend_colors_q8(first: LedPixel, second: LedPixel, blend: u16) -> LedPixel {
    blend_pixel_q8(first, second, Q8_ONE, blend)
}

pub(super) const fn map_strip_index(index: usize, len: usize, reverse: bool) -> usize {
    if reverse {
        len.saturating_sub(index).saturating_sub(1)
    } else {
        index
    }
}

pub(super) fn red_bar_count_u8(pixel_count: u8, red_percentage: Ratio) -> u8 {
    crate::protocol::saturating_trunc_f32_to_u8(
        f32::from(pixel_count) * red_percentage.as_ratio() + 0.5,
    )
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

    /// Reset pixel count and clear the entire frame in place.
    pub(crate) fn reset(&mut self, count: u8) {
        self.count = count.min(MAX_LED_STRIP_PIXELS_U8);
        self.pixels.fill(0);
    }

    /// Return the active pixel count (at most [`MAX_LED_STRIP_PIXELS`]).
    #[must_use]
    pub(crate) fn len(&self) -> usize {
        usize::from(self.count)
    }

    /// Return the active logical pixels in packed `0xWWRRGGBB` format.
    #[cfg(test)]
    #[must_use]
    pub(crate) fn pixels(&self) -> &[LedPixel] {
        self.pixels.get(..self.len()).unwrap_or_default()
    }

    /// Return one packed `0xWWRRGGBB` pixel in physical strip order, or `0` if out of bounds.
    #[must_use]
    pub(crate) fn physical_pixel(&self, index: usize, reversed: bool) -> LedPixel {
        let len = self.len();
        if index >= len {
            return 0;
        }
        self.pixels
            .get(map_strip_index(index, len, reversed))
            .copied()
            .unwrap_or(0)
    }

    /// Gamma-correct (`round(c^2 / 255)`) and reorder one packed `0xWWRRGGBB` pixel for a physical strip.
    #[cfg(test)]
    #[must_use]
    pub(crate) fn color_channels(
        pixel: LedPixel,
        order: FloatOutBoyLedColorOrder,
    ) -> ([u8; 4], usize) {
        let [white, red, green, blue] = pixel.to_be_bytes().map(|c| vesc_math::scale_u8(c, c));
        match order {
            FloatOutBoyLedColorOrder::Grb => ([green, red, blue, 0], 3),
            FloatOutBoyLedColorOrder::Grbw => ([green, red, blue, white], 4),
            FloatOutBoyLedColorOrder::Rgb => ([red, green, blue, 0], 3),
            FloatOutBoyLedColorOrder::Wrgb => ([white, red, green, blue], 4),
        }
    }

    pub(super) fn pixels_mut(&mut self) -> &mut [LedPixel] {
        let len = self.len();
        self.pixels.get_mut(..len).unwrap_or_default()
    }

    fn blend_pattern(&mut self, pattern: &impl Pattern, phase: u8, brightness: u16, blend: u16) {
        let len = self.count;
        for (idx, slot) in self.pixels_mut().iter_mut().enumerate() {
            let color = pattern.sample(PixelContext {
                pos: idx.to_le_bytes()[0],
                len,
                phase,
            });
            *slot = blend_pixel_q8(*slot, color.to_wwrrggbb(), brightness, blend);
        }
    }

    pub(super) fn render_footpads(
        &mut self,
        left: Ratio,
        right: Ratio,
        reverse_roles: bool,
        brightness: u16,
        blend: u16,
    ) {
        if self.count == 0 {
            return;
        }
        let (left_q8, right_q8) = if reverse_roles {
            (ratio_to_q8(right), ratio_to_q8(left))
        } else {
            (ratio_to_q8(left), ratio_to_q8(right))
        };
        let eff_blend = blend.min(left_q8.max(right_q8));
        let footpads = Footpads::new(
            q8_to_u8(left_q8),
            q8_to_u8(right_q8),
            Color::from_wwrrggbb(COLOR_FOOTPAD),
        )
        .with_inner_dim();
        self.blend_pattern(&footpads, 0, brightness, eff_blend);
    }

    /// Paint one status progress bar over this strip using Q8.8 fixed-point.
    pub(super) fn render_status_progress(
        &mut self,
        value: Ratio,
        color: LedPixel,
        red_end_count: u8,
        reverse: bool,
        brightness: u16,
        blend: u16,
    ) {
        let count = self.count;
        let q8 = crate::protocol::saturating_trunc_f32_to_u32(
            f32::from(count) * value.as_ratio() * 256.0,
        );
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
            self.render_pixel_q8(
                map_strip_index(usize::from(index), usize::from(count), reverse),
                target,
                mul_q8(brightness, dim),
                blend,
            );
        }
    }

    pub(super) fn render_battery_status(
        &mut self,
        battery: Ratio,
        red_percentage: Ratio,
        reverse: bool,
        current_time: f32,
        brightness: u16,
        blend: u16,
    ) {
        let len_float = f32::from(self.count);
        let progress = len_float * battery.as_ratio();
        let red_count = red_bar_count_u8(self.count, red_percentage);
        let color = if progress <= f32::from(red_count) {
            COLOR_RED_BAR
        } else {
            COLOR_BATTERY
        };
        self.render_status_progress(battery, color, 0, reverse, brightness, blend);

        if self.count == 0 || progress > 1.0 {
            return;
        }
        let index = if reverse {
            usize::from(self.count.saturating_sub(1))
        } else {
            0
        };
        // 0.15 + 0.85 * wave in Q0.8 => 38 + mul_q8(218, wave)
        let blink = 38_u16.wrapping_add(mul_q8(218, smooth_wave_q8(current_time * 2.0)));
        self.render_pixel_q8(index, COLOR_LOW_BATTERY, mul_q8(brightness, blink), blend);
    }

    /// Paint Refloat's disabled red pulse.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub fn render_disabled(&mut self, brightness: Ratio, time: f32) {
        self.render_pulse_shape(COLOR_RED, 0, ratio_to_q8(brightness), time * 0.5, 3.0);
    }

    /// Paint Refloat's status-confirm pulse over this strip.
    #[cfg(test)]
    pub fn render_confirmation(&mut self, brightness: Ratio, progress: f32) {
        self.render_confirmation_q8(ratio_to_q8(brightness), progress);
    }

    pub(super) fn render_confirmation_q8(&mut self, brightness: u16, progress: f32) {
        let len_float = f32::from(self.count);
        let progress = progress.min(1.0);
        let blend_time = 0.06;
        let blend = (progress.min(1.0 - progress) / blend_time).min(1.0);
        let period = 1.0 - blend_time;
        let half_period = period * 0.5;
        let progress = (progress - blend_time).min(period);
        let pulse_lin = progress.min(period - progress) / half_period * 1.5;
        let pulse = pulse_lin.min(2.0 - pulse_lin);
        let pulse = pulse * pulse;

        let sides = len_float * 0.1;
        let center = len_float * 0.125;
        let length = len_float * 0.5 - sides - center;
        let offset = sides + length * (1.0 - pulse);
        let feather = len_float * 0.25;
        self.render_feathered_pulse(
            offset,
            feather,
            1.0,
            0,
            COLOR_CONFIRM,
            brightness,
            ratio_f32_to_q8(blend),
        );
    }

    /// Render one bar animation using Q0.8 SWAR color math and HSV rainbows.
    #[cfg(test)]
    pub fn render_bar(&mut self, bar: &FloatOutBoyLedBarConfig, brightness: Ratio, time: f32) {
        self.render_bar_q8(bar, ratio_to_q8(brightness), time);
    }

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
                let step = crate::protocol::saturating_trunc_f32_to_u32(time.max(0.0) * 10.0)
                    .rem_const::<10>()
                    .to_le_bytes()[0];
                refloat_hue_to_pixel(step.wrapping_mul(25))
            }
            FloatOutBoyLedAnimationMode::RainbowFade => {
                let hue = crate::protocol::saturating_trunc_f32_to_u32(time.max(0.0) * 256.0)
                    .to_le_bytes()[0];
                refloat_hue_to_pixel(hue)
            }
            FloatOutBoyLedAnimationMode::RainbowRoll => {
                if self.count == 0 {
                    return;
                }
                let offset = crate::protocol::saturating_trunc_f32_to_u32(time.max(0.0) * 256.0)
                    .to_le_bytes()[0];
                let step = 255.0 / f32::from(self.count);
                for index in 0..self.count {
                    let delta =
                        crate::protocol::saturating_trunc_f32_to_u8(step * f32::from(index));
                    let hue = offset.wrapping_add(delta);
                    self.render_pixel_q8(
                        usize::from(index),
                        refloat_hue_to_pixel(hue),
                        brightness_q8,
                        Q8_ONE,
                    );
                }
                return;
            }
            FloatOutBoyLedAnimationMode::Pulse => {
                return self.render_pulse_shape(primary, secondary, brightness_q8, time, 5.0);
            }
            FloatOutBoyLedAnimationMode::KnightRider => {
                return self.render_knight_rider(primary, secondary, brightness_q8, time);
            }
            FloatOutBoyLedAnimationMode::Solid => primary,
            FloatOutBoyLedAnimationMode::Fade => {
                blend_colors_q8(secondary, primary, smooth_wave_q8(time))
            }
            FloatOutBoyLedAnimationMode::Strobe => {
                if crate::protocol::saturating_trunc_f32_to_u32(time.max(0.0)) & 1 != 0 {
                    secondary
                } else {
                    primary
                }
            }
        };
        self.render_target_q8(target, brightness_q8, Q8_ONE);
    }

    /// Render one transition over the existing source frame.
    #[cfg(test)]
    pub fn render_transition(
        &mut self,
        transition: FloatOutBoyLedTransition,
        progress: f32,
        cipher_map: &[u8],
        from_bar: &FloatOutBoyLedBarConfig,
        to_bar: &FloatOutBoyLedBarConfig,
        on_off_fade: Ratio,
    ) {
        self.render_transition_inner(
            transition,
            progress,
            cipher_map,
            (from_bar.primary_color, from_bar.brightness),
            to_bar,
            on_off_fade,
        );
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn render_transition_inner(
        &mut self,
        transition: FloatOutBoyLedTransition,
        progress: f32,
        cipher_map: &[u8],
        from: (super::config::FloatOutBoyLedColor, Ratio),
        to_bar: &FloatOutBoyLedBarConfig,
        on_off_fade: Ratio,
    ) {
        let (from_primary_color, from_brightness) = from;
        let from_b = ratio_to_q8(from_brightness);
        let to_b = ratio_to_q8(to_bar.brightness);
        let fade_q8 = ratio_to_q8(on_off_fade);
        let target = transition_target(to_bar);
        match transition {
            FloatOutBoyLedTransition::Fade => {
                let blend = ratio_f32_to_q8(progress.midpoint(1.0));
                let brightness = mul_q8(lerp_q8(from_b, to_b, blend), fade_q8);
                self.render_target_q8(target, brightness, blend);
            }
            FloatOutBoyLedTransition::FadeOutIn => {
                let (pixel, blend, b_progress) = if progress <= 0.0 {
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
        if self.count == 0 {
            return;
        }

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
            for _ in cipher_map.len()..settled {
                self.render_pixel_q8(0, target, target_brightness, Q8_ONE);
            }
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn render_pixel_q8(&mut self, index: usize, target: LedPixel, brightness: u16, blend: u16) {
        if let Some(pixel) = self.pixels.get_mut(index) {
            *pixel = blend_pixel_q8(*pixel, target, brightness, blend);
        }
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "shared feathered-pulse helper for confirmation and pulse animations"
    )]
    fn render_feathered_pulse(
        &mut self,
        offset: f32,
        feather: f32,
        fade: f32,
        from: LedPixel,
        to: LedPixel,
        brightness: u16,
        blend: u16,
    ) {
        let len_float = f32::from(self.count);
        for index in 0..self.count {
            let index_float = f32::from(index);
            let distance = (index_float - offset + 1.0).min(len_float - offset - index_float);
            let t = ratio_f32_to_q8((distance / feather).clamp(0.0, 1.0) * fade);
            self.render_pixel_q8(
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
        center_divisor: f32,
    ) {
        let len_float = f32::from(self.count);
        if len_float == 0.0 {
            return;
        }
        let progress = f32::from(smooth_wave_q8(time)) / 256.0;
        let center = len_float / center_divisor;
        let length = len_float * 0.5 - center;
        let offset = length * (1.0 - progress);
        let feather = len_float * 0.25;
        let ratio = center / length;
        let fade = if time < ratio { time / ratio } else { 1.0 };
        self.render_feathered_pulse(
            offset, feather, fade, secondary, primary, brightness, Q8_ONE,
        );
    }

    fn render_knight_rider(
        &mut self,
        primary: LedPixel,
        secondary: LedPixel,
        brightness: u16,
        time: f32,
    ) {
        if self.count == 0 {
            return;
        }
        let len_float = f32::from(self.count);
        let tail = f32::from(self.count.div_const::<3>().saturating_add(1));
        let time = time * 0.7;
        let backlight = if time > 0.3 { 0.08 } else { 0.0 };
        let first = len_float * vesc_math::fmod(time, 2.0) - 0.5 * len_float - 1.0;
        let second = 1.5 * len_float - len_float * vesc_math::fmod(time - 1.0, 2.0);
        for index in 0..self.count {
            let idx_f = f32::from(index);
            let mut blend = backlight;
            for distance in [first - idx_f, idx_f - second] {
                let candidate = if distance >= 0.0 && distance <= tail {
                    (tail - distance) / tail
                } else if distance > -1.0 && distance < 0.0 {
                    distance + 1.0
                } else {
                    backlight
                };
                blend = blend.max(candidate);
            }
            self.render_pixel_q8(
                usize::from(index),
                blend_colors_q8(secondary, primary, ratio_f32_to_q8(blend)),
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
        let stop = self.count >> 1;
        let start = stop.saturating_add(self.count & 1);
        let (left_color, right_color) = match phase_slot {
            0 => (primary, 0),
            1 => (0, secondary),
            _ => (secondary, primary),
        };
        for index in 0..self.count {
            let target = if index < stop {
                left_color
            } else if index >= start {
                right_color
            } else {
                0
            };
            self.render_pixel_q8(usize::from(index), target, brightness, Q8_ONE);
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn render_target_q8(&mut self, target: LedPixel, brightness: u16, blend: u16) {
        for pixel in self.pixels_mut() {
            *pixel = blend_pixel_q8(*pixel, target, brightness, blend);
        }
    }
}
