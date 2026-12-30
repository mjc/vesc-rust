//! Allocation-free per-strip pixel buffer and Refloat bar/status/transition
//! rasterizers.

use vesc_math::DivConst;
use vescpkg_rs::Ratio;

#[cfg(test)]
use super::FloatOutBoyLedColorOrder;
use super::{
    COLOR_BATTERY, COLOR_CONFIRM, COLOR_FOOTPAD, COLOR_LOW_BATTERY, COLOR_RED, COLOR_RED_BAR,
    FloatOutBoyLedAnimationMode, FloatOutBoyLedBarConfig, FloatOutBoyLedTransition, LedPixel,
    MAX_LED_STRIP_PIXELS, MAX_LED_STRIP_PIXELS_U8, color_pixel, pack_rgb,
};

pub(super) fn blend_pixel(
    original: LedPixel,
    target: LedPixel,
    brightness: f32,
    blend: f32,
) -> LedPixel {
    let blend = Ratio::clamped(blend).as_ratio();
    if blend <= 0.0 {
        return original;
    }
    let brightness = Ratio::clamped(brightness).as_ratio();
    let orig = original.to_be_bytes();
    let tgt = target.to_be_bytes();
    let out = core::array::from_fn(|index| {
        let target_ch = tgt.get(index).copied().unwrap_or_default();
        let scaled =
            crate::protocol::saturating_trunc_f32_to_u8(f32::from(target_ch) * brightness + 0.5);
        if blend >= 1.0 {
            return scaled;
        }
        let orig_ch = orig.get(index).copied().unwrap_or_default();
        crate::protocol::saturating_trunc_f32_to_u8(
            f32::from(scaled) * blend + f32::from(orig_ch) * (1.0 - blend),
        )
    });
    u32::from_be_bytes(out)
}

pub(super) fn blend_colors(first: LedPixel, second: LedPixel, blend: f32) -> LedPixel {
    if blend.is_nan() {
        return 0;
    }
    blend_pixel(first, second, 1.0, blend)
}

pub(super) const fn map_strip_index(index: usize, len: usize, reverse: bool) -> usize {
    if reverse {
        len.saturating_sub(index).saturating_sub(1)
    } else {
        index
    }
}

pub(super) fn red_bar_count(pixel_count: u8, red_percentage: Ratio) -> usize {
    usize::from(crate::protocol::saturating_trunc_f32_to_u8(
        vesc_math::round(f32::from(pixel_count) * red_percentage.as_ratio()),
    ))
}

pub(super) fn refloat_random(seed: u32) -> u32 {
    seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223)
}

pub(super) fn refloat_cosine_progress(time: f32) -> f32 {
    let rounded = vesc_math::round(time);
    let mut x = (time - rounded) * core::f32::consts::PI;
    x *= x;
    let cosine = 2.5 * x / (x + core::f32::consts::PI * core::f32::consts::PI);
    let rounded = crate::protocol::saturating_trunc_f32_to_u32(rounded);
    if rounded.checked_rem(2) == Some(1) {
        1.0 - cosine
    } else {
        cosine
    }
}

pub(super) fn refloat_hue_to_pixel(hue: u8) -> LedPixel {
    const RGB: &[u8; 256 * 3] = include_bytes!(concat!(env!("OUT_DIR"), "/rainbow.rgb"));
    let [red, green, blue] = RGB
        .as_chunks::<3>()
        .0
        .get(usize::from(hue))
        .copied()
        .unwrap_or_default();
    pack_rgb(red, green, blue)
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

    pub(super) fn render_footpads(
        &mut self,
        left: Ratio,
        right: Ratio,
        reverse_roles: bool,
        brightness: f32,
        blend: f32,
    ) {
        let len = self.len();
        if len == 0 {
            return;
        }
        let offset = len.div_ceil(2).saturating_sub(1);
        let right_offset = len.saturating_sub(offset).saturating_sub(1);
        let (left, right) = if reverse_roles {
            (right.as_ratio(), left.as_ratio())
        } else {
            (left.as_ratio(), right.as_ratio())
        };
        let eff_blend = blend.min(left.max(right));

        for index in 0..len {
            let mut dim = 0.0_f32;
            if left > 0.0 && index <= offset {
                dim = if index == offset { 0.6 * left } else { left };
            }
            if right > 0.0 && index >= right_offset {
                let right_dim = if index == right_offset {
                    0.6 * right
                } else {
                    right
                };
                dim = dim.max(right_dim);
            }
            self.render_pixel_blended(index, COLOR_FOOTPAD, brightness * dim, eff_blend);
        }
    }

    /// Paint one Refloat status progress bar over this strip.
    ///
    /// When `red_end_count > 0`, the top `red_end_count` LEDs render in the red
    /// warning color; callers using a full-bar warning (low battery) pass the
    /// warning color directly with `red_end_count = 0`.
    pub(super) fn render_status_progress(
        &mut self,
        value: Ratio,
        color: LedPixel,
        red_end_count: usize,
        reverse: bool,
        brightness: f32,
        blend: f32,
    ) {
        let len = self.len();
        let progress = f32::from(self.count) * value.as_ratio();
        let offset = usize::from(crate::protocol::saturating_trunc_f32_to_u8(progress));
        let remaining = (progress - vesc_math::floor(progress)) * 0.7;
        let red_offset = len.saturating_sub(red_end_count);

        for index in 0..len {
            let (target, dim) = if index <= offset {
                let target = if index >= red_offset {
                    COLOR_RED_BAR
                } else {
                    color
                };
                (target, if index == offset { remaining } else { 1.0 })
            } else {
                (0, 1.0)
            };
            self.render_pixel_blended(
                map_strip_index(index, len, reverse),
                target,
                brightness * dim,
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
        brightness: f32,
        blend: f32,
    ) {
        let len_float = f32::from(self.count);
        let progress = len_float * battery.as_ratio();
        let floor_progress = vesc_math::floor(progress);
        let ceil_progress = if progress > floor_progress {
            floor_progress + 1.0
        } else {
            floor_progress
        };
        let red_count = red_bar_count(self.count, red_percentage);
        let low_battery =
            usize::from(crate::protocol::saturating_trunc_f32_to_u8(ceil_progress)) <= red_count;
        let color = if low_battery {
            COLOR_RED_BAR
        } else {
            COLOR_BATTERY
        };
        self.render_status_progress(battery, color, 0, reverse, brightness, blend);

        let len = self.len();
        if self.count == 0 || battery.as_ratio() > 1.0 / len_float {
            return;
        }
        let index = if reverse { len.saturating_sub(1) } else { 0 };
        let blink = 0.15 + 0.85 * refloat_cosine_progress(current_time * 2.0);
        self.render_pixel_blended(index, COLOR_LOW_BATTERY, brightness * blink, blend);
    }

    /// Paint Refloat's disabled red pulse.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub fn render_disabled(&mut self, brightness: Ratio, time: f32) {
        self.render_pulse_shape(COLOR_RED, 0, brightness, time / 2.0, 3.0);
    }

    /// Paint Refloat's status-confirm pulse over this strip.
    pub fn render_confirmation(&mut self, brightness: Ratio, progress: f32) {
        let len_float = f32::from(self.count);
        let progress = progress.min(1.0);
        let blend_time = 0.06;
        let blend = if progress <= blend_time {
            progress / blend_time
        } else if progress >= 1.0 - blend_time {
            (1.0 - progress) / blend_time
        } else {
            1.0
        };
        let period = 1.0 - blend_time;
        let half_period = period * 0.5;
        let progress = (progress - blend_time).min(period);
        let mut pulse = if progress <= half_period {
            progress / half_period * 1.5
        } else {
            (period - progress) / half_period * 1.5
        };
        if pulse > 1.0 {
            pulse = 2.0 - pulse;
        }
        pulse *= pulse;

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
            Ratio::clamped(blend),
        );
    }

    /// Render one currently implemented Refloat bar animation.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub fn render_bar(&mut self, bar: &FloatOutBoyLedBarConfig, brightness: Ratio, time: f32) {
        let time = time * bar.speed();
        let target = match bar.animation_mode {
            FloatOutBoyLedAnimationMode::Felony => {
                return self.render_felony(bar, brightness, time);
            }
            FloatOutBoyLedAnimationMode::RainbowCycle => {
                let step = crate::protocol::saturating_trunc_f32_to_u8(vesc_math::fmod(
                    time.max(0.0) * 10.0,
                    10.0,
                ))
                .rem_const::<10>();
                let hue = crate::protocol::saturating_trunc_f32_to_u8(f32::from(step) * 25.5);
                refloat_hue_to_pixel(hue)
            }
            FloatOutBoyLedAnimationMode::RainbowFade => {
                let hue =
                    crate::protocol::saturating_trunc_f32_to_u8(vesc_math::fmod(time, 1.0) * 255.0);
                refloat_hue_to_pixel(hue)
            }
            FloatOutBoyLedAnimationMode::RainbowRoll => {
                if self.count == 0 {
                    return;
                }
                let len_float = f32::from(self.count);
                let offset = vesc_math::fmod(time, 1.0) * 255.0;
                let brightness = brightness.as_ratio();
                for index in 0..self.len() {
                    let index_u8 = u8::try_from(index).unwrap_or_default();
                    let raw_hue = 255.0 / len_float * f32::from(index_u8) + offset;
                    let hue = crate::protocol::saturating_trunc_f32_to_u8(vesc_math::fmod(
                        raw_hue.max(0.0),
                        256.0,
                    ));
                    self.render_pixel_blended(index, refloat_hue_to_pixel(hue), brightness, 1.0);
                }
                return;
            }
            FloatOutBoyLedAnimationMode::Pulse => {
                return self.render_pulse_shape(
                    color_pixel(bar.primary_color),
                    color_pixel(bar.secondary_color),
                    brightness,
                    time,
                    5.0,
                );
            }
            FloatOutBoyLedAnimationMode::KnightRider => {
                return self.render_knight_rider(bar, brightness, time);
            }
            FloatOutBoyLedAnimationMode::Solid => color_pixel(bar.primary_color),
            FloatOutBoyLedAnimationMode::Fade => blend_colors(
                color_pixel(bar.secondary_color),
                color_pixel(bar.primary_color),
                refloat_cosine_progress(time),
            ),
            FloatOutBoyLedAnimationMode::Strobe => {
                let color = if vesc_math::fmod(time, 2.0) >= 1.0 {
                    bar.secondary_color
                } else {
                    bar.primary_color
                };
                color_pixel(color)
            }
        };
        self.render_target(target, brightness, Ratio::FULL);
    }

    /// Render one Refloat transition over the existing source frame.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub fn render_transition(
        &mut self,
        transition: FloatOutBoyLedTransition,
        progress: f32,
        cipher_map: &[u8],
        from_bar: &FloatOutBoyLedBarConfig,
        to_bar: &FloatOutBoyLedBarConfig,
        on_off_fade: Ratio,
    ) {
        match transition {
            FloatOutBoyLedTransition::Fade => {
                let blend = Ratio::clamped(progress.midpoint(1.0));
                let brightness = from_bar
                    .brightness
                    .lerp(to_bar.brightness, blend.as_ratio())
                    * on_off_fade;
                self.render_target(transition_target(to_bar), brightness, blend);
            }
            FloatOutBoyLedTransition::FadeOutIn => {
                let (target, blend, brightness_progress) = if progress <= 0.0 {
                    let blend = Ratio::clamped(progress + 1.0);
                    (0, blend, blend.as_ratio())
                } else {
                    (
                        blend_colors(0, transition_target(to_bar), progress),
                        Ratio::FULL,
                        progress,
                    )
                };
                let brightness = from_bar
                    .brightness
                    .lerp(to_bar.brightness, brightness_progress)
                    * on_off_fade;
                self.render_target(target, brightness, blend);
            }
            FloatOutBoyLedTransition::Cipher | FloatOutBoyLedTransition::MonoCipher => {
                self.render_cipher(
                    transition,
                    progress,
                    cipher_map,
                    from_bar,
                    to_bar,
                    on_off_fade,
                );
            }
        }
    }

    fn render_cipher(
        &mut self,
        transition: FloatOutBoyLedTransition,
        progress: f32,
        cipher_map: &[u8],
        from_bar: &FloatOutBoyLedBarConfig,
        to_bar: &FloatOutBoyLedBarConfig,
        on_off_fade: Ratio,
    ) {
        let len = self.len();
        if len == 0 {
            return;
        }

        let len_i16 = i16::try_from(len).unwrap_or_default();
        let stop = crate::protocol::saturating_trunc_f32_to_i16(progress * f32::from(len_i16));
        let target = transition_target(to_bar);
        let mid_brightness =
            (from_bar.brightness.lerp(to_bar.brightness, 0.5) * on_off_fade).as_ratio();
        let target_brightness = (to_bar.brightness * on_off_fade).as_ratio();
        let from_primary = color_pixel(from_bar.primary_color);

        for index in 1_i16.saturating_sub(len_i16)..=stop {
            let (target_index, pixel, brightness) = if index <= 0 {
                let source_index = usize::try_from(index.saturating_neg()).unwrap_or_default();
                let target_index =
                    usize::from(cipher_map.get(source_index).copied().unwrap_or_default());
                let random_seed =
                    u32::try_from(source_index.saturating_add(target_index)).unwrap_or_default();
                let random = u8::try_from(refloat_random(random_seed) % 256).unwrap_or_default();
                let pixel = if refloat_random(random_seed.wrapping_add(17)) % 8 < 3 {
                    0
                } else if transition == FloatOutBoyLedTransition::MonoCipher {
                    blend_colors(from_primary, target, f32::from(random) / 256.0)
                } else {
                    let white = u8::try_from(
                        (refloat_random(random_seed.wrapping_add(23)) % 128).wrapping_add(80),
                    )
                    .unwrap_or_default();
                    refloat_hue_to_pixel(random) | pack_rgb(white, white, white)
                };
                (target_index, pixel, mid_brightness)
            } else {
                let offset = usize::try_from(index.saturating_sub(1)).unwrap_or_default();
                (
                    usize::from(cipher_map.get(offset).copied().unwrap_or_default()),
                    target,
                    target_brightness,
                )
            };
            self.render_pixel_blended(target_index, pixel, brightness, 1.0);
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn render_pixel_blended(
        &mut self,
        index: usize,
        target: LedPixel,
        brightness: f32,
        blend: f32,
    ) {
        if let Some(pixel) = self.pixels.get_mut(index) {
            *pixel = blend_pixel(*pixel, target, brightness, blend);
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
        brightness: Ratio,
        blend: Ratio,
    ) {
        let len = self.len();
        let len_float = f32::from(self.count);
        let brightness = brightness.as_ratio();
        let blend = blend.as_ratio();
        for index in 0..len {
            let index_float = f32::from(u8::try_from(index).unwrap_or_default());
            let distance = (index_float - offset + 1.0).min(len_float - offset - index_float);
            let target = blend_colors(from, to, (distance / feather).clamp(0.0, 1.0) * fade);
            self.render_pixel_blended(index, target, brightness, blend);
        }
    }

    fn render_pulse_shape(
        &mut self,
        primary: LedPixel,
        secondary: LedPixel,
        brightness: Ratio,
        time: f32,
        center_divisor: f32,
    ) {
        let len_float = f32::from(self.count);
        if len_float == 0.0 {
            return;
        }
        let progress = refloat_cosine_progress(time);
        let center = len_float / center_divisor;
        let length = len_float / 2.0 - center;
        let offset = length * (1.0 - progress);
        let feather = len_float / 4.0;
        let ratio = center / length;
        let fade = if time < ratio { time / ratio } else { 1.0 };
        self.render_feathered_pulse(
            offset,
            feather,
            fade,
            secondary,
            primary,
            brightness,
            Ratio::FULL,
        );
    }

    fn render_knight_rider(&mut self, bar: &FloatOutBoyLedBarConfig, brightness: Ratio, time: f32) {
        if self.count == 0 {
            return;
        }
        let len_float = f32::from(self.count);
        let tail = f32::from(self.count.div_const::<3>().saturating_add(1));
        let time = time * 0.7;
        let backlight = if time > 0.3 { 0.08 } else { 0.0 };
        let first = len_float * vesc_math::fmod(time, 2.0) - 0.5 * len_float - 1.0;
        let second = 1.5 * len_float - len_float * vesc_math::fmod(time - 1.0, 2.0);
        let primary = color_pixel(bar.primary_color);
        let secondary = color_pixel(bar.secondary_color);
        let brightness = brightness.as_ratio();
        for index in 0..self.len() {
            let pixel_index = index;
            let index = f32::from(u8::try_from(pixel_index).unwrap_or_default());
            let trail_blend = |position, direction| {
                let distance = direction * (position - index);
                if (0.0..=tail).contains(&distance) {
                    (tail - distance) / tail
                } else if distance > -1.0 && distance < 0.0 {
                    distance + 1.0
                } else {
                    backlight
                }
            };
            let blend = trail_blend(first, 1.0_f32).max(trail_blend(second, -1.0));
            self.render_pixel_blended(
                pixel_index,
                blend_colors(secondary, primary, blend),
                brightness,
                1.0,
            );
        }
    }

    fn render_felony(&mut self, bar: &FloatOutBoyLedBarConfig, brightness: Ratio, time: f32) {
        let phase = vesc_math::fmod(time, 0.15);
        let len = self.len();
        let stop = len / 2;
        let start = stop.saturating_add(len & 1);
        let primary = color_pixel(bar.primary_color);
        let secondary = color_pixel(bar.secondary_color);
        let brightness = brightness.as_ratio();
        for index in 0..len {
            let target = if phase < 0.05 {
                if index < stop { primary } else { 0 }
            } else if phase < 0.1 {
                if index >= start { secondary } else { 0 }
            } else if index < stop {
                secondary
            } else if index >= start {
                primary
            } else {
                0
            };
            self.render_pixel_blended(index, target, brightness, 1.0);
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn render_target(&mut self, target: LedPixel, brightness: Ratio, blend: Ratio) {
        let brightness = brightness.as_ratio();
        let blend = blend.as_ratio();
        for pixel in self.pixels_mut() {
            *pixel = blend_pixel(*pixel, target, brightness, blend);
        }
    }
}
