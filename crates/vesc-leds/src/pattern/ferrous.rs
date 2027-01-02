//! Ferrous Wheel signature procedural shaders (pure integer, Cortex-M0 and
//! Cortex-M4 safe).

use core::num::{NonZeroU8, NonZeroU32};

use crate::pattern::{Gradient, Pattern, PixelContext, clamp_u8_u16, s4_pos, sq, tri_wave};
use crate::pixel::Color;

/// Shared palette for `Temper`, `Interference`, `EddyCurrent`, and `Weld`,
/// stored in `[blue, green, red]` order to match [`Color`]'s little-endian
/// `0x00RRGGBB` byte layout for zero-swap Thumb-1 blending.
const PAL_BGR: [[u8; 3]; 13] = [
    [20, 6, 4],      // 0: deep midnight background
    [179, 242, 255], // 1: temper white-gold
    [26, 142, 255],  // 2: temper amber / weld spark
    [105, 50, 201],  // 3: temper plum
    [187, 43, 51],   // 4: temper indigo
    [255, 120, 73],  // 5: temper cool echo blue
    [253, 57, 100],  // 6: interference negative lobe
    [255, 215, 30],  // 7: interference positive lobe
    [255, 235, 164], // 8: interference crest highlight
    [209, 239, 27],  // 9: eddy current forward teal
    [159, 44, 227],  // 10: eddy current reverse magenta
    [218, 251, 255], // 11: eddy white-hot overlap / weld arc
    [9, 50, 198],    // 12: weld hot trail
];

const PAL_TEMPER_ECHO: u8 = 5;
const PAL_INTERFERENCE_NEG: u8 = 6;
const PAL_INTERFERENCE_POS: u8 = 7;
const PAL_INTERFERENCE_CREST: u8 = 8;
const PAL_EDDY_FWD: u8 = 9;
const PAL_EDDY_REV: u8 = 10;
const PAL_WHITE_HOT: u8 = 11;
const PAL_WELD_TRAIL: u8 = 12;
const PAL_WELD_SPARK: u8 = 2;

const fn pal_color([b, g, r]: [u8; 3]) -> Color {
    Color::rgb(r, g, b)
}

const MIDNIGHT: Color = pal_color(PAL_BGR[0]);
const TEMPER_GRADIENT: Gradient<4> = Gradient::new([
    pal_color(PAL_BGR[1]),
    pal_color(PAL_BGR[2]),
    pal_color(PAL_BGR[3]),
    pal_color(PAL_BGR[4]),
]);

#[inline]
const fn clamp_u8_i32(x: i32) -> u8 {
    if x <= 0 {
        0
    } else if x >= 255 {
        255
    } else {
        x.to_le_bytes()[0]
    }
}

#[inline]
const fn ramp16(x: i32) -> u8 {
    if x <= 0 {
        0
    } else if x >= 16 {
        255
    } else {
        (x << 4).to_le_bytes()[0]
    }
}

#[inline]
const fn center_distance(pos: u8, len: u8) -> u8 {
    let half = len >> 1;
    if pos >= half {
        pos.saturating_sub(half)
    } else {
        half.saturating_sub(1).saturating_sub(pos)
    }
}

#[inline]
fn sdk_blend(base: Color, pal_idx: u8, strength: u8) -> Color {
    let Some(&[b, g, r]) = PAL_BGR.get(usize::from(pal_idx)) else {
        return base;
    };
    base.add_sat(Color::rgb(r, g, b).scaled(strength))
}

#[inline]
fn tent_peak_with(d: i32, k: u8, square: impl Fn(u8) -> u8) -> u8 {
    let t = (d
        .unsigned_abs()
        .wrapping_mul(u32::from_le_bytes([k, 0, 0, 0])))
        >> 4;
    if t >= 255 {
        0
    } else {
        square(u8::MAX.wrapping_sub(t.to_le_bytes()[0]))
    }
}

#[inline]
fn temper_with(
    ctx: PixelContext,
    scale: impl Fn(u8, u8) -> u8 + Copy,
    square: impl Fn(u8) -> u8 + Copy,
    tent_peak: impl Fn(i32, u8) -> u8,
    blend: impl Fn(Color, u8, u8) -> Color + Copy,
    heat_layer: impl Fn(u8, u8) -> Color,
) -> Color {
    let d = center_distance(ctx.pos, ctx.len);
    let t = ctx
        .phase
        .wrapping_sub(d.wrapping_mul(11_u8.wrapping_add(d << 1)));
    let u = (u16::from_le_bytes([t, 0]).wrapping_mul(50)) >> 4;
    let envelope = scale(
        20_u8.wrapping_add(scale(
            235,
            square(u8::MAX.wrapping_sub(clamp_u8_u16(u >> 1))),
        )),
        if t >= 16 { 255 } else { t << 4 },
    );
    let base = heat_layer(clamp_u8_u16(u), envelope);
    let echo_center = 174_i32.wrapping_sub(i32::from(d).wrapping_mul(18));
    let echo = scale(tent_peak(i32::from(t).wrapping_sub(echo_center), 147), 163);
    blend(base, PAL_TEMPER_ECHO, echo)
}

#[inline]
fn interference_with(
    ctx: PixelContext,
    scale: impl Fn(u8, u8) -> u8 + Copy,
    square: impl Fn(u8) -> u8 + Copy,
    s4: impl Fn(u8, u8) -> u8,
    blend: impl Fn(Color, u8, u8) -> Color + Copy,
) -> Color {
    let center_x = i32::from(ctx.len.saturating_sub(1)).wrapping_mul(18);
    let pos_x = i32::from(ctx.pos).wrapping_mul(36).wrapping_sub(center_x);
    let phase_i = i32::from(ctx.phase);
    let phase_a = pos_x.wrapping_sub(phase_i << 1).to_le_bytes()[0];
    let phase_b = pos_x
        .wrapping_add(pos_x >> 3)
        .wrapping_add(phase_i.wrapping_mul(3))
        .wrapping_add(64)
        .to_le_bytes()[0];
    let mag_a = tri_wave(phase_a.wrapping_shl(1));
    let mag_b = tri_wave(phase_b.wrapping_shl(1));
    let wave_a = if phase_a & 0x80 == 0 {
        i32::from(mag_a)
    } else {
        -i32::from(mag_a)
    };
    let wave_b = if phase_b & 0x80 == 0 {
        i32::from(mag_b)
    } else {
        -i32::from(mag_b)
    };
    let mean = (wave_a.wrapping_add(wave_b)) >> 1;
    let lobe_level = s4(square(mean.unsigned_abs().to_le_bytes()[0]), 21);
    let overlap = scale(mag_a, mag_b);
    let lobe = if mean < 0 {
        PAL_INTERFERENCE_NEG
    } else {
        PAL_INTERFERENCE_POS
    };
    let base = blend(MIDNIGHT, lobe, lobe_level);
    blend(
        base,
        PAL_INTERFERENCE_CREST,
        scale(square(square(overlap)), 189),
    )
}

#[inline]
fn eddy_with(
    ctx: PixelContext,
    square: impl Fn(u8) -> u8 + Copy,
    s4: impl Fn(u8, u8) -> u8 + Copy,
    blend: impl Fn(Color, u8, u8) -> Color + Copy,
) -> Color {
    let offset = ctx.pos.wrapping_mul(26);
    let fwd = square(u8::MAX.wrapping_sub(s4(ctx.phase.wrapping_sub(offset), 31)));
    let rev = square(u8::MAX.wrapping_sub(s4(ctx.phase.wrapping_add(offset).wrapping_add(51), 31)));
    let base = blend(MIDNIGHT, PAL_EDDY_FWD, fwd);
    let opposing = blend(base, PAL_EDDY_REV, rev);
    blend(opposing, PAL_WHITE_HOT, s4(fwd.min(rev), 23))
}

/// Ferrous Wheel signature pattern: white-hot center pulses cooling outward
/// through gold, amber, plum, indigo, and a cool blue echo.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Temper;

impl Pattern for Temper {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        temper_with(
            ctx,
            vesc_math::scale_u8,
            sq,
            |d, k| tent_peak_with(d, k, sq),
            sdk_blend,
            |uc, envelope| MIDNIGHT.add_sat(TEMPER_GRADIENT.sample_at(uc).scaled(envelope)),
        )
    }
}

/// Two-wave constructive and destructive interference in violet and cyan with
/// bright crest highlights.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Interference;

impl Pattern for Interference {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        interference_with(ctx, vesc_math::scale_u8, sq, s4_pos, sdk_blend)
    }
}

/// Opposing teal and magenta magnetic trails with a white-hot overlap flash.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct EddyCurrent;

impl Pattern for EddyCurrent {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        eddy_with(ctx, sq, s4_pos, sdk_blend)
    }
}

/// Moving white-hot welding arc leaving a glowing red trail and cooling sparks.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Weld;

/// Spark launch spacing and lifetime: 35-tick sparks every 27 ticks starting at
/// phase 28 yield at most two live sparks at any phase.
const SPARK_START: u8 = 28;
const SPARK_PERIOD: u8 = 27;
const SPARK_LIFE: u8 = 35;

/// Signed travel rates in 1/32 of a subpixel per tick.
const LAUNCH_SPEEDS: [i16; 7] = [-150, 165, 180, -195, 150, 165, -180];

#[derive(Clone, Copy)]
struct Spark {
    packed: NonZeroU32,
}

impl Spark {
    #[inline]
    fn new(position: i16, fade: NonZeroU8) -> Option<Self> {
        let [lo, hi] = position.to_le_bytes();
        NonZeroU32::new(u32::from_le_bytes([lo, hi, fade.get(), 0])).map(|packed| Self { packed })
    }

    #[inline]
    fn position(self) -> i16 {
        let [lo, hi, ..] = self.packed.get().to_le_bytes();
        i16::from_le_bytes([lo, hi])
    }

    #[inline]
    fn fade(self) -> u8 {
        self.packed.get().to_le_bytes()[2]
    }
}

fn prepare_weld(
    phase: u8,
    scale: impl Fn(u8, u8) -> u8 + Copy,
    square: impl Fn(u8) -> u8 + Copy,
    tent_peak: impl Fn(i32, u8) -> u8 + Copy,
    blend: impl Fn(Color, u8, u8) -> Color + Copy,
) -> impl Fn(u8) -> Color {
    let arc = (i16::from(phase).wrapping_mul(13) >> 4).wrapping_sub(24);
    let mut first: Option<Spark> = None;
    let mut second: Option<Spark> = None;
    let mut launch = SPARK_START;
    for &speed in &LAUNCH_SPEEDS {
        let age = phase.wrapping_sub(launch);
        if (1..=SPARK_LIFE).contains(&age) {
            let offset = i16::from(age).wrapping_mul(speed) / 32;
            if let Some(fade) =
                NonZeroU8::new(scale(u8::MAX.wrapping_sub(age.wrapping_mul(7)), 166))
                && let Some(spark) = Spark::new(arc.wrapping_add(offset), fade)
            {
                if first.is_none() {
                    first = Some(spark);
                } else {
                    second = Some(spark);
                }
            }
        }
        launch = launch.wrapping_add(SPARK_PERIOD);
    }

    move |pos| {
        let x = i16::from(pos) << 4;
        let distance = i32::from(arc.wrapping_sub(x));
        let heat = u8::MAX.wrapping_sub(clamp_u8_i32(distance << 2));
        let trail = scale(square(heat), ramp16(distance));
        let base = blend(MIDNIGHT, PAL_WELD_TRAIL, trail);
        let base = blend(base, PAL_WHITE_HOT, tent_peak(distance, 159));

        let apply_spark = |color: Color, spark: Option<Spark>| match spark {
            Some(spark) => {
                let strength = scale(
                    tent_peak(i32::from(x.wrapping_sub(spark.position())), 212),
                    spark.fade(),
                );
                blend(color, PAL_WELD_SPARK, strength)
            }
            None => color,
        };
        apply_spark(apply_spark(base, first), second)
    }
}

impl Pattern for Weld {
    fn sample(&self, ctx: PixelContext) -> Color {
        prepare_weld(
            ctx.phase,
            vesc_math::scale_u8,
            sq,
            |d, k| tent_peak_with(d, k, sq),
            sdk_blend,
        )(ctx.pos)
    }

    fn frame(
        &self,
        len: u8,
        phase: u8,
    ) -> impl ExactSizeIterator<Item = Color> + DoubleEndedIterator {
        (0..len).map(prepare_weld(
            phase,
            vesc_math::scale_u8,
            sq,
            |d, k| tent_peak_with(d, k, sq),
            sdk_blend,
        ))
    }
}

// ---------------------------------------------------------------------------
// LCM truncating Q8-gain variants sharing the calculations above
// ---------------------------------------------------------------------------

/// Truncating Q8 gain matching `lcm-core`'s original fixed-point scaling.
#[inline]
const fn gain_q8(scale: u8) -> u32 {
    u32::from_le_bytes([scale, 0, 0, 0]).wrapping_add(u32::from_le_bytes([scale >> 7, 0, 0, 0]))
}

/// Scale a single channel using the light bar’s truncating Q8 gain.
#[inline(never)]
#[must_use]
pub fn lcm_scale(value: u8, gain: u8) -> u8 {
    let factor = u16::from_le_bytes([gain, 0]).wrapping_add(u16::from_le_bytes([gain >> 7, 0]));
    u16::from_le_bytes([value, 0])
        .wrapping_mul(factor)
        .to_le_bytes()[1]
}

#[inline(never)]
fn lcm_square(x: u8) -> u8 {
    lcm_scale(x, x)
}

#[inline(never)]
fn lcm_s4_pos(x: u8, k: u8) -> u8 {
    let v = (u16::from_le_bytes([x, 0]).wrapping_mul(u16::from_le_bytes([k, 0]))) >> 4;
    clamp_u8_u16(v)
}

#[inline(never)]
fn lcm_tent_peak(d: i32, k: u8) -> u8 {
    tent_peak_with(d, k, lcm_square)
}

#[inline(never)]
fn lcm_blend(base: Color, pal_idx: u8, strength: u8) -> Color {
    let Some(palette_bgr) = PAL_BGR.get(usize::from(pal_idx)) else {
        return base;
    };
    let gain = gain_q8(strength);
    let mut acc = base.to_wwrrggbb();
    let mut out = 0u32;
    let mut shift = 0u32;
    for &component in palette_bgr {
        let ch = acc.to_le_bytes()[0];
        let scaled = u32::from_le_bytes([component, 0, 0, 0])
            .wrapping_mul(gain)
            .to_le_bytes()[1];
        out |= u32::from_le_bytes([ch.saturating_add(scaled), 0, 0, 0]) << shift;
        acc >>= 8;
        shift = shift.wrapping_add(8);
    }
    Color::from_wwrrggbb(out)
}

/// Scale RGB channels with the truncating Q8 gain using two packed multiplies.
#[inline]
#[must_use]
pub const fn lcm_scale_rgb(color: Color, level: u8) -> [u8; 3] {
    let px = color.to_wwrrggbb();
    let gain = gain_q8(level);
    let rb = (px & 0x00ff_00ff).wrapping_mul(gain).to_le_bytes();
    let green = (px & 0x0000_ff00).wrapping_mul(gain).to_le_bytes();
    [rb[3], green[2], rb[1]]
}

/// Selector for the four LCM-gain original patterns sharing one render loop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LcmOriginal {
    /// Heat gradient with the original bar palette.
    Temper,
    /// Overlapping waves.
    Interference,
    /// Moving current bands.
    EddyCurrent,
    /// Welding arc and sparks.
    Weld,
}

#[inline(never)]
fn lcm_sample_non_weld(effect: LcmOriginal, ctx: PixelContext) -> Color {
    match effect {
        LcmOriginal::Temper => temper_with(
            ctx,
            lcm_scale,
            lcm_square,
            lcm_tent_peak,
            lcm_blend,
            |uc, envelope| {
                let seg = uc >> 6;
                let frac = uc.wrapping_mul(4);
                let hot = lcm_blend(
                    MIDNIGHT,
                    seg.wrapping_add(1),
                    lcm_scale(envelope, u8::MAX.wrapping_sub(frac)),
                );
                lcm_blend(hot, seg.wrapping_add(2).min(4), lcm_scale(envelope, frac))
            },
        ),
        LcmOriginal::Interference => {
            interference_with(ctx, lcm_scale, lcm_square, lcm_s4_pos, lcm_blend)
        }
        LcmOriginal::EddyCurrent | LcmOriginal::Weld => {
            eddy_with(ctx, lcm_square, lcm_s4_pos, lcm_blend)
        }
    }
}

impl Pattern for LcmOriginal {
    fn sample(&self, ctx: PixelContext) -> Color {
        match *self {
            Self::Weld => LcmWeld.sample(ctx),
            other => lcm_sample_non_weld(other, ctx),
        }
    }

    fn frame(
        &self,
        len: u8,
        phase: u8,
    ) -> impl ExactSizeIterator<Item = Color> + DoubleEndedIterator {
        let effect = *self;
        let weld = (effect == Self::Weld)
            .then(|| prepare_weld(phase, lcm_scale, lcm_square, lcm_tent_peak, lcm_blend));
        (0..len).map(move |pos| match &weld {
            Some(render_weld) => render_weld(pos),
            None => lcm_sample_non_weld(effect, PixelContext { pos, len, phase }),
        })
    }
}

struct LcmWeld;

impl Pattern for LcmWeld {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        prepare_weld(ctx.phase, lcm_scale, lcm_square, lcm_tent_peak, lcm_blend)(ctx.pos)
    }

    #[inline]
    fn frame(
        &self,
        len: u8,
        phase: u8,
    ) -> impl ExactSizeIterator<Item = Color> + DoubleEndedIterator {
        (0..len).map(prepare_weld(
            phase,
            lcm_scale,
            lcm_square,
            lcm_tent_peak,
            lcm_blend,
        ))
    }
}

#[inline(never)]
fn render_lcm_weld(phase: u8, level: u8, dst: &mut [[u8; 3]; 10]) {
    let colors = LcmWeld.frame(10, phase);
    for (pixel, color) in dst.iter_mut().zip(colors) {
        *pixel = lcm_scale_rgb(color, level);
    }
}

/// Render an LCM-gain original pattern into a 10-pixel RGB buffer.
#[inline]
pub fn render_lcm(effect: LcmOriginal, phase: u8, level: u8, dst: &mut [[u8; 3]; 10]) {
    match effect {
        LcmOriginal::Weld => render_lcm_weld(phase, level, dst),
        other => {
            for (pixel, color) in dst.iter_mut().zip(other.frame(10, phase)) {
                *pixel = lcm_scale_rgb(color, level);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn prepared_frames_match_individual_samples() {
        fn check(pattern: impl Pattern) {
            for phase in 0..=u8::MAX {
                for len in [0, 1, 9, 10, 16, 255] {
                    let frame = pattern.frame(len, phase);
                    assert_eq!(frame.len(), usize::from(len));
                    for (pos, color) in (0..len).zip(frame).rev() {
                        assert_eq!(color, pattern.sample(PixelContext { pos, len, phase }));
                    }
                }
            }
        }
        check(Weld);
        check(Weld.brightness(200).reversed().add(Temper));
        for effect in [
            LcmOriginal::Temper,
            LcmOriginal::Interference,
            LcmOriginal::EddyCurrent,
            LcmOriginal::Weld,
        ] {
            check(effect);
        }
    }
}
