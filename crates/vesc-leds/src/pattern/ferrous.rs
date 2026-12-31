//! Ferrous Wheel signature procedural shaders (pure integer, Cortex-M0 and
//! Cortex-M4 safe).

use crate::pattern::{Gradient, Pattern, PixelContext, Trail, clamp_u8_u16, s4_pos, sq, tri_wave};
use crate::pixel::Color;

const MIDNIGHT: Color = Color::rgb(4, 6, 20);
const TEMPER_GRADIENT: Gradient<4> = Gradient::new([
    Color::rgb(255, 242, 179), // white-gold
    Color::rgb(255, 142, 26),  // amber
    Color::rgb(201, 50, 105),  // plum
    Color::rgb(51, 43, 187),   // indigo
]);
const TEMPER_ECHO: Color = Color::rgb(73, 120, 255);
const INTERFERENCE_NEG: Color = Color::rgb(100, 57, 253);
const INTERFERENCE_POS: Color = Color::rgb(30, 215, 255);
const INTERFERENCE_CREST: Color = Color::rgb(164, 235, 255);
const EDDY_FWD: Color = Color::rgb(27, 239, 209);
const EDDY_REV: Color = Color::rgb(227, 44, 159);
const WHITE_HOT: Color = Color::rgb(255, 251, 218);
const WELD_TRAIL: Color = Color::rgb(198, 50, 9);
const WELD_SPARK: Color = Color::rgb(255, 142, 26);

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
const fn tent_peak(d: i32, k: u8) -> u8 {
    let t = (d
        .unsigned_abs()
        .wrapping_mul(u32::from_le_bytes([k, 0, 0, 0])))
        >> 4;
    if t >= 255 {
        0
    } else {
        sq(u8::MAX.wrapping_sub(t.to_le_bytes()[0]))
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

/// Ferrous Wheel signature pattern: white-hot center pulses cooling outward
/// through gold, amber, plum, indigo, and a cool blue echo.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Temper;

impl Pattern for Temper {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        let d = center_distance(ctx.pos, ctx.len);
        let t = ctx
            .phase
            .wrapping_sub(d.wrapping_mul(11_u8.wrapping_add(d << 1)));
        let u = (u16::from_le_bytes([t, 0]).wrapping_mul(50)) >> 4;
        let envelope = vesc_math::scale_u8(
            20_u8.wrapping_add(vesc_math::scale_u8(
                235,
                sq(u8::MAX.wrapping_sub(clamp_u8_u16(u >> 1))),
            )),
            if t >= 16 { 255 } else { t << 4 },
        );
        let uc = clamp_u8_u16(u);
        let heat = TEMPER_GRADIENT.sample_at(uc).scaled(envelope);
        let echo_center = 174_i32.wrapping_sub(i32::from(d).wrapping_mul(18));
        let echo = TEMPER_ECHO.scaled(vesc_math::scale_u8(
            tent_peak(i32::from(t).wrapping_sub(echo_center), 147),
            163,
        ));
        MIDNIGHT.add_sat(heat).add_sat(echo)
    }
}

/// Two-wave constructive and destructive interference in violet and cyan with
/// bright crest highlights.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Interference;

impl Pattern for Interference {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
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
        let lobe_level = s4_pos(sq(mean.unsigned_abs().to_le_bytes()[0]), 21);
        let overlap = vesc_math::scale_u8(mag_a, mag_b);
        let lobe = if mean < 0 {
            INTERFERENCE_NEG
        } else {
            INTERFERENCE_POS
        };
        let crest = INTERFERENCE_CREST.scaled(vesc_math::scale_u8(sq(sq(overlap)), 189));
        MIDNIGHT.add_sat(lobe.scaled(lobe_level)).add_sat(crest)
    }
}

/// Opposing teal and magenta magnetic trails with a white-hot overlap flash.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct EddyCurrent;

impl Pattern for EddyCurrent {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        let fwd = Trail::new(EDDY_FWD, 26, 31);
        let rev = Trail::new(EDDY_REV, 26, 31)
            .with_phase_offset(51)
            .reversed_travel();
        let u = fwd.intensity_at(ctx);
        let t = rev.intensity_at(ctx);
        MIDNIGHT
            .add_sat(EDDY_FWD.scaled(u))
            .add_sat(EDDY_REV.scaled(t))
            .add_sat(WHITE_HOT.scaled(s4_pos(u.min(t), 23)))
    }
}

/// Moving white-hot welding arc leaving a glowing red trail and cooling sparks.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Weld;

impl Pattern for Weld {
    #[inline]
    fn sample(&self, ctx: PixelContext) -> Color {
        let xq = ((i32::from(ctx.phase).wrapping_mul(13)) >> 4).wrapping_sub(24);
        let iq = i32::from(ctx.pos).wrapping_mul(16);
        let dq = xq.wrapping_sub(iq);
        let trail = WELD_TRAIL.scaled(vesc_math::scale_u8(
            sq(u8::MAX.wrapping_sub(clamp_u8_i32(dq << 2))),
            ramp16(dq),
        ));
        let arc = WHITE_HOT.scaled(tent_peak(iq.wrapping_sub(xq), 159));
        let mut out = MIDNIGHT.add_sat(trail).add_sat(arc);
        for k in 0..7_u8 {
            let age = ctx
                .phase
                .wrapping_sub(28_u8.wrapping_add(k.wrapping_mul(27)));
            if age.wrapping_sub(1) < 35 {
                let speed = 150_u16.wrapping_add(u16::from(k & 3).wrapping_mul(15));
                let spread = (u16::from(age).wrapping_mul(speed) >> 5).to_le_bytes()[0];
                let yq = if (0b100_1001_u8 >> k) & 1 != 0 {
                    xq.wrapping_sub(i32::from(spread))
                } else {
                    xq.wrapping_add(i32::from(spread))
                };
                let fade = vesc_math::scale_u8(u8::MAX.wrapping_sub(age.wrapping_mul(7)), 166);
                let spark = WELD_SPARK.scaled(vesc_math::scale_u8(
                    tent_peak(iq.wrapping_sub(yq), 212),
                    fade,
                ));
                out = out.add_sat(spark);
            }
        }
        out
    }
}
