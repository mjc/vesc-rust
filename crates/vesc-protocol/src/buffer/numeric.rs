/// Convert a float to VESC's automatic 32-bit wire representation.
///
/// Matches firmware `buffer_append_float32_auto` using pure integer IEEE-754
/// binary32 bit inspection: magnitudes below `1.5e-38` (`0x00a3_55e6`,
/// including subnormals and `-0.0`) and `NaN` flush to `0`, while `±Inf`
/// clamps to `±f32::MAX`.
#[must_use]
pub const fn float32_auto_bits(value: f32) -> u32 {
    let bits = value.to_bits();
    let mag = bits & 0x7fff_ffff;
    if mag >= 0x7f80_0000 {
        // 0x7f80_0000 - 1 == 0x7f7f_ffff (+f32::MAX);
        // 0xff80_0000 - 1 == 0xff7f_ffff (-f32::MAX).
        if mag == 0x7f80_0000 {
            bits.wrapping_sub(1)
        } else {
            0
        }
    } else if mag < 0x00a3_55e6 {
        0
    } else {
        bits
    }
}

/// Convert a float to VESC's automatic 16-bit wire representation.
#[must_use]
pub fn float16_auto_bits(value: f32) -> u16 {
    let raw = value.to_bits();
    let mag = raw & 0x7fff_ffff;
    if mag >= 0x7f80_0000 {
        let sign = (raw >> 16) & 0x8000;
        return u16::try_from(sign | 0x7fff).unwrap_or(u16::MAX);
    }
    let bits = raw.wrapping_add(0x0000_1000);
    let exponent = (bits & 0x7f80_0000) >> 23;
    let mantissa = bits & 0x007f_ffff;
    let normalized = if exponent > 112 {
        ((exponent.saturating_sub(112) << 10) & 0x7c00) | (mantissa >> 13)
    } else {
        0
    };
    let denormalized = if exponent < 113 && exponent > 101 {
        (0x007f_f000_u32
            .saturating_add(mantissa)
            .wrapping_shr(125_u32.saturating_sub(exponent))
            .saturating_add(1))
            >> 1
    } else {
        0
    };
    let saturated = if exponent > 143 { 0x7fff } else { 0 };
    let encoded = ((bits & 0x8000_0000) >> 16) | normalized | denormalized | saturated;
    u16::try_from(encoded).unwrap_or(u16::MAX)
}

/// Convert a float using Rust's truncating, saturating unsigned semantics.
#[must_use]
#[inline]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "f32 as u32 lowers to a single saturating hardware VCVT.U32.F32 on thumbv7em-eabihf"
)]
pub fn saturating_trunc_f32_to_u32(value: f32) -> u32 {
    value as u32
}

/// Convert a float to a saturating, truncating byte.
#[must_use]
#[cfg_attr(target_arch = "arm", inline(never))]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "f32 as u32 + min(255) lowers to VCVT.U32.F32 + USAT on thumbv7em-eabihf"
)]
pub fn saturating_trunc_f32_to_u8(value: f32) -> u8 {
    (value as u32).min(u32::from(u8::MAX)) as u8
}

/// Convert a float to a saturating, truncating signed 16-bit integer.
#[must_use]
#[cfg_attr(target_arch = "arm", inline(never))]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    reason = "f32 as i32 + clamp lowers to VCVT.S32.F32 + SSAT on thumbv7em-eabihf"
)]
pub fn saturating_trunc_f32_to_i16(value: f32) -> i16 {
    let clamped = value as i32;
    if clamped > i32::from(i16::MAX) {
        i16::MAX
    } else if clamped < i32::from(i16::MIN) {
        i16::MIN
    } else {
        clamped as i16
    }
}

/// Convert a float to a saturating, nearest-integer signed 16-bit integer
/// (ties away from zero).
#[must_use]
#[cfg_attr(target_arch = "arm", inline(never))]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    reason = "f32 as i32 lowers to hardware VCVT.S32.F32 on thumbv7em-eabihf"
)]
pub fn saturating_round_f32_to_i16(value: f32) -> i16 {
    if value >= 32_767.5 {
        return i16::MAX;
    }
    if value <= -32_767.5 {
        return i16::MIN;
    }
    let truncated = value as i32;
    let frac = value - (truncated as f32);
    let rounded = if frac >= 0.5 {
        truncated.saturating_add(1)
    } else if frac <= -0.5 {
        truncated.saturating_sub(1)
    } else {
        truncated
    };
    rounded as i16
}

/// Keep the low 32 bits of a wrapping integer conversion.
#[must_use]
pub const fn truncating_u64_to_u32(value: u64) -> u32 {
    let [b0, b1, b2, b3, ..] = value.to_le_bytes();
    u32::from_le_bytes([b0, b1, b2, b3])
}

/// Decode a four-byte big-endian VESC `float32_auto` representation.
#[must_use]
#[inline]
pub const fn decode_float32_auto(bytes: [u8; 4]) -> f32 {
    f32::from_bits(u32::from_be_bytes(bytes))
}

/// Decode raw IEEE binary16 (`float16_auto`) bits into `f32` without allocation.
#[must_use]
pub fn decode_float16_bits(bits: u16) -> f32 {
    let sign = u32::from(bits & 0x8000) << 16;
    let exp = u32::from((bits >> 10) & 0x1f);
    let frac = u32::from(bits & 0x03ff);
    if exp == 0 {
        if frac == 0 {
            return f32::from_bits(sign);
        }
        let mut e = 113_u32;
        let mut m = frac;
        while m & 0x0400 == 0 {
            m <<= 1;
            e = e.saturating_sub(1);
        }
        f32::from_bits(sign | (e << 23) | ((m & 0x03ff) << 13))
    } else if exp == 0x1f {
        f32::from_bits(sign | 0x7f80_0000 | (frac << 13))
    } else {
        f32::from_bits(sign | (exp.saturating_add(112) << 23) | (frac << 13))
    }
}

/// Convert `f32` to a saturating, nearest-integer `u16` (ties away from zero).
#[must_use]
#[inline]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_sign_loss,
    reason = "bounded f32-to-u16 rounding saturates before narrowing"
)]
pub fn saturating_round_f32_to_u16(value: f32) -> u16 {
    if value.is_nan() || value <= 0.0_f32 {
        return 0;
    }
    if value >= 65_535.5_f32 {
        return u16::MAX;
    }
    let truncated = value as u32;
    let rounded = if value - (truncated as f32) >= 0.5_f32 {
        truncated.saturating_add(1)
    } else {
        truncated
    };
    rounded.min(u32::from(u16::MAX)) as u16
}

/// Convert `f32` to a saturating, nearest-integer `u8` (ties away from zero).
#[must_use]
#[inline]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_sign_loss,
    reason = "bounded f32-to-u8 rounding saturates before narrowing"
)]
pub fn saturating_round_f32_to_u8(value: f32) -> u8 {
    if value.is_nan() || value <= 0.0_f32 {
        return 0;
    }
    if value >= 255.5_f32 {
        return u8::MAX;
    }
    let truncated = value as u32;
    let rounded = if value - (truncated as f32) >= 0.5_f32 {
        truncated.saturating_add(1)
    } else {
        truncated
    };
    rounded.min(u32::from(u8::MAX)) as u8
}

/// Convert `f32` to a saturating, nearest-integer `i8` (ties away from zero).
#[must_use]
#[inline]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    reason = "bounded f32-to-i8 rounding saturates before narrowing"
)]
pub fn saturating_round_f32_to_i8(value: f32) -> i8 {
    if value.is_nan() {
        return 0;
    }
    if value >= 127.5_f32 {
        return i8::MAX;
    }
    if value <= -127.5_f32 {
        return i8::MIN;
    }
    let truncated = value as i32;
    let frac = value - (truncated as f32);
    let rounded = if frac >= 0.5_f32 {
        truncated.saturating_add(1)
    } else if frac <= -0.5_f32 {
        truncated.saturating_sub(1)
    } else {
        truncated
    };
    rounded as i8
}

/// Convert `f32` to a saturating, nearest-integer `i32` (ties away from zero).
#[must_use]
#[inline]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    reason = "f32-to-i32 conversion saturates before returning"
)]
pub fn saturating_round_f32_to_i32(value: f32) -> i32 {
    if value.is_nan() {
        return 0;
    }
    if value.abs() < 8_388_608.0_f32 {
        let truncated = value as i32;
        let frac = value - (truncated as f32);
        if frac >= 0.5_f32 {
            truncated.saturating_add(1)
        } else if frac <= -0.5_f32 {
            truncated.saturating_sub(1)
        } else {
            truncated
        }
    } else {
        value as i32
    }
}

/// Convert `f32` to a saturating, nearest-integer `u32` (ties away from zero).
#[must_use]
#[inline]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_sign_loss,
    reason = "f32-to-u32 conversion saturates before returning"
)]
pub fn saturating_round_f32_to_u32(value: f32) -> u32 {
    if value.is_nan() || value <= 0.0_f32 {
        return 0;
    }
    if value < 8_388_608.0_f32 {
        let truncated = value as u32;
        if value - (truncated as f32) >= 0.5_f32 {
            truncated.saturating_add(1)
        } else {
            truncated
        }
    } else {
        value as u32
    }
}

/// Convert raw IEEE float bits representing a unit fraction (`0.0..=1.0`) to integer
/// permille or percent without floating-point arithmetic.
///
/// Implemented for `u16` (IEEE binary16 / `float16_auto`) and `u32` (IEEE binary32 /
/// `float32_auto`). Treats `+0.0`, `-0.0`, and values that round to zero as `Some(0)`.
/// Rejects negative nonzero values, values above `1.0`, infinities, and `NaN`
/// (including `float16_auto`'s saturated `0x7fff`/`0xffff`).
pub trait UnitFractionBits: Copy {
    /// Convert raw wire bits in `0.0..=1.0` to rounded permille (`0..=1_000`).
    #[must_use]
    fn to_permille(self) -> Option<u16>;

    /// Convert raw wire bits in `0.0..=1.0` to rounded whole percent (`0..=100`).
    #[must_use]
    fn to_percent(self) -> Option<u8>;
}

impl UnitFractionBits for u16 {
    #[inline]
    fn to_permille(self) -> Option<u16> {
        unit_fraction_f16_bits_to_permille(self)
    }

    #[inline]
    fn to_percent(self) -> Option<u8> {
        unit_fraction_f16_bits_to_percent(self)
    }
}

impl UnitFractionBits for u32 {
    #[inline]
    fn to_permille(self) -> Option<u16> {
        unit_fraction_f32_bits_to_permille(self)
    }

    #[inline]
    fn to_percent(self) -> Option<u8> {
        unit_fraction_f32_bits_to_percent(self)
    }
}

/// Convert IEEE binary16 bits in `0.0..=1.0` to rounded permille (`0..=1_000`) using integers only.
#[inline]
#[must_use]
pub const fn unit_fraction_f16_bits_to_permille(bits: u16) -> Option<u16> {
    let Some(scaled) = scale_unit_fraction_f16(bits, 1_000) else {
        return None;
    };
    let [lo, hi, _, _] = scaled.to_le_bytes();
    Some(u16::from_le_bytes([lo, hi]))
}

/// Convert IEEE binary16 bits in `0.0..=1.0` to rounded whole percent (`0..=100`) using integers only.
#[inline]
#[must_use]
pub const fn unit_fraction_f16_bits_to_percent(bits: u16) -> Option<u8> {
    let Some(scaled) = scale_unit_fraction_f16(bits, 100) else {
        return None;
    };
    let [pct, _, _, _] = scaled.to_le_bytes();
    Some(pct)
}

#[inline]
const fn scale_unit_fraction_f16(bits: u16, scale: u32) -> Option<u32> {
    if bits == 0 || bits == 0x8000 {
        return Some(0);
    }
    if (bits >> 15) != 0 {
        return None;
    }
    let exp = (bits >> 10) & 0x1f;
    if exp == 0x1f || bits > 0x3c00 {
        return None;
    }
    if bits == 0x3c00 {
        return Some(scale);
    }
    if exp == 0 {
        // Largest binary16 subnormal is ~6.1e-5; rounds to 0 for scale <= 1_000.
        return Some(0);
    }
    let [f_lo, f_hi] = ((bits & 0x03ff) | 0x0400).to_le_bytes();
    let mantissa = u32::from_le_bytes([f_lo, f_hi, 0, 0]);
    let [e_lo, _] = exp.to_le_bytes();
    let shift = 25_u32.wrapping_sub(u32::from_le_bytes([e_lo, 0, 0, 0]));
    Some(
        mantissa
            .wrapping_mul(scale)
            .wrapping_add(1_u32 << shift.wrapping_sub(1))
            >> shift,
    )
}

/// Convert IEEE binary32 bits in `0.0..=1.0` to rounded permille (`0..=1_000`) using integers only.
#[inline]
#[must_use]
pub const fn unit_fraction_f32_bits_to_permille(bits: u32) -> Option<u16> {
    let Some(scaled) = scale_unit_fraction_f32(bits, 1_000) else {
        return None;
    };
    let [lo, hi, _, _] = scaled.to_le_bytes();
    Some(u16::from_le_bytes([lo, hi]))
}

/// Convert IEEE binary32 bits in `0.0..=1.0` to rounded whole percent (`0..=100`) using integers only.
#[inline]
#[must_use]
pub const fn unit_fraction_f32_bits_to_percent(bits: u32) -> Option<u8> {
    let Some(scaled) = scale_unit_fraction_f32(bits, 100) else {
        return None;
    };
    let [pct, _, _, _] = scaled.to_le_bytes();
    Some(pct)
}

#[inline]
const fn scale_unit_fraction_f32(bits: u32, scale: u32) -> Option<u32> {
    if bits == 0 || bits == 0x8000_0000 {
        return Some(0);
    }
    if (bits >> 31) != 0 {
        return None;
    }
    let exp = (bits >> 23) & 0xff;
    if exp == 0xff || bits > 0x3f80_0000 {
        return None;
    }
    if bits == 0x3f80_0000 {
        return Some(scale);
    }
    if exp < 116 {
        return Some(0);
    }
    // Keep 21 significant bits: max `mantissa * 1_000 + (1 << 30) = 3_170_892_824 < 2^32`.
    let mantissa = ((bits & 0x007f_ffff) | 0x0080_0000) >> 3;
    let shift = 147_u32.wrapping_sub(exp);
    Some(
        mantissa
            .wrapping_mul(scale)
            .wrapping_add(1_u32 << shift.wrapping_sub(1))
            >> shift,
    )
}
