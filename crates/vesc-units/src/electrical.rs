//! Electrical unit newtypes and obvious dimensional arithmetic.

use core::ops::{Div, Mul};

use crate::battery::Energy;
use crate::time::TickDuration;
use crate::{scalar_int_unit, scalar_signed_int_unit, scalar_unit};
use vesc_math::{BoundedU32, div_const_u32, div_rem_const_u32};

scalar_unit!(Voltage, from_volts, as_volts, "volts");
scalar_signed_int_unit!(
    DecivoltVoltage,
    from_decivolts,
    as_decivolts,
    i16,
    "tenths of a volt"
);
scalar_unit!(Current, from_amps, as_amps, "amps");
scalar_signed_int_unit!(
    DeciampCurrent,
    from_deciamps,
    as_deciamps,
    i16,
    "tenths of an amp"
);
scalar_signed_int_unit!(
    CentiampCurrent,
    from_centiamps,
    as_centiamps,
    i32,
    "hundredths of an amp"
);
scalar_unit!(Power, from_watts, as_watts, "watts");
scalar_unit!(Resistance, from_ohms, as_ohms, "ohms");
scalar_int_unit!(
    MilliohmResistance,
    from_milliohms,
    as_milliohms,
    u16,
    "milliohms"
);
scalar_unit!(Inductance, from_henries, as_henries, "henries");
scalar_unit!(FluxLinkage, from_webers, as_webers, "webers");
scalar_unit!(
    MagneticFluxDensity,
    from_microteslas,
    as_microteslas,
    "microteslas"
);

impl DecivoltVoltage {
    /// Convert the signed fixed-point value to voltage in volts.
    #[must_use]
    pub fn as_voltage(self) -> Voltage {
        Voltage::from_volts(f32::from(self.as_decivolts()) * 0.1)
    }
}

impl DeciampCurrent {
    /// Convert the signed fixed-point value to current in amps.
    #[must_use]
    pub fn as_current(self) -> Current {
        Current::from_amps(f32::from(self.as_deciamps()) * 0.1)
    }

    /// Convert the signed fixed-point value to hundredths of an amp.
    #[inline]
    #[must_use]
    pub const fn as_centiamps(self) -> CentiampCurrent {
        let value = self.as_deciamps();
        let [b0, b1] = value.to_le_bytes();
        let ext = if value < 0 { 0xff } else { 0x00 };
        let widened = i32::from_le_bytes([b0, b1, ext, ext]);
        CentiampCurrent::from_centiamps(widened.wrapping_mul(10))
    }
}

impl MilliohmResistance {
    /// Convert the unsigned fixed-point value to resistance in ohms.
    #[must_use]
    pub fn as_resistance(self) -> Resistance {
        Resistance::from_ohms(f32::from(self.as_milliohms()) * 0.001)
    }
}

#[inline]
const fn signed_i16_from_mag(mag: u32, negative: bool) -> i16 {
    if mag > 32_767 {
        if negative { i16::MIN } else { i16::MAX }
    } else {
        let [b0, b1, _, _] = mag.to_le_bytes();
        let pos = i16::from_le_bytes([b0, b1]);
        if negative { pos.wrapping_neg() } else { pos }
    }
}

#[inline]
const fn signed_decivolts_from_mag(mag: u32, negative: bool) -> DecivoltVoltage {
    DecivoltVoltage::from_decivolts(signed_i16_from_mag(mag, negative))
}

#[inline]
const fn signed_decivolts_from_bounded_mag(
    mag: u32,
    negative: bool,
    fits_i16: bool,
) -> DecivoltVoltage {
    if fits_i16 {
        let [b0, b1, _, _] = mag.to_le_bytes();
        let pos = i16::from_le_bytes([b0, b1]);
        DecivoltVoltage::from_decivolts(if negative { pos.wrapping_neg() } else { pos })
    } else {
        signed_decivolts_from_mag(mag, negative)
    }
}

const fn widen_u32(value: u32) -> u64 {
    let [b0, b1, b2, b3] = value.to_le_bytes();
    u64::from_le_bytes([b0, b1, b2, b3, 0, 0, 0, 0])
}

const fn voltage_drop_fits_i16(max_ca: u32, milliohms: u32, round: bool) -> bool {
    let product = widen_u32(max_ca).wrapping_mul(widen_u32(milliohms));
    let adjusted = if round {
        product.saturating_add(5_000)
    } else {
        product
    };
    let Some(max_dv) = adjusted.checked_div(10_000) else {
        return false;
    };
    max_dv <= 32_767
}

/// Signed current in hundredths of an amp guaranteed by construction to satisfy
/// `|current| <= MAX_CA` (`MAX_CA <= i32::MAX`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct BoundedCentiampCurrent<const MAX_CA: u32>(CentiampCurrent);

impl<const MAX_CA: u32> Default for BoundedCentiampCurrent<MAX_CA> {
    #[inline]
    fn default() -> Self {
        const {
            assert!(
                MAX_CA <= 0x7fff_ffff,
                "BoundedCentiampCurrent MAX_CA must fit in i32"
            );
        }
        Self(CentiampCurrent::ZERO)
    }
}

impl<const MAX_CA: u32> BoundedCentiampCurrent<MAX_CA> {
    /// Construct a bounded signed current, clamping values outside `-MAX_CA..=MAX_CA`.
    #[inline]
    #[must_use]
    pub const fn clamped(current: CentiampCurrent) -> Self {
        const {
            assert!(
                MAX_CA <= 0x7fff_ffff,
                "BoundedCentiampCurrent MAX_CA must fit in i32"
            );
        }
        let raw = current.as_centiamps();
        let max_i32 = i32::from_le_bytes(MAX_CA.to_le_bytes());
        let min_i32 = max_i32.wrapping_neg();
        let clamped = if raw > max_i32 {
            max_i32
        } else if raw < min_i32 {
            min_i32
        } else {
            raw
        };
        Self(CentiampCurrent::from_centiamps(clamped))
    }

    /// Construct a bounded signed current if `|current| <= MAX_CA`, returning `None` otherwise.
    #[inline]
    #[must_use]
    pub const fn try_new(current: CentiampCurrent) -> Option<Self> {
        const {
            assert!(
                MAX_CA <= 0x7fff_ffff,
                "BoundedCentiampCurrent MAX_CA must fit in i32"
            );
        }
        if current.as_centiamps().unsigned_abs() <= MAX_CA {
            Some(Self(current))
        } else {
            None
        }
    }

    /// Return the underlying signed current (guaranteed `|current| <= MAX_CA`).
    #[inline]
    #[must_use]
    pub const fn as_centiamps(self) -> CentiampCurrent {
        self.0
    }

    /// Return the unsigned magnitude guaranteed `<= MAX_CA`.
    #[inline]
    #[must_use]
    pub const fn magnitude(self) -> BoundedU32<MAX_CA> {
        BoundedU32::clamped(self.0.as_centiamps().unsigned_abs())
    }

    /// Compute signed voltage drop `current * MILLIOHMS / 10_000` in decivolts, rounded toward zero.
    #[inline]
    #[must_use]
    pub const fn voltage_drop_floor<const MILLIOHMS: u32>(self) -> DecivoltVoltage {
        let mag = self.magnitude().scale_ratio_floor::<MILLIOHMS, 10_000>();
        let fits_i16 = const { voltage_drop_fits_i16(MAX_CA, MILLIOHMS, false) };
        signed_decivolts_from_bounded_mag(mag, self.0.is_negative(), fits_i16)
    }

    /// Compute signed voltage drop `current * MILLIOHMS / 10_000` in decivolts, rounded half away from zero.
    #[inline]
    #[must_use]
    pub const fn voltage_drop_round<const MILLIOHMS: u32>(self) -> DecivoltVoltage {
        let mag = self.magnitude().scale_ratio_round::<MILLIOHMS, 10_000>();
        let fits_i16 = const { voltage_drop_fits_i16(MAX_CA, MILLIOHMS, true) };
        signed_decivolts_from_bounded_mag(mag, self.0.is_negative(), fits_i16)
    }
}

impl CentiampCurrent {
    /// Convert the signed fixed-point value to current in amps.
    #[must_use]
    pub fn as_current(self) -> Current {
        let mag = self.as_centiamps().unsigned_abs();
        let (whole_amps, frac_ca) = div_rem_const_u32::<100>(mag);
        let [w0, w1, w2, w3] = whole_amps.to_le_bytes();
        let lo16 = u16::from_le_bytes([w0, w1]);
        let hi16 = u16::from_le_bytes([w2, w3]);
        let whole_f32 = f32::from(hi16) * 65_536.0 + f32::from(lo16);
        let frac_f32 = f32::from(frac_ca.to_le_bytes()[0]) * 0.01;
        let amps = whole_f32 + frac_f32;
        Current::from_amps(if self.is_negative() { -amps } else { amps })
    }

    /// Convert to tenths of an amp, rounded toward zero and saturating to `i16`.
    #[inline]
    #[must_use]
    pub const fn as_deciamps_floor(self) -> DeciampCurrent {
        let mag = div_const_u32::<10>(self.as_centiamps().unsigned_abs());
        DeciampCurrent::from_deciamps(signed_i16_from_mag(mag, self.is_negative()))
    }

    /// Clamp this signed current into `-MAX_CA..=MAX_CA`.
    #[inline]
    #[must_use]
    pub const fn clamped_to<const MAX_CA: u32>(self) -> BoundedCentiampCurrent<MAX_CA> {
        BoundedCentiampCurrent::clamped(self)
    }

    /// Return the magnitude clamped to `MAX_CA` centiamps (`<= MAX_CA` by construction).
    #[inline]
    #[must_use]
    pub const fn abs_clamped<const MAX_CA: u32>(self) -> BoundedU32<MAX_CA> {
        BoundedU32::clamped(self.as_centiamps().unsigned_abs())
    }

    /// Compute signed voltage drop `current * MILLIOHMS / 10_000` in decivolts, rounded toward zero.
    ///
    /// Magnitude is clamped to `MAX_CA` centiamps before compile-time-proven `u32` multiply-shift.
    #[inline]
    #[must_use]
    pub const fn voltage_drop_floor<const MILLIOHMS: u32, const MAX_CA: u32>(
        self,
    ) -> DecivoltVoltage {
        let mag = self
            .abs_clamped::<MAX_CA>()
            .scale_ratio_floor::<MILLIOHMS, 10_000>();
        let fits_i16 = const { voltage_drop_fits_i16(MAX_CA, MILLIOHMS, false) };
        signed_decivolts_from_bounded_mag(mag, self.is_negative(), fits_i16)
    }

    /// Compute signed voltage drop `current * MILLIOHMS / 10_000` in decivolts, rounded half away from zero.
    ///
    /// Magnitude is clamped to `MAX_CA` centiamps before compile-time-proven `u32` multiply-shift.
    #[inline]
    #[must_use]
    pub const fn voltage_drop_round<const MILLIOHMS: u32, const MAX_CA: u32>(
        self,
    ) -> DecivoltVoltage {
        let mag = self
            .abs_clamped::<MAX_CA>()
            .scale_ratio_round::<MILLIOHMS, 10_000>();
        let fits_i16 = const { voltage_drop_fits_i16(MAX_CA, MILLIOHMS, true) };
        signed_decivolts_from_bounded_mag(mag, self.is_negative(), fits_i16)
    }

    /// Compute signed voltage drop `current * resistance / 10_000` in decivolts,
    /// rounded toward zero and saturating to `i16`.
    #[inline]
    #[must_use]
    pub const fn voltage_drop_floor_by(self, resistance: MilliohmResistance) -> DecivoltVoltage {
        let prod = saturating_mul_u32_u16(
            self.as_centiamps().unsigned_abs(),
            resistance.as_milliohms(),
        );
        let mag = div_const_u32::<10_000>(prod);
        signed_decivolts_from_mag(mag, self.is_negative())
    }

    /// Compute signed voltage drop `current * resistance / 10_000` in decivolts,
    /// rounded half away from zero and saturating to `i16`.
    #[inline]
    #[must_use]
    pub const fn voltage_drop_round_by(self, resistance: MilliohmResistance) -> DecivoltVoltage {
        let prod = saturating_mul_u32_u16(
            self.as_centiamps().unsigned_abs(),
            resistance.as_milliohms(),
        );
        let mag = div_const_u32::<10_000>(prod.saturating_add(5_000));
        signed_decivolts_from_mag(mag, self.is_negative())
    }
}

#[inline]
const fn saturating_mul_u32_u16(lhs: u32, rhs: u16) -> u32 {
    let [r0, r1] = rhs.to_le_bytes();
    let r = u32::from_le_bytes([r0, r1, 0, 0]);
    #[cfg(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32")))]
    {
        // Split 16x16 products so Cortex-M0 avoids `__aeabi_lmul`.
        let hi_prod = (lhs >> 16).wrapping_mul(r);
        if hi_prod > 0xffff {
            return u32::MAX;
        }
        let lo_prod = (lhs & 0xffff).wrapping_mul(r);
        let (sum, overflow) = (hi_prod << 16).overflowing_add(lo_prod);
        if overflow { u32::MAX } else { sum }
    }
    #[cfg(not(all(target_arch = "arm", target_os = "none", not(target_has_atomic = "32"))))]
    {
        lhs.saturating_mul(r)
    }
}

impl Mul<MilliohmResistance> for CentiampCurrent {
    type Output = DecivoltVoltage;

    /// Compute `centiamps * milliohms / 10_000` in decivolts, rounded toward zero and saturating to `i16`.
    #[inline]
    fn mul(self, rhs: MilliohmResistance) -> Self::Output {
        self.voltage_drop_floor_by(rhs)
    }
}

impl Mul<CentiampCurrent> for MilliohmResistance {
    type Output = DecivoltVoltage;

    #[inline]
    fn mul(self, rhs: CentiampCurrent) -> Self::Output {
        <CentiampCurrent as Mul<MilliohmResistance>>::mul(rhs, self)
    }
}

impl Mul<Current> for Voltage {
    type Output = Power;

    fn mul(self, rhs: Current) -> Self::Output {
        Power::from_watts(self.as_volts() * rhs.as_amps())
    }
}

impl Mul<Voltage> for Current {
    type Output = Power;

    fn mul(self, rhs: Voltage) -> Self::Output {
        Power::from_watts(self.as_amps() * rhs.as_volts())
    }
}

impl Div<Voltage> for Power {
    type Output = Current;

    fn div(self, rhs: Voltage) -> Self::Output {
        Current::from_amps(self.as_watts() / rhs.as_volts())
    }
}

impl Div<Current> for Power {
    type Output = Voltage;

    fn div(self, rhs: Current) -> Self::Output {
        Voltage::from_volts(self.as_watts() / rhs.as_amps())
    }
}

impl Div<Current> for Voltage {
    type Output = Resistance;

    fn div(self, rhs: Current) -> Self::Output {
        Resistance::from_ohms(self.as_volts() / rhs.as_amps())
    }
}

impl Div<Resistance> for Voltage {
    type Output = Current;

    fn div(self, rhs: Resistance) -> Self::Output {
        Current::from_amps(self.as_volts() / rhs.as_ohms())
    }
}

impl Mul<Resistance> for Current {
    type Output = Voltage;

    fn mul(self, rhs: Resistance) -> Self::Output {
        Voltage::from_volts(self.as_amps() * rhs.as_ohms())
    }
}

impl Mul<Current> for Resistance {
    type Output = Voltage;

    fn mul(self, rhs: Current) -> Self::Output {
        Voltage::from_volts(self.as_ohms() * rhs.as_amps())
    }
}

impl Mul<TickDuration> for Power {
    type Output = Energy;

    fn mul(self, rhs: TickDuration) -> Self::Output {
        Energy::from_joules(self.as_watts() * rhs.as_vesc_seconds().as_seconds())
    }
}
