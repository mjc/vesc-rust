//! Electrical unit newtypes and obvious dimensional arithmetic.

use core::ops::{Div, Mul};

use crate::battery::Energy;
use crate::const_div::{BoundedU32, div_const_u32, scale_ratio_floor, scale_ratio_round};
use crate::time::TickDuration;
use crate::{scalar_int_unit, scalar_unit};

scalar_unit!(Voltage, from_volts, as_volts, "volts");
scalar_int_unit!(
    DecivoltVoltage,
    from_decivolts,
    as_decivolts,
    i16,
    "tenths of a volt"
);
scalar_unit!(Current, from_amps, as_amps, "amps");
scalar_int_unit!(
    DeciampCurrent,
    from_deciamps,
    as_deciamps,
    i16,
    "tenths of an amp"
);
scalar_int_unit!(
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
}

impl MilliohmResistance {
    /// Convert the unsigned fixed-point value to resistance in ohms.
    #[must_use]
    pub fn as_resistance(self) -> Resistance {
        Resistance::from_ohms(f32::from(self.as_milliohms()) * 0.001)
    }
}

#[inline]
const fn signed_decivolts_from_mag(mag: u32, negative: bool) -> DecivoltVoltage {
    let clamped = if mag > 32_767 {
        if negative { i16::MIN } else { i16::MAX }
    } else {
        let [b0, b1, _, _] = mag.to_le_bytes();
        let pos = i16::from_le_bytes([b0, b1]);
        if negative { pos.wrapping_neg() } else { pos }
    };
    DecivoltVoltage::from_decivolts(clamped)
}

impl CentiampCurrent {
    /// Convert the signed fixed-point value to current in amps.
    #[must_use]
    pub fn as_current(self) -> Current {
        let mag = self.as_centiamps().unsigned_abs();
        let whole_amps = div_const_u32::<100>(mag);
        let frac_ca = mag.wrapping_sub(whole_amps.wrapping_mul(100));
        let whole_f32 =
            f32::from(u16::try_from(whole_amps.min(u32::from(u16::MAX))).unwrap_or(u16::MAX));
        let frac_f32 = f32::from(frac_ca.to_le_bytes()[0]) * 0.01;
        let amps = whole_f32 + frac_f32;
        Current::from_amps(if self.as_centiamps() < 0 { -amps } else { amps })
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
        let mag =
            scale_ratio_floor::<MILLIOHMS, 10_000, MAX_CA>(self.as_centiamps().unsigned_abs());
        signed_decivolts_from_mag(mag, self.as_centiamps() < 0)
    }

    /// Compute signed voltage drop `current * MILLIOHMS / 10_000` in decivolts, rounded half away from zero.
    ///
    /// Magnitude is clamped to `MAX_CA` centiamps before compile-time-proven `u32` multiply-shift.
    #[inline]
    #[must_use]
    pub const fn voltage_drop_round<const MILLIOHMS: u32, const MAX_CA: u32>(
        self,
    ) -> DecivoltVoltage {
        let mag =
            scale_ratio_round::<MILLIOHMS, 10_000, MAX_CA>(self.as_centiamps().unsigned_abs());
        signed_decivolts_from_mag(mag, self.as_centiamps() < 0)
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
        let prod = saturating_mul_u32_u16(self.as_centiamps().unsigned_abs(), rhs.as_milliohms());
        let mag = div_const_u32::<10_000>(prod);
        signed_decivolts_from_mag(mag, self.as_centiamps() < 0)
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
