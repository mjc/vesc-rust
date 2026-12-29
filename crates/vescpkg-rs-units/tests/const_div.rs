//! Exhaustive and boundary verification for compile-time constant division
//! and bounded rational scaling.

use vescpkg_rs_units::{
    BoundedCentiampCurrent, BoundedU32, By, CentiampCurrent, DeciampCurrent, DecivoltVoltage,
    DivConst, MilliohmResistance, div_ceil_const_u8, div_ceil_const_u16, div_ceil_const_u32,
    div_const_u8, div_const_u16, div_const_u32, div_rem_const_u8, div_rem_const_u16,
    div_rem_const_u32, rem_const_u8, rem_const_u16, rem_const_u32, scale_ratio_floor,
    scale_ratio_round,
};

#[test]
fn all_u8_divisors_match_reference_for_div_rem_and_ceil() {
    macro_rules! check_div {
        ($($d:literal),+ $(,)?) => {
            $(
                for x in 0_u8..=u8::MAX {
                    let d = $d;
                    let q = x.div_const::<$d>();
                    let r = x.rem_const::<$d>();
                    let qr = x.div_rem_const::<$d>();
                    let c = x.div_ceil_const::<$d>();
                    assert_eq!(q, x / d, "u8 {x} / {d}");
                    assert_eq!(r, x % d, "u8 {x} % {d}");
                    assert_eq!(qr, (q, r));
                    assert_eq!(x / By::<$d>, q);
                    assert_eq!(x % By::<$d>, r);
                    assert_eq!(c, x.div_ceil(d), "u8 ceil({x} / {d})");
                }
            )+
        };
    }

    check_div!(
        1, 2, 3, 5, 6, 7, 10, 16, 18, 43, 60, 100, 127, 128, 254, 255
    );
}

#[test]
fn u16_const_div_matches_reference_exhaustively_for_common_divisors() {
    macro_rules! check_u16 {
        ($($d:literal),+ $(,)?) => {
            $(
                for x in 0_u16..=u16::MAX {
                    let d = $d;
                    let (q, r) = x.div_rem_const::<$d>();
                    assert_eq!(q, x / d, "u16 {x} / {d}");
                    assert_eq!(r, x % d, "u16 {x} % {d}");
                    assert_eq!(x / By::<$d>, q);
                    assert_eq!(x % By::<$d>, r);
                    assert_eq!(x.div_ceil_const::<$d>(), x.div_ceil(d));
                }
            )+
        };
    }

    check_u16!(1, 3, 6, 10, 18, 43, 100, 1_000, 10_000, 65_535);
}

#[test]
fn u32_const_div_matches_reference_across_boundaries() {
    macro_rules! check_u32 {
        ($($d:literal),+ $(,)?) => {
            $(
                for x in (0_u32..=2_000).chain([
                    $d - 1,
                    $d,
                    $d + 1,
                    65_535,
                    65_536,
                    1_000_000,
                    i32::MAX as u32,
                    u32::MAX - $d,
                    u32::MAX - 1,
                    u32::MAX,
                ]) {
                    let d = $d;
                    let (q, r) = x.div_rem_const::<$d>();
                    assert_eq!(q, x / d, "u32 {x} / {d}");
                    assert_eq!(r, x % d, "u32 {x} % {d}");
                    assert_eq!(x / By::<$d>, q);
                    assert_eq!(x % By::<$d>, r);
                    assert_eq!(x.div_ceil_const::<$d>(), x.div_ceil(d));
                }
            )+
        };
    }

    check_u32!(1, 2, 3, 6, 10, 18, 43, 60, 100, 1_000, 3_600, 10_000);
}

#[test]
fn battery_sag_bounded_ratios_match_reference_and_signed_extremes() {
    const SAG_180: u32 = scale_ratio_floor::<180, 10_000, 5_000>(5_000);
    assert_eq!(SAG_180, 90);
    macro_rules! check_r {
        ($($r:literal),+ $(,)?) => {
            $(
                for current in (-5_001_i32..=5_001).chain([i32::MIN, i32::MAX]) {
                    let mag = current.unsigned_abs();
                    let clamped = mag.min(5_000);
                    let expected_floor = clamped * $r / 10_000;
                    let expected_round = (clamped * $r + 5_000) / 10_000;
                    assert_eq!(
                        scale_ratio_floor::<$r, 10_000, 5_000>(mag),
                        expected_floor,
                        "floor R={} mag={mag}",
                        $r
                    );
                    assert_eq!(
                        scale_ratio_round::<$r, 10_000, 5_000>(mag),
                        expected_round,
                        "round R={} mag={mag}",
                        $r
                    );
                }
            )+
        };
    }

    check_r!(180, 220, 240, 260);
}

#[test]
fn electrical_integer_units_compute_exact_voltage_drops_and_saturate() {
    assert_eq!(BoundedU32::<5_000>::try_new(5_001), None);
    assert_eq!(BoundedU32::<5_000>::clamped(9_999).get(), 5_000);
    assert_eq!(
        CentiampCurrent::from_centiamps(-5_000)
            .abs_clamped::<5_000>()
            .scale_ratio_floor::<180, 10_000>(),
        90
    );

    let resistance = MilliohmResistance::from_milliohms(180);
    for current_ca in (-5_001_i32..=5_001).chain([i32::MIN, i32::MAX]) {
        let current = CentiampCurrent::from_centiamps(current_ca);
        let mag_clamped = current_ca.unsigned_abs().min(5_000);
        let sign = if current_ca < 0 { -1_i16 } else { 1_i16 };
        let expected_floor = sign * i16::try_from(mag_clamped * 180 / 10_000).unwrap();
        let expected_round = sign * i16::try_from((mag_clamped * 180 + 5_000) / 10_000).unwrap();
        assert_eq!(
            current.voltage_drop_floor::<180, 5_000>(),
            DecivoltVoltage::from_decivolts(expected_floor),
            "floor current={current_ca}"
        );
        assert_eq!(
            current.voltage_drop_round::<180, 5_000>(),
            DecivoltVoltage::from_decivolts(expected_round),
            "round current={current_ca}"
        );
    }

    assert_eq!(
        CentiampCurrent::from_centiamps(2_500) * resistance,
        DecivoltVoltage::from_decivolts(45)
    );
    assert_eq!(
        resistance * CentiampCurrent::from_centiamps(-2_500),
        DecivoltVoltage::from_decivolts(-45)
    );
    assert_eq!(
        CentiampCurrent::from_centiamps(i32::MAX) * MilliohmResistance::from_milliohms(u16::MAX),
        DecivoltVoltage::from_decivolts(i16::MAX)
    );
    assert_eq!(
        CentiampCurrent::from_centiamps(i32::MIN) * MilliohmResistance::from_milliohms(u16::MAX),
        DecivoltVoltage::from_decivolts(i16::MIN)
    );
    assert!(
        (CentiampCurrent::from_centiamps(50_025)
            .as_current()
            .as_amps()
            - 500.25)
            .abs()
            < 1e-4
    );
    assert!(
        (CentiampCurrent::from_centiamps(-50_025)
            .as_current()
            .as_amps()
            + 500.25)
            .abs()
            < 1e-4
    );
    assert!(
        (MilliohmResistance::from_milliohms(180)
            .as_resistance()
            .as_ohms()
            - 0.18)
            .abs()
            < 1e-6
    );
    assert!((DecivoltVoltage::from_decivolts(504).as_voltage().as_volts() - 50.4).abs() < 1e-4);
}

#[test]
fn root_exported_const_div_fns_work_in_const_and_runtime_contexts() {
    const Q8: u8 = div_const_u8::<10>(255);
    const R8: u8 = rem_const_u8::<10>(255);
    const QR8: (u8, u8) = div_rem_const_u8::<10>(255);
    const C8: u8 = div_ceil_const_u8::<10>(255);
    const C8_MAX: u8 = div_ceil_const_u8::<1>(u8::MAX);
    const Q16: u16 = div_const_u16::<100>(65_535);
    const R16: u16 = rem_const_u16::<100>(65_535);
    const QR16: (u16, u16) = div_rem_const_u16::<100>(65_535);
    const C16: u16 = div_ceil_const_u16::<100>(65_535);
    const C16_MAX: u16 = div_ceil_const_u16::<1>(u16::MAX);
    const Q32: u32 = div_const_u32::<10_000>(u32::MAX);
    const R32: u32 = rem_const_u32::<10_000>(u32::MAX);
    const QR32: (u32, u32) = div_rem_const_u32::<10_000>(u32::MAX);
    const C32: u32 = div_ceil_const_u32::<10_000>(u32::MAX);
    const C32_MAX: u32 = div_ceil_const_u32::<1>(u32::MAX);

    assert_eq!((Q8, R8, QR8, C8, C8_MAX), (25, 5, (25, 5), 26, u8::MAX));
    assert_eq!(
        (Q16, R16, QR16, C16, C16_MAX),
        (655, 35, (655, 35), 656, u16::MAX)
    );
    assert_eq!(
        (Q32, R32, QR32, C32, C32_MAX),
        (429_496, 7_295, (429_496, 7_295), 429_497, u32::MAX)
    );

    for x in 0_u8..=u8::MAX {
        assert_eq!(div_const_u8::<10>(x), x / 10);
        assert_eq!(rem_const_u8::<10>(x), x % 10);
        assert_eq!(div_rem_const_u8::<10>(x), (x / 10, x % 10));
        assert_eq!(div_ceil_const_u8::<10>(x), x.div_ceil(10));

        assert_eq!(div_const_u8::<256>(x), 0);
        assert_eq!(rem_const_u8::<256>(x), x);
        assert_eq!(div_rem_const_u8::<256>(x), (0, x));
        assert_eq!(div_ceil_const_u8::<256>(x), u8::from(x > 0));

        assert_eq!(div_const_u8::<1_000>(x), 0);
        assert_eq!(rem_const_u8::<1_000>(x), x);
        assert_eq!(div_rem_const_u8::<1_000>(x), (0, x));
        assert_eq!(div_ceil_const_u8::<1_000>(x), u8::from(x > 0));
    }

    for x in [0_u16, 1, 255, 256, 32_767, 32_768, 65_534, 65_535] {
        assert_eq!(div_const_u16::<100>(x), x / 100);
        assert_eq!(rem_const_u16::<100>(x), x % 100);
        assert_eq!(div_rem_const_u16::<100>(x), (x / 100, x % 100));
        assert_eq!(div_ceil_const_u16::<100>(x), x.div_ceil(100));

        assert_eq!(div_const_u16::<65_536>(x), 0);
        assert_eq!(rem_const_u16::<65_536>(x), x);
        assert_eq!(div_rem_const_u16::<65_536>(x), (0, x));
        assert_eq!(div_ceil_const_u16::<65_536>(x), u16::from(x > 0));

        assert_eq!(div_const_u16::<100_000>(x), 0);
        assert_eq!(rem_const_u16::<100_000>(x), x);
        assert_eq!(div_rem_const_u16::<100_000>(x), (0, x));
        assert_eq!(div_ceil_const_u16::<100_000>(x), u16::from(x > 0));
    }

    assert_eq!(div_ceil_const_u8::<254>(u8::MAX), 2);
    assert_eq!(div_ceil_const_u8::<255>(u8::MAX), 1);
    assert_eq!(div_ceil_const_u16::<65_534>(u16::MAX), 2);
    assert_eq!(div_ceil_const_u16::<65_535>(u16::MAX), 1);
    assert_eq!(div_ceil_const_u32::<{ u32::MAX - 1 }>(u32::MAX), 2);
    assert_eq!(div_ceil_const_u32::<{ u32::MAX }>(u32::MAX), 1);
}

#[test]
fn root_exported_u32_mulhi_divisors_match_reference() {
    macro_rules! check_u32_mulhi {
        ($($d:expr),+ $(,)?) => {
            $(
                {
                    const D: u32 = $d;
                    const QC: u32 = div_const_u32::<{ $d }>(u32::MAX);
                    const RC: u32 = rem_const_u32::<{ $d }>(u32::MAX);
                    const QRC: (u32, u32) = div_rem_const_u32::<{ $d }>(u32::MAX);
                    const CC: u32 = div_ceil_const_u32::<{ $d }>(u32::MAX);
                    assert_eq!(QC, u32::MAX / D);
                    assert_eq!(RC, u32::MAX % D);
                    assert_eq!(QRC, (QC, RC));
                    assert_eq!(CC, u32::MAX.div_ceil(D));

                    for x in (0_u32..=256).chain([
                        D - 1,
                        D,
                        D.saturating_add(1),
                        D.saturating_mul(2).saturating_sub(1),
                        D.saturating_mul(2),
                        65_535,
                        65_536,
                        0x7fff_ffff,
                        0x8000_0000,
                        u32::MAX - D,
                        u32::MAX - 1,
                        u32::MAX,
                    ]) {
                        let q = div_const_u32::<{ $d }>(x);
                        let r = rem_const_u32::<{ $d }>(x);
                        let qr = div_rem_const_u32::<{ $d }>(x);
                        let c = div_ceil_const_u32::<{ $d }>(x);
                        assert_eq!(q, x / D, "u32 div {x} / {D}");
                        assert_eq!(r, x % D, "u32 rem {x} % {D}");
                        assert_eq!(qr, (q, r), "u32 div_rem {x} / {D}");
                        assert_eq!(c, x.div_ceil(D), "u32 ceil({x} / {D})");
                    }
                }
            )+
        };
    }

    check_u32_mulhi!(
        65_537,
        100_003,
        1_000_000,
        0x7fff_ffff,
        0x8000_0001,
        u32::MAX - 1,
        u32::MAX
    );
}

#[test]
fn scale_ratio_round_odd_denominators_and_wider_fallback() {
    macro_rules! check_round_ratio {
        ($num:literal, $den:literal, $max_in:literal) => {{
            let num: u64 = $num;
            let den: u64 = $den;
            for x in (0_u32..=$max_in).chain([$max_in + 1, u32::MAX]) {
                let bounded = x.min($max_in);
                let exact = u32::try_from((u64::from(bounded) * num + (den / 2)) / den).unwrap();
                assert_eq!(
                    scale_ratio_round::<$num, $den, $max_in>(x),
                    exact,
                    "round {}/{}, max={}, x={x}",
                    $num,
                    $den,
                    $max_in
                );
            }
        }};
    }

    check_round_ratio!(1, 3, 1_000);
    check_round_ratio!(2, 3, 1_000);
    check_round_ratio!(1, 5, 1_000);
    check_round_ratio!(3, 7, 1_000);
    check_round_ratio!(1, 9, 1_000);
    check_round_ratio!(7, 11, 1_000);
    check_round_ratio!(240, 10_000, 5_000);

    // Wider-fallback ratios where single u32 multiply-shift does not fit.
    for x in [
        0_u32,
        1,
        27,
        28,
        55,
        56,
        5_000,
        50_000,
        99_999,
        100_000,
        100_001,
        u32::MAX,
    ] {
        let bounded = x.min(100_000);
        let expected_floor = u32::try_from((u64::from(bounded) * 180) / 10_000).unwrap();
        let expected_round = u32::try_from((u64::from(bounded) * 180 + 5_000) / 10_000).unwrap();
        assert_eq!(
            scale_ratio_floor::<180, 10_000, 100_000>(x),
            expected_floor,
            "wider floor at x={x}"
        );
        assert_eq!(
            scale_ratio_round::<180, 10_000, 100_000>(x),
            expected_round,
            "wider round at x={x}"
        );
    }
}

#[test]
fn bounded_centiamp_current_api_and_voltage_drop() {
    let default_bounded = BoundedCentiampCurrent::<5_000>::default();
    assert_eq!(default_bounded.as_centiamps(), CentiampCurrent::ZERO);
    assert_eq!(default_bounded.magnitude().get(), 0);

    assert_eq!(
        BoundedCentiampCurrent::<5_000>::try_new(CentiampCurrent::from_centiamps(5_000))
            .map(BoundedCentiampCurrent::as_centiamps),
        Some(CentiampCurrent::from_centiamps(5_000))
    );
    assert_eq!(
        BoundedCentiampCurrent::<5_000>::try_new(CentiampCurrent::from_centiamps(-5_000))
            .map(BoundedCentiampCurrent::as_centiamps),
        Some(CentiampCurrent::from_centiamps(-5_000))
    );
    assert_eq!(
        BoundedCentiampCurrent::<5_000>::try_new(CentiampCurrent::from_centiamps(5_001)),
        None
    );
    assert_eq!(
        BoundedCentiampCurrent::<5_000>::try_new(CentiampCurrent::from_centiamps(-5_001)),
        None
    );
    assert_eq!(
        BoundedCentiampCurrent::<5_000>::try_new(CentiampCurrent::MIN),
        None
    );

    let clamped_hi = BoundedCentiampCurrent::<5_000>::clamped(CentiampCurrent::MAX);
    assert_eq!(
        clamped_hi.as_centiamps(),
        CentiampCurrent::from_centiamps(5_000)
    );
    assert_eq!(clamped_hi.magnitude().get(), 5_000);

    let clamped_lo = BoundedCentiampCurrent::<5_000>::clamped(CentiampCurrent::MIN);
    assert_eq!(
        clamped_lo.as_centiamps(),
        CentiampCurrent::from_centiamps(-5_000)
    );
    assert_eq!(clamped_lo.magnitude().get(), 5_000);

    for current_ca in (-5_001_i32..=5_001).chain([i32::MIN, i32::MAX]) {
        let current = CentiampCurrent::from_centiamps(current_ca);
        let bounded = current.clamped_to::<5_000>();
        assert_eq!(bounded, BoundedCentiampCurrent::<5_000>::clamped(current));
        let mag_clamped = current_ca.unsigned_abs().min(5_000);
        assert_eq!(bounded.magnitude().get(), mag_clamped);
        let sign = if current_ca < 0 { -1_i16 } else { 1_i16 };
        let expected_floor = sign * i16::try_from(mag_clamped * 180 / 10_000).unwrap();
        let expected_round = sign * i16::try_from((mag_clamped * 180 + 5_000) / 10_000).unwrap();
        assert_eq!(
            bounded.voltage_drop_floor::<180>(),
            DecivoltVoltage::from_decivolts(expected_floor),
            "bounded floor current={current_ca}"
        );
        assert_eq!(
            bounded.voltage_drop_round::<180>(),
            DecivoltVoltage::from_decivolts(expected_round),
            "bounded round current={current_ca}"
        );
    }
}

#[test]
fn scalar_int_and_signed_int_unit_methods() {
    macro_rules! check_signed {
        ($ty:ident, $from:ident) => {{
            assert!($ty::ZERO.is_zero());
            assert!(!$ty::ZERO.is_positive());
            assert!(!$ty::ZERO.is_negative());
            assert!($ty::$from(1).is_positive());
            assert!($ty::$from(-1).is_negative());
            assert_eq!($ty::MAX.saturating_add($ty::$from(1)), $ty::MAX);
            assert_eq!($ty::MIN.saturating_sub($ty::$from(1)), $ty::MIN);
            assert_eq!($ty::MIN.saturating_neg(), $ty::MAX);
            assert_eq!($ty::MIN.saturating_abs(), $ty::MAX);
            assert_eq!($ty::$from(-7).saturating_neg(), $ty::$from(7));
            assert_eq!($ty::$from(-7).saturating_abs(), $ty::$from(7));
            assert_eq!($ty::$from(-5).min($ty::$from(3)), $ty::$from(-5));
            assert_eq!($ty::$from(-5).max($ty::$from(3)), $ty::$from(3));
            assert_eq!(
                $ty::$from(-10).clamp($ty::$from(-5), $ty::$from(5)),
                $ty::$from(-5)
            );
            assert_eq!(
                $ty::$from(10).clamp($ty::$from(-5), $ty::$from(5)),
                $ty::$from(5)
            );
            assert_eq!(
                $ty::$from(2).clamp($ty::$from(-5), $ty::$from(5)),
                $ty::$from(2)
            );
            // Inverted bounds must clamp without panicking.
            assert_eq!(
                $ty::$from(-10).clamp($ty::$from(5), $ty::$from(-5)),
                $ty::$from(-5)
            );
            assert_eq!(
                $ty::$from(10).clamp($ty::$from(5), $ty::$from(-5)),
                $ty::$from(5)
            );
            assert_eq!(
                $ty::$from(2).clamp($ty::$from(5), $ty::$from(-5)),
                $ty::$from(2)
            );
        }};
    }

    check_signed!(DecivoltVoltage, from_decivolts);
    check_signed!(DeciampCurrent, from_deciamps);
    check_signed!(CentiampCurrent, from_centiamps);

    assert!(MilliohmResistance::ZERO.is_zero());
    assert!(!MilliohmResistance::from_milliohms(1).is_zero());
    assert_eq!(MilliohmResistance::MIN, MilliohmResistance::ZERO);
    assert_eq!(
        MilliohmResistance::MAX.saturating_add(MilliohmResistance::from_milliohms(1)),
        MilliohmResistance::MAX
    );
    assert_eq!(
        MilliohmResistance::ZERO.saturating_sub(MilliohmResistance::from_milliohms(1)),
        MilliohmResistance::ZERO
    );
    assert_eq!(
        MilliohmResistance::from_milliohms(180).min(MilliohmResistance::from_milliohms(220)),
        MilliohmResistance::from_milliohms(180)
    );
    assert_eq!(
        MilliohmResistance::from_milliohms(180).max(MilliohmResistance::from_milliohms(220)),
        MilliohmResistance::from_milliohms(220)
    );
    assert_eq!(
        MilliohmResistance::from_milliohms(100).clamp(
            MilliohmResistance::from_milliohms(150),
            MilliohmResistance::from_milliohms(250)
        ),
        MilliohmResistance::from_milliohms(150)
    );
    assert_eq!(
        MilliohmResistance::from_milliohms(300).clamp(
            MilliohmResistance::from_milliohms(250),
            MilliohmResistance::from_milliohms(150)
        ),
        MilliohmResistance::from_milliohms(250)
    );
}

#[test]
fn centiamp_large_float_conversion_and_deciamp_conversions() {
    assert_eq!(
        CentiampCurrent::from_centiamps(10_000_025)
            .as_current()
            .as_amps(),
        100_000.25
    );
    assert_eq!(
        CentiampCurrent::from_centiamps(-100_000_000)
            .as_current()
            .as_amps(),
        -1_000_000.0
    );

    assert_eq!(
        DeciampCurrent::from_deciamps(0).as_centiamps(),
        CentiampCurrent::ZERO
    );
    assert_eq!(
        DeciampCurrent::from_deciamps(123).as_centiamps(),
        CentiampCurrent::from_centiamps(1_230)
    );
    assert_eq!(
        DeciampCurrent::from_deciamps(-123).as_centiamps(),
        CentiampCurrent::from_centiamps(-1_230)
    );
    assert_eq!(
        DeciampCurrent::MAX.as_centiamps(),
        CentiampCurrent::from_centiamps(327_670)
    );
    assert_eq!(
        DeciampCurrent::MIN.as_centiamps(),
        CentiampCurrent::from_centiamps(-327_680)
    );

    assert_eq!(
        CentiampCurrent::from_centiamps(1_239).as_deciamps_floor(),
        DeciampCurrent::from_deciamps(123)
    );
    assert_eq!(
        CentiampCurrent::from_centiamps(-1_239).as_deciamps_floor(),
        DeciampCurrent::from_deciamps(-123)
    );
    assert_eq!(
        CentiampCurrent::MAX.as_deciamps_floor(),
        DeciampCurrent::MAX
    );
    assert_eq!(
        CentiampCurrent::MIN.as_deciamps_floor(),
        DeciampCurrent::MIN
    );
}

#[test]
fn dynamic_voltage_drop_and_lcm_sag_compensation() {
    let resistance = MilliohmResistance::from_milliohms(180);
    for current_ca in -5_001_i32..=5_001 {
        let current = CentiampCurrent::from_centiamps(current_ca);
        let mag = current_ca.unsigned_abs();
        let sign = if current_ca < 0 { -1_i16 } else { 1_i16 };
        let expected_floor = sign * i16::try_from(mag * 180 / 10_000).unwrap();
        let expected_round = sign * i16::try_from((mag * 180 + 5_000) / 10_000).unwrap();
        assert_eq!(
            current.voltage_drop_floor_by(resistance),
            DecivoltVoltage::from_decivolts(expected_floor),
            "dynamic floor current={current_ca}"
        );
        assert_eq!(
            current.voltage_drop_round_by(resistance),
            DecivoltVoltage::from_decivolts(expected_round),
            "dynamic round current={current_ca}"
        );
    }

    assert_eq!(
        CentiampCurrent::MAX.voltage_drop_floor_by(MilliohmResistance::MAX),
        DecivoltVoltage::MAX
    );
    assert_eq!(
        CentiampCurrent::MIN.voltage_drop_floor_by(MilliohmResistance::MAX),
        DecivoltVoltage::MIN
    );
    assert_eq!(
        CentiampCurrent::MAX.voltage_drop_round_by(MilliohmResistance::MAX),
        DecivoltVoltage::MAX
    );
    assert_eq!(
        CentiampCurrent::MIN.voltage_drop_round_by(MilliohmResistance::MAX),
        DecivoltVoltage::MIN
    );
    assert_eq!(
        CentiampCurrent::MAX * MilliohmResistance::MAX,
        DecivoltVoltage::MAX
    );
    assert_eq!(
        CentiampCurrent::MIN * MilliohmResistance::MAX,
        DecivoltVoltage::MIN
    );

    let pack_voltage = DecivoltVoltage::from_decivolts(504);
    let current = CentiampCurrent::from_centiamps(2_500);
    let compensated = pack_voltage.saturating_add(
        current
            .clamped_to::<5_000>()
            .voltage_drop_floor::<180>()
            .clamp(
                DecivoltVoltage::from_decivolts(-150),
                DecivoltVoltage::from_decivolts(150),
            ),
    );
    assert_eq!(compensated, DecivoltVoltage::from_decivolts(549));

    let regen_compensated = pack_voltage.saturating_add(
        CentiampCurrent::from_centiamps(-9_999)
            .clamped_to::<5_000>()
            .voltage_drop_floor::<180>()
            .clamp(
                DecivoltVoltage::from_decivolts(-150),
                DecivoltVoltage::from_decivolts(150),
            ),
    );
    assert_eq!(regen_compensated, DecivoltVoltage::from_decivolts(414));
}
