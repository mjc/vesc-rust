//! Exhaustive and boundary verification for compile-time constant division
//! and bounded rational scaling.

use vesc_math::{
    BoundedU32, By, DivConst, div_ceil_const_u8, div_ceil_const_u16, div_ceil_const_u32,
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
fn bounded_u32_clamps_tries_and_scales_ratios() {
    assert_eq!(BoundedU32::<5_000>::default().get(), 0);
    assert_eq!(
        BoundedU32::<5_000>::try_new(5_000).map(BoundedU32::get),
        Some(5_000)
    );
    assert_eq!(BoundedU32::<5_000>::try_new(5_001), None);
    assert_eq!(BoundedU32::<5_000>::clamped(9_999).get(), 5_000);
    assert_eq!(
        BoundedU32::<5_000>::clamped(5_000).scale_ratio_floor::<180, 10_000>(),
        90
    );
    assert_eq!(
        BoundedU32::<5_000>::clamped(2_500).scale_ratio_round::<180, 10_000>(),
        45
    );
    assert_eq!(
        BoundedU32::<5_000>::clamped(1_000).scale_ratio_round::<1, 3>(),
        333
    );
    assert_eq!(
        BoundedU32::<5_000>::clamped(2_000).scale_ratio_round::<1, 3>(),
        667
    );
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
