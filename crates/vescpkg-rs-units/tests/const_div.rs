//! Exhaustive and boundary verification for compile-time constant division
//! and bounded rational scaling.

use vescpkg_rs_units::{By, DivConst, scale_ratio_floor, scale_ratio_round};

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
