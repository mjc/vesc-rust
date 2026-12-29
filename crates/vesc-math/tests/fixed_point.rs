//! Exhaustive domain verification for division-free fixed-point helpers.

use vesc_math::{
    div_rem_permille_by_10, div_rem_u16_by_10, div_u8_by_3, div_u16_by_10, div_u32_by_10_000,
    percent_floor_from_permille, percent_to_u8, scale_u8, scale_u8_by_tenths,
};

#[test]
fn div_u16_by_10_is_exact_for_all_u16() {
    for value in u16::MIN..=u16::MAX {
        assert_eq!(div_u16_by_10(value), value / 10, "value={value}");
    }
}

#[test]
fn div_rem_u16_by_10_is_exact_for_all_u16() {
    for value in u16::MIN..=u16::MAX {
        let (quotient, remainder) = div_rem_u16_by_10(value);
        assert_eq!(quotient, value / 10, "quotient for value={value}");
        assert_eq!(
            u16::from(remainder),
            value % 10,
            "remainder for value={value}"
        );
        assert!(remainder < 10, "remainder out of range for value={value}");
    }
}

#[test]
fn percent_floor_from_permille_is_exact_and_clamps_for_all_u16() {
    for permille in u16::MIN..=u16::MAX {
        let expected = permille.min(1_000) / 10;
        let actual = percent_floor_from_permille(permille);
        assert_eq!(u16::from(actual), expected, "permille={permille}");
        assert!(
            actual <= 100,
            "percent out of range for permille={permille}"
        );
    }
}

#[test]
fn scale_u8_by_tenths_is_exact_and_saturates_for_all_u8_pairs() {
    for value in u8::MIN..=u8::MAX {
        for tenths in u8::MIN..=u8::MAX {
            let expected = (u16::from(value) * u16::from(tenths.min(10))) / 10;
            let actual = scale_u8_by_tenths(value, tenths);
            assert_eq!(
                u16::from(actual),
                expected,
                "value={value}, tenths={tenths}"
            );
        }
    }
}

#[test]
fn helpers_evaluate_in_const_context() {
    const Q: u16 = div_u16_by_10(65_535);
    const QR: (u16, u8) = div_rem_u16_by_10(12_349);
    const PCT_MAX: u8 = percent_floor_from_permille(1_000);
    const PCT_SAT: u8 = percent_floor_from_permille(u16::MAX);
    const SCALED: u8 = scale_u8_by_tenths(255, 7);

    assert_eq!(Q, 6_553);
    assert_eq!(QR, (1_234, 9));
    assert_eq!(PCT_MAX, 100);
    assert_eq!(PCT_SAT, 100);
    assert_eq!(SCALED, 178);
}

#[test]
fn div_rem_permille_by_10_is_exact_and_clamps_for_all_u16() {
    for permille in u16::MIN..=u16::MAX {
        let clamped = permille.min(1_000);
        let (pct, rem) = div_rem_permille_by_10(permille);
        assert_eq!(u16::from(pct), clamped / 10, "permille={permille}");
        assert_eq!(u16::from(rem), clamped % 10, "permille={permille}");
        assert!(rem < 10);
    }
}

#[test]
fn percent_to_u8_is_exact_and_clamps_for_all_u8() {
    for percent in u8::MIN..=u8::MAX {
        let expected = (u16::from(percent.min(100)) * 255) / 100;
        assert_eq!(
            u16::from(percent_to_u8(percent)),
            expected,
            "percent={percent}"
        );
    }
}

#[test]
fn div_u32_by_10_000_matches_reference_across_boundaries() {
    for value in (0_u32..=200_000).chain([
        999_999,
        1_000_000,
        1_000_001,
        9_999_999,
        10_000_000,
        10_000_001,
        99_999_999,
        100_000_000,
        1_000_000_000,
        i32::MAX as u32,
        u32::MAX - 10_000,
        u32::MAX - 9_999,
        u32::MAX - 1,
        u32::MAX,
    ]) {
        assert_eq!(div_u32_by_10_000(value), value / 10_000, "value={value}");
    }
    for q in (1_u32..=429_496).step_by(97) {
        let base = q * 10_000;
        assert_eq!(div_u32_by_10_000(base - 1), q - 1);
        assert_eq!(div_u32_by_10_000(base), q);
        assert_eq!(div_u32_by_10_000(base + 9_999), q);
    }
}

#[test]
fn scale_u8_matches_reference_for_all_u8_pairs() {
    const SCALED: u8 = scale_u8(200, 128);
    const FULL: u8 = scale_u8(255, 255);
    assert_eq!(SCALED, 100);
    assert_eq!(FULL, 255);
    for value in u8::MIN..=u8::MAX {
        assert_eq!(scale_u8(value, 0), 0);
        assert_eq!(scale_u8(value, 255), value);
        for factor in u8::MIN..=u8::MAX {
            let expected = u8::try_from((u16::from(value) * u16::from(factor) + 127) / 255)
                .expect("scaled value fits in u8");
            let actual = scale_u8(value, factor);
            assert_eq!(actual, expected, "value={value}, factor={factor}");
            assert_eq!(
                actual,
                scale_u8(factor, value),
                "non-commutative for value={value}, factor={factor}"
            );
        }
    }
}

#[test]
fn div_u8_by_3_is_exact_for_all_u8() {
    const MAX_DIV3: u8 = div_u8_by_3(u8::MAX);
    assert_eq!(MAX_DIV3, 85);
    for value in u8::MIN..=u8::MAX {
        assert_eq!(div_u8_by_3(value), value / 3, "value={value}");
    }
}
