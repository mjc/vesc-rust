//! Exhaustive domain verification for division-free fixed-point helpers.

use vescpkg_rs_units::{
    div_rem_u16_by_10, div_u16_by_10, percent_floor_from_permille, scale_u8_by_tenths,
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
