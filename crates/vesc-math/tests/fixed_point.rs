//! Exhaustive domain verification for division-free fixed-point helpers.

use vesc_math::scale_u8;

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
