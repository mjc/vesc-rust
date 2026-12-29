//! Boundary and saturation checks for fixed-point electrical integer units.

use vesc_math::BoundedU32;
use vescpkg_rs_units::{
    BoundedCentiampCurrent, CentiampCurrent, DeciampCurrent, DecivoltVoltage, MilliohmResistance,
};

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
