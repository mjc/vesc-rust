//! Compare all byte-sized steps with widened signed arithmetic.

use vescpkg_rs_units::slew_toward_i8;

#[test]
fn every_signed_endpoint_and_unsigned_step() {
    for current in i8::MIN..=i8::MAX {
        for target in i8::MIN..=i8::MAX {
            let delta = i16::from(target) - i16::from(current);
            for step in 0..=u8::MAX {
                let limit = i16::from(step);
                let expected = i16::from(current) + delta.clamp(-limit, limit);
                assert_eq!(
                    i16::from(slew_toward_i8(current, target, step)),
                    expected,
                    "from {current} to {target} by {step}",
                );
            }
        }
    }
}
