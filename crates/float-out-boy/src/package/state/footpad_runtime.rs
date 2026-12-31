use super::FloatOutBoyPackageState;
use crate::protocol::{
    FloatOutBoyFootpadAdcMapping, FloatOutBoyFootpadSample, FloatOutBoyFootpadState,
};
use vescpkg_rs::{AdcVoltage, Voltage};

#[derive(Clone, Copy)]
struct PhysicalChannel {
    reading: Voltage,
    threshold: Voltage,
}

impl PhysicalChannel {
    fn pressed(self) -> bool {
        self.threshold.is_zero() || self.reading > self.threshold
    }
}

#[inline]
pub(super) fn refresh(state: &mut FloatOutBoyPackageState, adc1: AdcVoltage, adc2: AdcVoltage) {
    // C map: state derives footpad sensor state from raw ADC volts at
    // `third_party/float-out-boy/src/footpad_sensor.c:28-61`.
    let adc1 = adc1.voltage();
    let adc2 = adc2.voltage();
    let faults = state.config.faults();
    let mapping = state.config.footpad_adc_mapping();
    let (left_voltage, right_voltage) = mapping.logical_voltages(adc1, adc2);
    let sample = FloatOutBoyFootpadSample::new(
        left_voltage,
        right_voltage,
        sensor_state(
            PhysicalChannel {
                reading: adc1,
                threshold: faults.adc1_voltage(),
            },
            PhysicalChannel {
                reading: adc2,
                threshold: faults.adc2_voltage(),
            },
            mapping,
        ),
    );

    state.all_data_payloads.set_footpad(sample);
}

#[inline]
fn sensor_state(
    adc1: PhysicalChannel,
    adc2: PhysicalChannel,
    mapping: FloatOutBoyFootpadAdcMapping,
) -> FloatOutBoyFootpadState {
    let adc1_on = adc1.pressed();
    let adc2_on = adc2.pressed();

    if adc1.threshold.is_zero() || adc2.threshold.is_zero() {
        return if adc1_on && adc2_on {
            FloatOutBoyFootpadState::Both
        } else {
            FloatOutBoyFootpadState::None
        };
    }

    match (mapping, adc1_on, adc2_on) {
        (_, true, true) => FloatOutBoyFootpadState::Both,
        (FloatOutBoyFootpadAdcMapping::Direct, true, false)
        | (FloatOutBoyFootpadAdcMapping::Swapped, false, true) => FloatOutBoyFootpadState::Left,
        (FloatOutBoyFootpadAdcMapping::Direct, false, true)
        | (FloatOutBoyFootpadAdcMapping::Swapped, true, false) => FloatOutBoyFootpadState::Right,
        (_, false, false) => FloatOutBoyFootpadState::None,
    }
}

#[test]
fn refloat_footpad_thresholds_follow_physical_channels_when_swapped() {
    use FloatOutBoyFootpadAdcMapping::{Direct, Swapped};
    use FloatOutBoyFootpadState::{Both, Left, None, Right};
    for first in [0.0_f32, 0.5, 1.5, 2.5] {
        for second in [0.0_f32, 0.5, 1.5, 2.5] {
            for a in [-1.0, first.next_down(), first, first.next_up(), 3.3] {
                for b in [-1.0, second.next_down(), second, second.next_up(), 3.3] {
                    let adc1 = PhysicalChannel {
                        reading: Voltage::from_volts(a),
                        threshold: Voltage::from_volts(first),
                    };
                    let adc2 = PhysicalChannel {
                        reading: Voltage::from_volts(b),
                        threshold: Voltage::from_volts(second),
                    };
                    let direct = sensor_state(adc1, adc2, Direct);
                    let swapped = sensor_state(adc1, adc2, Swapped);
                    let expected = match (first, second) {
                        (0.0, 0.0) => Both,
                        (0.0, _) => {
                            if b > second {
                                Both
                            } else {
                                None
                            }
                        }
                        (_, 0.0) => {
                            if a > first {
                                Both
                            } else {
                                None
                            }
                        }
                        _ => match (a > first, b > second) {
                            (true, true) => Both,
                            (true, false) => Left,
                            (false, true) => Right,
                            (false, false) => None,
                        },
                    };
                    assert_eq!(direct, expected);
                    assert_eq!(
                        swapped,
                        match direct {
                            Left => Right,
                            Right => Left,
                            other => other,
                        }
                    );
                }
            }
        }
    }
}
