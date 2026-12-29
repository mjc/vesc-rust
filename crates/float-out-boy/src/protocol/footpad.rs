//! Footpad protocol types backed by [`refloat_protocol`].

pub use refloat_protocol::FootpadState as FloatOutBoyFootpadState;
use vescpkg_rs::Voltage;

/// Float Out Boy footpad ADC sample and decoded state.
///
/// C map: `adc_left`, `adc_right`, and `state` in the pinned cutoff's
/// `third_party/float-out-boy/src/footpad_sensor.h`.
#[derive(Debug, Default, Clone, Copy, PartialEq, vescpkg_rs::SeqlockField)]
#[seqlock(default_init)]
pub struct FloatOutBoyFootpadSample {
    left_voltage: Voltage,
    right_voltage: Voltage,
    #[seqlock(
        via = u8,
        encode = FloatOutBoyFootpadState::id,
        decode = decode_footpad_state,
    )]
    state: FloatOutBoyFootpadState,
}

fn decode_footpad_state(raw: u8) -> FloatOutBoyFootpadState {
    FloatOutBoyFootpadState::from_wire_id(raw).unwrap_or(FloatOutBoyFootpadState::None)
}

impl FloatOutBoyFootpadSample {
    /// Build a footpad sample from Float Out Boy's logical left/right voltages.
    ///
    /// C map: the pinned cutoff stores the mapping-adjusted values in
    /// `FootpadSensor.adc_left/adc_right`.
    #[must_use]
    pub const fn new(
        left_voltage: Voltage,
        right_voltage: Voltage,
        state: FloatOutBoyFootpadState,
    ) -> Self {
        Self {
            left_voltage,
            right_voltage,
            state,
        }
    }

    /// Return the logical left footpad voltage after ADC mapping.
    #[must_use]
    pub const fn left_voltage(self) -> Voltage {
        self.left_voltage
    }

    /// Return the logical right footpad voltage after ADC mapping.
    #[must_use]
    pub const fn right_voltage(self) -> Voltage {
        self.right_voltage
    }

    /// Return the decoded footpad sensor state.
    ///
    /// C map: `third_party/float-out-boy/src/footpad_sensor.h:29-32`.
    #[must_use]
    pub const fn state(self) -> FloatOutBoyFootpadState {
        self.state
    }
}

/// Mapping from physical ADC pins to logical footpad sides.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FloatOutBoyFootpadAdcMapping {
    /// ADC1 is left and ADC2 is right.
    #[default]
    Direct,
    /// ADC2 is left and ADC1 is right.
    Swapped,
}

impl FloatOutBoyFootpadAdcMapping {
    /// Decode the generated `hardware.swap_footpad_adcs` flag.
    #[must_use]
    pub const fn from_swapped(swapped: bool) -> Self {
        if swapped { Self::Swapped } else { Self::Direct }
    }

    /// Map physical ADC1/ADC2 voltages to logical left/right voltages.
    #[must_use]
    pub const fn logical_voltages(self, adc1: Voltage, adc2: Voltage) -> (Voltage, Voltage) {
        match self {
            Self::Direct => (adc1, adc2),
            Self::Swapped => (adc2, adc1),
        }
    }
}
