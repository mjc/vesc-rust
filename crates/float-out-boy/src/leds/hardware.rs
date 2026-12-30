//! Hardware LED configuration owned by Float Out Boy.
//!
//! C map: defaults mirror the hardware LED settings in
//! `third_party/float-out-boy/src/conf/settings.xml:3560-3863`. Float Out Boy treats the
//! mode as flags when enabling internal LEDs and the external LCM at
//! `third_party/float-out-boy/src/leds.c:795-830` and
//! `third_party/float-out-boy/src/lcm.c:27-28`.

use super::{
    FloatOutBoyLedColorOrder, FloatOutBoyLedMode, FloatOutBoyLedPin, FloatOutBoyLedPinConfig,
    FloatOutBoyLedStripConfig, FloatOutBoyLedStripOrder,
};

const fn default_strip(order: FloatOutBoyLedStripOrder, count: u8) -> FloatOutBoyLedStripConfig {
    FloatOutBoyLedStripConfig {
        order,
        count,
        color_order: FloatOutBoyLedColorOrder::Grb,
        reverse: false,
    }
}

/// Float Out Boy hardware LED configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FloatOutBoyHardwareLedsConfig {
    /// Enabled LED surfaces.
    pub mode: FloatOutBoyLedMode,
    /// STM32 output pin.
    pub pin: FloatOutBoyLedPin,
    /// Output pin electrical configuration.
    pub pin_config: FloatOutBoyLedPinConfig,
    /// Status-strip wiring.
    pub status: FloatOutBoyLedStripConfig,
    /// Front-strip wiring.
    pub front: FloatOutBoyLedStripConfig,
    /// Rear-strip wiring.
    pub rear: FloatOutBoyLedStripConfig,
}

impl Default for FloatOutBoyHardwareLedsConfig {
    fn default() -> Self {
        Self {
            mode: FloatOutBoyLedMode::Off,
            pin: FloatOutBoyLedPin::B7,
            pin_config: FloatOutBoyLedPinConfig::PullupTo5v,
            status: default_strip(FloatOutBoyLedStripOrder::First, 10),
            front: default_strip(FloatOutBoyLedStripOrder::Second, 20),
            rear: default_strip(FloatOutBoyLedStripOrder::Third, 20),
        }
    }
}

#[cfg(test)]
mod tests;
