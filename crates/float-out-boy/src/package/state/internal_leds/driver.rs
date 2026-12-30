use crate::leds::{
    FloatOutBoyHardwareLedsConfig, FloatOutBoyLedColorOrder, FloatOutBoyLedPin,
    FloatOutBoyLedPinConfig, FloatOutBoyLedRenderer, FloatOutBoyLedStripFrame,
    MAX_LED_STRIP_PIXELS,
};
use vescpkg_rs::stm32::ws2812::{Ws2812Strip, encode_bytes};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FloatOutBoyLedStripRole {
    Status,
    Front,
    Rear,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct OrderedStrip {
    role: FloatOutBoyLedStripRole,
    count: u8,
    color_order: FloatOutBoyLedColorOrder,
    reversed: bool,
}

const EMPTY_STRIP: OrderedStrip = OrderedStrip {
    role: FloatOutBoyLedStripRole::Status,
    count: 0,
    color_order: FloatOutBoyLedColorOrder::Grb,
    reversed: false,
};

fn order_strips(hardware: FloatOutBoyHardwareLedsConfig) -> [OrderedStrip; 3] {
    use crate::leds::FloatOutBoyLedStripOrder::{First, Second, Third};

    let candidates = [
        (FloatOutBoyLedStripRole::Status, hardware.status),
        (FloatOutBoyLedStripRole::Front, hardware.front),
        (FloatOutBoyLedStripRole::Rear, hardware.rear),
    ];
    [First, Second, Third].map(|order| {
        candidates
            .into_iter()
            .find(|(_, strip)| strip.order == order && strip.count > 0)
            .map_or(EMPTY_STRIP, |(role, strip)| OrderedStrip {
                role,
                count: strip.count,
                color_order: strip.color_order,
                reversed: strip.reverse,
            })
    })
}

fn strips_pulse_count(strips: &[OrderedStrip]) -> Option<usize> {
    let mut bits = 0_usize;
    for &strip in strips {
        if strip.count == 0 {
            continue;
        }
        let count = usize::from(strip.count);
        if count > MAX_LED_STRIP_PIXELS {
            return None;
        }
        let strip_bits = count.checked_mul(strip.color_order.channel_count().saturating_mul(8))?;
        bits = bits.checked_add(strip_bits)?;
    }
    (bits > 0).then(|| bits.saturating_add(1))
}

const MAX_PULSES: usize = MAX_LED_STRIP_PIXELS * 3 * 32 + 1;

#[derive(Debug, PartialEq)]
pub(super) struct FloatOutBoyInternalLedDriver {
    pin: FloatOutBoyLedPin,
    pin_config: FloatOutBoyLedPinConfig,
    strips: [OrderedStrip; 3],
    strip: Option<Ws2812Strip<MAX_PULSES>>,
}

impl FloatOutBoyInternalLedDriver {
    pub(super) fn new(hardware: FloatOutBoyHardwareLedsConfig) -> Self {
        Self {
            pin: hardware.pin,
            pin_config: hardware.pin_config,
            strips: if hardware.mode.uses_internal_leds() {
                order_strips(hardware)
            } else {
                [EMPTY_STRIP; 3]
            },
            strip: None,
        }
    }

    pub(super) fn uses_b6(&self) -> bool {
        self.pin == FloatOutBoyLedPin::B6
    }

    pub(super) fn required_pulse_count(hardware: FloatOutBoyHardwareLedsConfig) -> Option<usize> {
        if !hardware.mode.uses_internal_leds() {
            return None;
        }
        strips_pulse_count(&order_strips(hardware))
    }

    pub(super) fn open(&mut self) -> bool {
        let Some(pin) = self.pin.ws2812_pin() else {
            return false;
        };
        let Some(count) = strips_pulse_count(&self.strips) else {
            return false;
        };
        let Ok(strip) = Ws2812Strip::try_open(pin, self.pin_config.into(), count) else {
            return false;
        };
        self.strip = Some(strip);
        true
    }

    pub(super) fn is_operational(&self) -> bool {
        self.strip.as_ref().is_some_and(Ws2812Strip::is_operational)
    }

    pub(super) fn render(&mut self, renderer: &FloatOutBoyLedRenderer) -> bool {
        let strips = self.strips;
        self.strip.as_mut().is_some_and(|strip| {
            strip
                .paint(|pulses| encode(&strips, renderer, pulses))
                .is_ok()
        })
    }

    pub(super) fn close(&mut self) -> bool {
        if let Some(strip) = self.strip.take()
            && let Err(retained) = strip.close()
        {
            self.strip = Some(retained);
            return false;
        }
        true
    }

    #[cfg(all(test, not(target_arch = "arm")))]
    fn pulses(&self) -> &[u16] {
        self.strip
            .as_ref()
            .map_or(&[], Ws2812Strip::pulses_for_test)
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn encode(strips: &[OrderedStrip], renderer: &FloatOutBoyLedRenderer, pulses: &mut [u16]) -> bool {
    let mut pulse_index = 0_usize;
    for &strip in strips {
        if strip.count == 0 {
            continue;
        }
        let frame = match strip.role {
            FloatOutBoyLedStripRole::Status => renderer.status_frame(),
            FloatOutBoyLedStripRole::Front => renderer.front_frame(),
            FloatOutBoyLedStripRole::Rear => renderer.rear_frame(),
        };
        for pixel_index in 0..usize::from(strip.count) {
            let (channels, count) = FloatOutBoyLedStripFrame::color_channels(
                frame.physical_pixel(pixel_index, strip.reversed),
                strip.color_order,
            );
            let Some(dst) = pulses.get_mut(pulse_index..) else {
                return false;
            };
            let Some(written) = encode_bytes(dst, channels.get(..count).unwrap_or_default()) else {
                return false;
            };
            let Some(next) = pulse_index.checked_add(written) else {
                return false;
            };
            pulse_index = next;
        }
    }
    pulse_index == pulses.len()
}

#[cfg(test)]
mod tests;
