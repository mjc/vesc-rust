use crate::leds::{
    FloatOutBoyHardwareLedsConfig, FloatOutBoyLedColorOrder, FloatOutBoyLedPin,
    FloatOutBoyLedPinConfig, FloatOutBoyLedRenderer, MAX_LED_STRIP_PIXELS,
};
use vescpkg_rs::leds::{Color, Grb, Grbw, Pixel, PixelSink, Rgb, Wrgb, Ws2812Error, Ws2812Strip};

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

fn strips_byte_count(strips: &[OrderedStrip]) -> Option<usize> {
    let mut bytes = 0_usize;
    for &strip in strips {
        if strip.count == 0 {
            continue;
        }
        let count = usize::from(strip.count);
        if count > MAX_LED_STRIP_PIXELS {
            return None;
        }
        let strip_bytes = count.checked_mul(strip.color_order.channel_count())?;
        bytes = bytes.checked_add(strip_bytes)?;
    }
    (bytes > 0).then_some(bytes)
}

#[derive(Debug, PartialEq)]
pub(super) struct FloatOutBoyInternalLedDriver {
    pin: FloatOutBoyLedPin,
    pin_config: FloatOutBoyLedPinConfig,
    strips: [OrderedStrip; 3],
    strip: Option<Ws2812Strip>,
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
        strips_byte_count(&order_strips(hardware))
            .and_then(|bytes| bytes.checked_mul(8))
            .and_then(|bits| bits.checked_add(1))
    }

    pub(super) fn open(&mut self) -> bool {
        let Some(pin) = self.pin.ws2812_pin() else {
            return false;
        };
        let Some(total_bytes) = strips_byte_count(&self.strips) else {
            return false;
        };
        let Ok(mut strip) = Ws2812Strip::open(pin, self.pin_config.into()) else {
            return false;
        };
        // Send an initial all-off frame immediately so DMA/timer setup errors
        // surface on open and strips stay dark until the first rendered frame.
        if strip.draw(total_bytes, |_| Ok(())).is_err() {
            return false;
        }
        self.strip = Some(strip);
        true
    }

    pub(super) fn is_operational(&self) -> bool {
        self.strip.as_ref().is_some_and(Ws2812Strip::is_operational)
    }

    pub(super) fn render(&mut self, renderer: &FloatOutBoyLedRenderer) -> bool {
        let Some(total_bytes) = strips_byte_count(&self.strips) else {
            return false;
        };
        let strips = self.strips;
        self.strip.as_mut().is_some_and(|strip| {
            strip
                .draw(total_bytes, |out| encode(&strips, renderer, out))
                .is_ok()
        })
    }

    pub(super) fn close(&mut self) -> bool {
        if let Some(strip) = self.strip.as_mut() {
            if strip.try_stop().is_err() {
                return false;
            }
            self.strip = None;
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
fn encode(
    strips: &[OrderedStrip],
    renderer: &FloatOutBoyLedRenderer,
    out: &mut impl PixelSink<Error = Ws2812Error>,
) -> Result<(), Ws2812Error> {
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
            let color =
                Color::from_wwrrggbb(frame.physical_pixel(pixel_index, strip.reversed)).gamma();
            match strip.color_order {
                FloatOutBoyLedColorOrder::Grb => out.push(Grb::from_color(color))?,
                FloatOutBoyLedColorOrder::Grbw => out.push(Grbw::from_color(color))?,
                FloatOutBoyLedColorOrder::Rgb => out.push(Rgb::from_color(color))?,
                FloatOutBoyLedColorOrder::Wrgb => out.push(Wrgb::from_color(color))?,
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests;
