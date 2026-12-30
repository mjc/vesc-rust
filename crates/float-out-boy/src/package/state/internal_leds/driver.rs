use crate::leds::{
    FloatOutBoyHardwareLedsConfig, FloatOutBoyLedColorOrder, FloatOutBoyLedPin,
    FloatOutBoyLedPinConfig, FloatOutBoyLedRenderer, FloatOutBoyLedStripFrame,
};
#[cfg(target_arch = "arm")]
use vescpkg_rs::stm32::ws2812::Ws2812Strip;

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

impl OrderedStrip {
    const EMPTY: Self = Self {
        role: FloatOutBoyLedStripRole::Status,
        count: 0,
        color_order: FloatOutBoyLedColorOrder::Grb,
        reversed: false,
    };
}

fn order_strips(hardware: FloatOutBoyHardwareLedsConfig) -> [OrderedStrip; 3] {
    use crate::leds::FloatOutBoyLedStripOrder::{First, Second, Third};

    let candidates = [
        (FloatOutBoyLedStripRole::Status, hardware.status),
        (FloatOutBoyLedStripRole::Front, hardware.front),
        (FloatOutBoyLedStripRole::Rear, hardware.rear),
    ];
    let mut ordered = [OrderedStrip::EMPTY; 3];
    for (slot, order) in ordered.iter_mut().zip([First, Second, Third]) {
        for (role, strip) in candidates {
            if strip.order == order && strip.count > 0 {
                *slot = OrderedStrip {
                    role,
                    count: strip.count,
                    color_order: strip.color_order,
                    reversed: strip.reverse,
                };
                break;
            }
        }
    }
    ordered
}

fn strips_pulse_count(strips: &[OrderedStrip]) -> Option<usize> {
    let mut bits = 0_usize;
    for &strip in strips {
        if strip.count == 0 {
            continue;
        }
        let count = usize::from(strip.count);
        if count > MAX_STRIP_PIXELS {
            return None;
        }
        let strip_bits = count.checked_mul(bits_per_pixel(strip.color_order))?;
        bits = bits.checked_add(strip_bits)?;
    }
    (bits > 0).then(|| bits.saturating_add(1))
}

const MAX_STRIP_PIXELS: usize = 30;
const MAX_PULSES: usize = MAX_STRIP_PIXELS * 3 * 32 + 1;

#[derive(Debug, PartialEq)]
#[cfg_attr(not(target_arch = "arm"), derive(Clone, Copy))]
pub(super) struct FloatOutBoyInternalLedDriver {
    pin: FloatOutBoyLedPin,
    pin_config: FloatOutBoyLedPinConfig,
    strips: [OrderedStrip; 3],
    #[cfg(target_arch = "arm")]
    strip: Option<Ws2812Strip<MAX_PULSES>>,
    #[cfg(not(target_arch = "arm"))]
    buffer: vescpkg_rs::stm32::ws2812::Ws2812DmaBuffer<MAX_PULSES>,
    #[cfg(test)]
    fail_next_close: bool,
}

impl FloatOutBoyInternalLedDriver {
    pub(super) fn new(hardware: FloatOutBoyHardwareLedsConfig) -> Self {
        Self {
            pin: hardware.pin,
            pin_config: hardware.pin_config,
            strips: if hardware.mode.uses_internal_leds() {
                order_strips(hardware)
            } else {
                [OrderedStrip::EMPTY; 3]
            },
            #[cfg(target_arch = "arm")]
            strip: None,
            #[cfg(not(target_arch = "arm"))]
            buffer: vescpkg_rs::stm32::ws2812::Ws2812DmaBuffer::new(),
            #[cfg(test)]
            fail_next_close: false,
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

    #[cfg(test)]
    pub(super) fn fail_next_close(&mut self) {
        self.fail_next_close = true;
    }
}

#[cfg(target_arch = "arm")]
impl FloatOutBoyInternalLedDriver {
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
}

#[cfg(not(target_arch = "arm"))]
impl FloatOutBoyInternalLedDriver {
    pub(super) fn open(&mut self) -> bool {
        self.setup(|_, _, _| true, |_| {})
    }

    pub(super) fn render(&mut self, renderer: &FloatOutBoyLedRenderer) -> bool {
        self.paint(renderer, |_| true, |_, _| true)
    }

    pub(super) fn close(&mut self) -> bool {
        #[cfg(test)]
        if core::mem::take(&mut self.fail_next_close) {
            return self.destroy(|_| false);
        }
        self.destroy(|_| true)
    }

    pub(super) fn setup(
        &mut self,
        setup: impl FnOnce(FloatOutBoyLedPin, FloatOutBoyLedPinConfig, &mut [u16]) -> bool,
        rollback: impl FnOnce(FloatOutBoyLedPin),
    ) -> bool {
        let Some(pulse_count) = strips_pulse_count(&self.strips) else {
            return false;
        };
        let (pin, pin_config) = (self.pin, self.pin_config);
        self.buffer.setup(
            pulse_count,
            |pulses| setup(pin, pin_config, pulses),
            || rollback(pin),
        )
    }

    pub(super) const fn is_operational(&self) -> bool {
        self.buffer.is_operational()
    }

    pub(super) fn paint(
        &mut self,
        renderer: &FloatOutBoyLedRenderer,
        quiesce: impl FnOnce(FloatOutBoyLedPin) -> bool,
        restart: impl FnOnce(FloatOutBoyLedPin, &[u16]) -> bool,
    ) -> bool {
        let (pin, strips) = (self.pin, self.strips);
        self.buffer.update(
            |pulses| encode(&strips, renderer, pulses),
            || quiesce(pin),
            |pulses| restart(pin, pulses),
        )
    }

    pub(super) fn destroy(&mut self, teardown: impl FnOnce(FloatOutBoyLedPin) -> bool) -> bool {
        self.buffer.teardown(|| teardown(self.pin))
    }

    #[cfg(test)]
    fn pulses(&self) -> &[u16] {
        self.buffer.pulses_for_test()
    }
}

fn encode(strips: &[OrderedStrip], renderer: &FloatOutBoyLedRenderer, pulses: &mut [u16]) -> bool {
    let mut pulse_index = 0;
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
            if !write_channels(
                pulses,
                &mut pulse_index,
                channels.get(..count).unwrap_or_default(),
            ) {
                return false;
            }
        }
    }
    pulse_index == pulses.len()
}

fn write_channels(pulses: &mut [u16], pulse_index: &mut usize, channels: &[u8]) -> bool {
    for &channel in channels {
        let Some(end) = pulse_index.checked_add(8) else {
            return false;
        };
        let Some(dst) = pulses.get_mut(*pulse_index..end) else {
            return false;
        };
        for (slot, pulse) in dst
            .iter_mut()
            .zip(vescpkg_rs::stm32::ws2812::encode_byte(channel))
        {
            *slot = pulse;
        }
        *pulse_index = end;
    }
    true
}

const fn bits_per_pixel(order: FloatOutBoyLedColorOrder) -> usize {
    match order {
        FloatOutBoyLedColorOrder::Grb | FloatOutBoyLedColorOrder::Rgb => 24,
        FloatOutBoyLedColorOrder::Grbw | FloatOutBoyLedColorOrder::Wrgb => 32,
    }
}

#[cfg(test)]
mod tests;
