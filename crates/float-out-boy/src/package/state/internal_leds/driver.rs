use crate::leds::{
    FloatOutBoyHardwareLedsConfig, FloatOutBoyLedColorOrder, FloatOutBoyLedPin,
    FloatOutBoyLedPinConfig, FloatOutBoyLedRenderer, MAX_LED_STRIP_PIXELS,
};
use vescpkg_rs::leds::{DmaBuffer, PixelSink, Ws2812Error, Ws2812Strip};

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

fn order_strips(hardware: &FloatOutBoyHardwareLedsConfig) -> [OrderedStrip; 3] {
    use crate::leds::FloatOutBoyLedStripOrder::{First, None, Second, Third};

    let mut ordered = [EMPTY_STRIP; 3];
    for (role, strip) in [
        (FloatOutBoyLedStripRole::Status, hardware.status),
        (FloatOutBoyLedStripRole::Front, hardware.front),
        (FloatOutBoyLedStripRole::Rear, hardware.rear),
    ] {
        if strip.count == 0 {
            continue;
        }
        let slot_index = match strip.order {
            None => continue,
            First => 0,
            Second => 1,
            Third => 2,
        };
        if let Some(slot) = ordered.get_mut(slot_index)
            && slot.count == 0
        {
            *slot = OrderedStrip {
                role,
                count: strip.count,
                color_order: strip.color_order,
                reversed: strip.reverse,
            };
        }
    }
    ordered
}

fn strips_byte_count(strips: &[OrderedStrip; 3]) -> Option<usize> {
    let mut bytes = 0_usize;
    for &strip in strips {
        if strip.count == 0 {
            continue;
        }
        let count = usize::from(strip.count);
        if count > MAX_LED_STRIP_PIXELS {
            return None;
        }
        bytes = bytes.saturating_add(count.saturating_mul(strip.color_order.channel_count()));
    }
    (bytes > 0).then_some(bytes)
}

#[derive(Debug, PartialEq)]
pub(super) struct FloatOutBoyInternalLedDriver {
    pin: FloatOutBoyLedPin,
    pin_config: FloatOutBoyLedPinConfig,
    strips: [OrderedStrip; 3],
    strip: Option<Ws2812Strip>,
    total_bytes: u16,
}

impl FloatOutBoyInternalLedDriver {
    pub(super) fn new(hardware: &FloatOutBoyHardwareLedsConfig) -> Self {
        Self {
            pin: hardware.pin,
            pin_config: hardware.pin_config,
            strips: if hardware.mode.uses_internal_leds() {
                order_strips(hardware)
            } else {
                [EMPTY_STRIP; 3]
            },
            strip: None,
            total_bytes: 0,
        }
    }

    pub(super) fn uses_b6(&self) -> bool {
        self.pin == FloatOutBoyLedPin::B6
    }

    pub(super) fn required_pulse_count(hardware: FloatOutBoyHardwareLedsConfig) -> Option<usize> {
        if !hardware.mode.uses_internal_leds() {
            return None;
        }
        strips_byte_count(&order_strips(&hardware))
            .map(|bytes| bytes.saturating_mul(8).saturating_add(1))
    }

    pub(super) fn open_with_buffer(
        &mut self,
        dma_buffer: Option<&DmaBuffer<{ crate::leds::MAX_INTERNAL_LED_DMA_PULSES }>>,
    ) -> bool {
        if self.strip.is_some() {
            return false;
        }
        #[cfg(feature = "alloc")]
        let _ = dma_buffer;
        let Some(pin) = self.pin.ws2812_pin() else {
            return false;
        };
        let Some(total_bytes) = strips_byte_count(&self.strips) else {
            return false;
        };
        #[cfg(feature = "alloc")]
        let opened = Ws2812Strip::open(pin, self.pin_config.into());
        #[cfg(not(feature = "alloc"))]
        let opened = {
            let Some(dma_buffer) = dma_buffer else {
                return false;
            };
            // SAFETY: the shared package payload keeps this buffer at a stable
            // address while claimed, and `FloatOutBoyPackage::stop` retains
            // the package if teardown fails and leaves the claim set.
            #[expect(
                unsafe_code,
                reason = "package runtime pins the shared DMA buffer in its payload"
            )]
            unsafe {
                dma_buffer.open_ws2812(pin, self.pin_config.into())
            }
        };
        let Ok(mut strip) = opened else {
            return false;
        };
        // Send an initial all-off frame immediately so DMA/timer setup errors
        // surface on open and strips stay dark until the first rendered frame.
        if strip.draw(total_bytes, |_| Ok(())).is_err() {
            if strip.try_stop().is_err() {
                self.strip = Some(strip);
            }
            return false;
        }
        let [b0, b1, ..] = total_bytes.to_le_bytes();
        self.total_bytes = u16::from_le_bytes([b0, b1]);
        self.strip = Some(strip);
        true
    }

    pub(super) fn is_operational(&self) -> bool {
        self.strip.as_ref().is_some_and(Ws2812Strip::is_operational)
    }

    pub(super) fn has_strip(&self) -> bool {
        self.strip.is_some()
    }

    pub(super) fn render(&mut self, renderer: &FloatOutBoyLedRenderer) -> bool {
        let total_bytes = usize::from(self.total_bytes);
        if total_bytes == 0 {
            return false;
        }
        let strips = &self.strips;
        self.strip.as_mut().is_some_and(|strip| {
            strip
                .draw(total_bytes, |out| encode(strips, renderer, out))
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

    #[cfg(test)]
    pub(super) fn open(&mut self) -> bool {
        self.open_with_buffer(Some(tests::dma_buffer()))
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
    strips: &[OrderedStrip; 3],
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
        let channels = strip.color_order.channel_count();
        for index in 0..usize::from(strip.count) {
            let [w, r, g, b] = frame
                .physical_pixel(index, strip.reversed)
                .to_be_bytes()
                .map(|c| vesc_math::scale_u8(c, c));
            let wire = match strip.color_order {
                FloatOutBoyLedColorOrder::Grb => [g, r, b, 0],
                FloatOutBoyLedColorOrder::Rgb => [r, g, b, 0],
                FloatOutBoyLedColorOrder::Grbw => [g, r, b, w],
                FloatOutBoyLedColorOrder::Wrgb => [w, r, g, b],
            };
            out.write_wire_bytes(wire.get(..channels).unwrap_or_default())?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests;
