use crate::leds::{
    FloatOutBoyHardwareLedsConfig, FloatOutBoyLedColorOrder, FloatOutBoyLedRenderer,
    MAX_LED_STRIP_PIXELS,
};
use vescpkg_rs::leds::{DmaBuffer, OutputPin, PixelSink, Ws2812Error, Ws2812Strip};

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
    strips: [OrderedStrip; 3],
    strip: Option<Ws2812Strip>,
}

impl FloatOutBoyInternalLedDriver {
    #[cfg(test)]
    pub(super) const fn new() -> Self {
        Self {
            strips: [EMPTY_STRIP; 3],
            strip: None,
        }
    }

    #[cfg(not(test))]
    pub(super) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(Self {
            zeroed {},
            strips: [EMPTY_STRIP; 3],
            strip: None,
        })
    }

    pub(super) fn uses_b6(&self) -> bool {
        self.strip
            .as_ref()
            .is_some_and(|strip| strip.pin() == OutputPin::B6)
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
        hardware: &FloatOutBoyHardwareLedsConfig,
        dma_buffer: Option<&DmaBuffer<{ crate::leds::MAX_INTERNAL_LED_DMA_PULSES }>>,
    ) -> bool {
        if !hardware.mode.uses_internal_leds() {
            return false;
        }
        let slot @ None = &mut self.strip else {
            return false;
        };
        #[cfg(feature = "alloc")]
        let _ = dma_buffer;
        let Some(pin) = hardware.pin.ws2812_pin() else {
            return false;
        };
        let strips = order_strips(hardware);
        let Some(total_bytes) = strips_byte_count(&strips) else {
            return false;
        };
        #[cfg(feature = "alloc")]
        let opened = Ws2812Strip::open(pin, hardware.pin_config.into());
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
            // SAFETY: package stop retains the shared state while DMA owns it.
            unsafe {
                dma_buffer.open_ws2812(pin, hardware.pin_config.into())
            }
        };
        let Ok(mut strip) = opened else {
            return false;
        };
        // Send an initial all-off frame immediately so DMA/timer setup errors
        // surface on open and strips stay dark until the first rendered frame.
        if strip.draw(total_bytes, |_| Ok(())).is_err() {
            if strip.try_stop().is_err() {
                *slot = Some(strip);
            }
            return false;
        }
        self.strips = strips;
        *slot = Some(strip);
        true
    }

    pub(super) fn is_operational(&self) -> bool {
        self.strip.as_ref().is_some_and(Ws2812Strip::is_operational)
    }

    pub(super) fn has_strip(&self) -> bool {
        self.strip.is_some()
    }

    pub(super) fn render(&mut self, renderer: &FloatOutBoyLedRenderer) -> bool {
        let strips = &self.strips;
        self.strip.as_mut().is_some_and(|strip| {
            // The opening frame sets the wire length. Integer division drops
            // the single trailing reset slot.
            let total_bytes = strip.pulse_count() / 8;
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
    pub(super) fn open(&mut self, hardware: &FloatOutBoyHardwareLedsConfig) -> bool {
        self.open_with_buffer(hardware, Some(tests::dma_buffer()))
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
