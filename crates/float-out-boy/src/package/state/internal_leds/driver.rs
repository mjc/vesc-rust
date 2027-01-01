use crate::leds::{
    FloatOutBoyHardwareLedsConfig, FloatOutBoyLedColorOrder, FloatOutBoyLedRenderer,
    MAX_LED_STRIP_PIXELS,
};
use core::num::{NonZeroU8, NonZeroUsize};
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
    count: NonZeroU8,
    color_order: FloatOutBoyLedColorOrder,
    reversed: bool,
}

struct CheckedLayout {
    strips: [Option<OrderedStrip>; 3],
    total_bytes: NonZeroUsize,
}

fn checked_layout(hardware: &FloatOutBoyHardwareLedsConfig) -> Option<CheckedLayout> {
    use crate::leds::FloatOutBoyLedStripOrder as Order;

    if !hardware.mode.uses_internal_leds() {
        return None;
    }
    let mut strips = [None; 3];
    let mut bytes = 0_usize;
    for (role, strip) in [
        (FloatOutBoyLedStripRole::Status, hardware.status),
        (FloatOutBoyLedStripRole::Front, hardware.front),
        (FloatOutBoyLedStripRole::Rear, hardware.rear),
    ] {
        let slot = match strip.order {
            Order::None => continue,
            Order::First => &mut strips[0],
            Order::Second => &mut strips[1],
            Order::Third => &mut strips[2],
        };
        // Only the first enabled strip in each position occupies the wire.
        if slot.is_none()
            && let Some(count) = NonZeroU8::new(strip.count)
        {
            let pixels = usize::from(count.get());
            if pixels > MAX_LED_STRIP_PIXELS {
                return None;
            }
            bytes = bytes.saturating_add(pixels.saturating_mul(strip.color_order.channel_count()));
            *slot = Some(OrderedStrip {
                role,
                count,
                color_order: strip.color_order,
                reversed: strip.reverse,
            });
        }
    }
    Some(CheckedLayout {
        strips,
        total_bytes: NonZeroUsize::new(bytes)?,
    })
}

#[derive(Debug, PartialEq)]
pub(super) struct FloatOutBoyInternalLedDriver {
    strips: [Option<OrderedStrip>; 3],
    strip: Option<Ws2812Strip>,
}

pub(super) struct ActiveLedStrip<'a> {
    strips: &'a [Option<OrderedStrip>; 3],
    strip: &'a mut Ws2812Strip,
}

impl ActiveLedStrip<'_> {
    pub(super) fn render(self, renderer: &FloatOutBoyLedRenderer) -> bool {
        // The opening frame sets the wire length. Integer division drops
        // the single trailing reset slot.
        let total_bytes = self.strip.pulse_count() / 8;
        self.strip
            .draw(total_bytes, |out| encode(self.strips, renderer, out))
            .is_ok()
    }
}

impl FloatOutBoyInternalLedDriver {
    #[cfg(test)]
    pub(super) const fn new() -> Self {
        Self {
            strips: [None; 3],
            strip: None,
        }
    }

    #[cfg(not(test))]
    pub(super) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(Self {
            zeroed {},
            strips: [None; 3],
            strip: None,
        })
    }

    pub(super) fn uses_b6(&self) -> bool {
        self.strip
            .as_ref()
            .is_some_and(|strip| strip.pin() == OutputPin::B6)
    }

    pub(super) fn required_pulse_count(hardware: FloatOutBoyHardwareLedsConfig) -> Option<usize> {
        Some(
            checked_layout(&hardware)?
                .total_bytes
                .get()
                .saturating_mul(8)
                .saturating_add(1),
        )
    }

    pub(super) fn open_with_buffer(
        &mut self,
        hardware: &FloatOutBoyHardwareLedsConfig,
        dma_buffer: Option<&DmaBuffer<{ crate::leds::MAX_INTERNAL_LED_DMA_PULSES }>>,
    ) -> bool {
        let slot @ None = &mut self.strip else {
            return false;
        };
        #[cfg(feature = "alloc")]
        let _ = dma_buffer;
        let Some(pin) = hardware.pin.ws2812_pin() else {
            return false;
        };
        let Some(layout) = checked_layout(hardware) else {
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
        if strip.draw(layout.total_bytes.get(), |_| Ok(())).is_err() {
            if strip.try_stop().is_err() {
                *slot = Some(strip);
            }
            return false;
        }
        self.strips = layout.strips;
        *slot = Some(strip);
        true
    }

    pub(super) fn is_operational(&self) -> bool {
        self.strip.as_ref().is_some_and(Ws2812Strip::is_operational)
    }

    #[cfg(test)]
    pub(super) fn has_strip(&self) -> bool {
        self.strip.is_some()
    }

    pub(super) fn active_strip(&mut self) -> Option<ActiveLedStrip<'_>> {
        Some(ActiveLedStrip {
            strips: &self.strips,
            strip: self.strip.as_mut().filter(|strip| strip.is_operational())?,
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
    strips: &[Option<OrderedStrip>; 3],
    renderer: &FloatOutBoyLedRenderer,
    out: &mut impl PixelSink<Error = Ws2812Error>,
) -> Result<(), Ws2812Error> {
    for strip in strips.iter().flatten() {
        let frame = match strip.role {
            FloatOutBoyLedStripRole::Status => renderer.status_frame(),
            FloatOutBoyLedStripRole::Front => renderer.front_frame(),
            FloatOutBoyLedStripRole::Rear => renderer.rear_frame(),
        };
        for index in 0..usize::from(strip.count.get()) {
            let [w, r, g, b] = frame
                .physical_pixel(index, strip.reversed)
                .to_be_bytes()
                .map(|c| vesc_math::scale_u8(c, c));
            match strip.color_order {
                FloatOutBoyLedColorOrder::Grb => out.write_wire_bytes(&[g, r, b]),
                FloatOutBoyLedColorOrder::Rgb => out.write_wire_bytes(&[r, g, b]),
                FloatOutBoyLedColorOrder::Grbw => out.write_wire_bytes(&[g, r, b, w]),
                FloatOutBoyLedColorOrder::Wrgb => out.write_wire_bytes(&[w, r, g, b]),
            }?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests;
