## STM32F4 output

Each LED on a strip contains its own controller. You send one color per LED
down a single data wire, and every LED takes the first color it receives and
passes the rest along. [`Ws2812Strip`] drives STM32F4 strips with a timer
and DMA. It encodes pixels directly into the DMA buffer and returns while
the hardware sends the frame.

Use [`LedStrip::write`] for a slice of pixels. For patterns or mixed
strips, [`Ws2812::draw`] gives the renderer a [`PixelSink`]. These traits
and pixel types come from [`vesc_leds`], so the same renderer can also
run on a lighting controller with its own output driver.

WS2812s expect green first, then red, then blue, which is where the name
[`Grb`] comes from. You still write colors as red, green, blue.

# Quick start

Without `alloc`, supply fixed DMA storage in package shared state with
[`DmaBuffer::open_ws2812`] or a `'static` slice
with [`Ws2812Strip::open_with_buffer`]. With `alloc`, [`Ws2812Strip::open`]
allocates and grows a DMA buffer from the global allocator on demand.

Light the first two LEDs of a strip on STM32 pad `PB6` (with `alloc`):

```
use vescpkg_rs::leds::{Grb, OutputDrive, OutputPin, Ws2812Error, Ws2812Strip};

fn light_status_bar() -> Result<Ws2812Strip, Ws2812Error> {
    let mut bar = Ws2812Strip::open(OutputPin::B6, OutputDrive::PushPull)?;
    bar.write(&[Grb::RED, Grb::GREEN.scaled(64)])?;
    Ok(bar)
}
```

Or stream a declarative [`Pattern`] straight into DMA without an
intermediate pixel array:

```
use vescpkg_rs::leds::{
    Color, Footpads, Gauge, Grb, OutputDrive, OutputPin, Pattern, Ws2812Error, Ws2812Strip,
};

fn show_status(bar: &mut Ws2812Strip, soc_pct: u8) -> Result<(), Ws2812Error> {
    let scene = Footpads::new(255, 0, Color::CYAN)
        .over(Gauge::from_percent(soc_pct, 10, Color::GREEN).brightness(51), 255)
        .gamma();
    bar.write_pattern::<Grb>(&scene, 10, 0)
}
```

Keep the returned strip for as long as you want to update the LEDs. Dropping
it attempts to stop DMA. If teardown fails, the driver keeps the pin and buffer
claimed. Call [`Ws2812Strip::try_stop`] to handle a failure and retry.

# Choosing a pin

Use [`OutputPin`] for `PB6`, `PB7`, `PC6` or `PC7`. For other pads,
check the [supported timer routes](CustomOutputPin::for_stm32f4_af2).
A strip needs both a timer channel and a DMA stream. If no route
is available on the wired pad, move the data wire to a supported pad.

The DMA buffer uses 48 bytes per RGB pixel or 64 per RGBW pixel,
plus two bytes for the final low pulse.

`PB6` is port B, pad 6, in STM32 terms. The same pad often has a second name
printed on the board or used by the firmware. On many VESCs, for example,
`PB6` is the servo/PPM pin, [`DigitalPin::PPM`](crate::DigitalPin::PPM).

# One owner per pin

Opening a strip takes exclusive ownership of its pad. While it is open, a
second strip on the pad, or a GPIO handle for any board pin wired to it,
fails with a "busy" error instead of fighting over the wire. The pad is
freed once the strip stops cleanly.

[`Ws2812Strip`] also owns its timer. `PB6` and `PB7` share TIM4, while `PC6`
and `PC7` share TIM3, so only one strip per timer can be open.

These claims apply within one package. Check the board and firmware for
other uses of the pad, timer, and DMA stream before enabling the strip.

# Wiring

- Connect the strip's ground to the VESC's ground, even when the strip has
  its own power supply.
- Connect the data pin to the end of the strip marked `DIN`. Data only
  travels one way.
- Budget up to about 60 mA per LED at full white. A small regulator on the
  controller cannot power a long strip.
- An STM32 pin outputs 3.3 V, and some 5 V strips do not reliably read that
  as high. A level shifter fixes this, as does [`OutputDrive::OpenDrain`]
  with an external pull-up resistor to 5 V on a 5 V-tolerant pad.

# When to write

Call the driver from a [`Worker`](crate::Worker), not from a callback that
has to return quickly. LEDs hold their last color on their own, so you only
need to write when something changes.

LEDs show a new frame once the wire has been low for a while, which is called
the latch or reset time. Early WS2812s need only a few microseconds. Newer
WS2812Bs need up to about 300 µs.

[`Ws2812Strip::write`] returns while the frame is still being sent. Writing
again too early cuts that frame short. Leave at least 30 µs per RGB LED plus
300 µs between writes. For 50 LEDs that is 1.8 ms, so any ordinary animation
rate is fine.

# Troubleshooting

| Symptom | Likely cause |
| --- | --- |
| Red and green are swapped | The LEDs expect another byte order. Use [`Rgb`] instead of [`Grb`], or [`Rgbw`] instead of [`Grbw`]. |
| Colors drift along the strip in a repeating pattern | [`Grb`] sent to an RGBW strip, or the reverse. |
| Nothing lights up | `DIN` and `DOUT` swapped, no common ground, or [`OutputDrive::OpenDrain`] without a pull-up. |
| Random flicker or wrong first LED | 3.3 V data into a 5 V strip, or writes too close together. |
| LEDs stay lit after the package stops | Expected. Write [`SolidPixels::new(Grb::OFF, n)`](SolidPixels) before dropping the strip. |

# Lower-level access

[`Ws2812Strip::paint`] lets you fill the timer pulses directly, and
[`Ws2812Strip::write_bytes`] sends bytes exactly as given, which also
covers LEDs with an unusual channel order. For direct `unsafe` STM32F4
timer/DMA control without SDK pin leasing, see [`crate::stm32::ws2812`].
