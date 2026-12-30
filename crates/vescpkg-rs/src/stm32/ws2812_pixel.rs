//! Colors laid out in memory exactly as the LEDs receive them, so sending a
//! slice of them needs no conversion.

mod sealed {
    /// # Safety
    ///
    /// The type must consist only of `u8` fields in wire order, without padding.
    pub unsafe trait WireLayout: Copy {}
}

/// A color type the drivers can send: [`Grb`], [`Rgb`], [`Grbw`] or [`Rgbw`].
///
/// You only need to name this trait in code that is generic over them. It is
/// sealed, meaning other crates cannot implement it. For LEDs with a different
/// layout, send raw bytes with
/// [`Ws2812Bitbang::write_bytes`](super::Ws2812Bitbang::write_bytes) or fill the
/// pulses with [`Ws2812Strip::paint`](super::Ws2812Strip::paint).
pub trait Pixel: sealed::WireLayout {
    /// How many bytes one LED takes: 3, or 4 with a white channel.
    const CHANNELS: usize = size_of::<Self>();
}

/// View pixels as the bytes to send.
pub(super) const fn as_wire_bytes<P: Pixel>(pixels: &[P]) -> &[u8] {
    // SAFETY: `WireLayout` types are plain bytes without padding, so the slice's
    // whole memory is initialized `u8`s, borrowed for as long as `pixels`.
    unsafe { core::slice::from_raw_parts(pixels.as_ptr().cast(), size_of_val(pixels)) }
}

/// Define a color whose fields are declared in wire order.
macro_rules! pixel {
    (
        $(#[$doc:meta])*
        $name:ident { $($wire:ident),+ }
        new($($channel:ident),+)
    ) => {
        $(#[$doc])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
        #[repr(C)]
        pub struct $name {
            $(
                #[doc = concat!("How bright ", stringify!($wire), " is.")]
                pub $wire: u8,
            )+
        }

        // SAFETY: `repr(C)` with only `u8` fields, declared in wire order.
        unsafe impl sealed::WireLayout for $name {}
        impl Pixel for $name {}

        impl $name {
            /// Off.
            pub const OFF: Self = Self { $($wire: 0),+ };
            /// Full-brightness red.
            pub const RED: Self = Self { red: u8::MAX, ..Self::OFF };
            /// Full-brightness green.
            pub const GREEN: Self = Self { green: u8::MAX, ..Self::OFF };
            /// Full-brightness blue.
            pub const BLUE: Self = Self { blue: u8::MAX, ..Self::OFF };

            #[doc = concat!("Create a color. The arguments are `", stringify!($($channel),+), "`,")]
            /// whatever order the LEDs use.
            #[must_use]
            pub const fn new($($channel: u8),+) -> Self {
                Self { $($wire),+ }
            }

            /// Return this color dimmed to `brightness` out of 255.
            ///
            /// 0 turns the LED off and 255 leaves the color unchanged. Each
            /// channel is rounded to the nearest step, so very dim colors can
            /// shift in hue.
            ///
            /// # Examples
            ///
            /// ```
            /// use vescpkg_rs::stm32::ws2812::Grb;
            ///
            /// assert_eq!(Grb::new(200, 100, 0).scaled(51), Grb::new(40, 20, 0));
            /// ```
            #[must_use]
            pub const fn scaled(self, brightness: u8) -> Self {
                Self { $($wire: vesc_math::scale_u8(self.$wire, brightness)),+ }
            }
        }
    };
}

pixel! {
    /// The color of one WS2812, WS2812B or three-color SK6812 LED.
    ///
    /// This is the right type for most strips. The name gives the order in which
    /// the LED expects its bytes: green, red, blue. You still write colors as
    /// red, green, blue. If red and green come out swapped, use [`Rgb`].
    ///
    /// Each channel runs from 0, off, to 255, full brightness.
    ///
    /// # Examples
    ///
    /// ```
    /// use vescpkg_rs::stm32::ws2812::Grb;
    ///
    /// const AMBER: Grb = Grb::new(255, 120, 0);
    ///
    /// let mut pixels = [Grb::OFF; 8];
    /// pixels[0] = AMBER;
    /// pixels[7] = Grb { blue: 40, ..Grb::OFF };
    /// ```
    Grb { green, red, blue }
    new(red, green, blue)
}

pixel! {
    /// The color of one LED that expects red, green, blue.
    ///
    /// Some compatible LEDs use this order, including many WS2811 strips. Most
    /// WS2812s need [`Grb`], which otherwise works the same way.
    Rgb { red, green, blue }
    new(red, green, blue)
}

pixel! {
    /// The color of one LED with an extra white channel, such as an SK6812 RGBW.
    ///
    /// Like [`Grb`], but with white sent last. Only use it with LEDs that have a
    /// white channel. Three-color LEDs read the extra byte as part of the next
    /// LED's color.
    ///
    /// # Examples
    ///
    /// ```
    /// use vescpkg_rs::stm32::ws2812::Grbw;
    ///
    /// // Use the white LED instead of mixing white from the other three.
    /// const HEADLIGHT: Grbw = Grbw::new(0, 0, 0, 255);
    ///
    /// let dipped = [HEADLIGHT.scaled(80); 16];
    /// ```
    Grbw { green, red, blue, white }
    new(red, green, blue, white)
}

pixel! {
    /// The color of one LED that expects red, green, blue, white.
    ///
    /// If red and green come out swapped, use [`Grbw`].
    Rgbw { red, green, blue, white }
    new(red, green, blue, white)
}

/// Return the `MAX_PULSES` that a [`Ws2812Strip`](super::Ws2812Strip) needs for
/// a number of LEDs.
///
/// That is one pulse per bit, 24 for a [`Grb`] LED or 32 for a [`Grbw`] LED,
/// plus one to end the frame.
///
/// The braces in the example are Rust syntax for computing a const generic
/// argument, much like a `constexpr` template argument in C++.
///
/// # Examples
///
/// ```
/// use vescpkg_rs::stm32::ws2812::{Grb, Ws2812Strip, pulses_for_leds};
///
/// type TailLight = Ws2812Strip<{ pulses_for_leds::<Grb>(12) }>;
///
/// assert_eq!(pulses_for_leds::<Grb>(12), 12 * 24 + 1);
/// ```
#[must_use]
pub const fn pulses_for_leds<P: Pixel>(leds: usize) -> usize {
    leds.saturating_mul(P::CHANNELS)
        .saturating_mul(8)
        .saturating_add(1)
}
