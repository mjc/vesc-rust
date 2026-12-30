mod sealed {
    pub trait Sealed {}

    impl Sealed for super::Rgb {}
    impl Sealed for super::Rgbw {}
}

/// The order in which an LED expects its color bytes.
///
/// This is a property of the LEDs, so you set it once with
/// [`Ws2812Strip::with_color_order`](super::Ws2812Strip::with_color_order) or
/// [`Ws2812Bitbang::with_color_order`](super::Ws2812Bitbang::with_color_order).
/// Pixel fields are always named by color, whatever the order.
///
/// The white byte of an [`Rgbw`] pixel is always sent last.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub enum ColorOrder {
    /// Green, red, blue. Used by WS2812, WS2812B and SK6812 LEDs.
    #[default]
    Grb,
    /// Red, green, blue. Used by some compatible LEDs, such as many WS2811
    /// strips.
    Rgb,
}

/// The color of one LED with red, green and blue channels.
///
/// Each channel runs from 0, off, to 255, full brightness.
///
/// # Examples
///
/// ```
/// use vescpkg_rs::stm32::ws2812::Rgb;
///
/// const AMBER: Rgb = Rgb::new(255, 120, 0);
///
/// let mut pixels = [Rgb::OFF; 8];
/// pixels[0] = AMBER;
/// pixels[7] = Rgb { blue: 40, ..Rgb::OFF };
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Rgb {
    /// Red brightness.
    pub red: u8,
    /// Green brightness.
    pub green: u8,
    /// Blue brightness.
    pub blue: u8,
}

impl Rgb {
    /// Off.
    pub const OFF: Self = Self::new(0, 0, 0);
    /// Full-brightness red.
    pub const RED: Self = Self::new(u8::MAX, 0, 0);
    /// Full-brightness green.
    pub const GREEN: Self = Self::new(0, u8::MAX, 0);
    /// Full-brightness blue.
    pub const BLUE: Self = Self::new(0, 0, u8::MAX);
    /// Full-brightness white, which draws the most current.
    pub const WHITE: Self = Self::new(u8::MAX, u8::MAX, u8::MAX);

    /// Create a color from its red, green and blue brightness.
    #[must_use]
    pub const fn new(red: u8, green: u8, blue: u8) -> Self {
        Self { red, green, blue }
    }

    /// Return this color dimmed to `brightness` out of 255.
    ///
    /// 0 turns the LED off and 255 leaves the color unchanged. Each channel is
    /// rounded to the nearest step, so very dim colors can shift in hue.
    ///
    /// # Examples
    ///
    /// ```
    /// use vescpkg_rs::stm32::ws2812::Rgb;
    ///
    /// assert_eq!(Rgb::new(200, 100, 0).scaled(51), Rgb::new(40, 20, 0));
    /// ```
    #[must_use]
    pub const fn scaled(self, brightness: u8) -> Self {
        Self {
            red: vesc_math::scale_u8(self.red, brightness),
            green: vesc_math::scale_u8(self.green, brightness),
            blue: vesc_math::scale_u8(self.blue, brightness),
        }
    }
}

/// The color of one LED with an extra white channel, such as an SK6812 RGBW.
///
/// Each channel runs from 0, off, to 255, full brightness. Only use this with
/// LEDs that have a white channel. Three-color LEDs read the extra byte as part
/// of the next LED's color.
///
/// # Examples
///
/// ```
/// use vescpkg_rs::stm32::ws2812::Rgbw;
///
/// // Use the white LED instead of mixing white from the other three.
/// const HEADLIGHT: Rgbw = Rgbw::new(0, 0, 0, 255);
///
/// let dipped = [HEADLIGHT.scaled(80); 16];
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Rgbw {
    /// Red brightness.
    pub red: u8,
    /// Green brightness.
    pub green: u8,
    /// Blue brightness.
    pub blue: u8,
    /// White brightness.
    pub white: u8,
}

impl Rgbw {
    /// Off.
    pub const OFF: Self = Self::new(0, 0, 0, 0);

    /// Create a color from its red, green, blue and white brightness.
    #[must_use]
    pub const fn new(red: u8, green: u8, blue: u8, white: u8) -> Self {
        Self {
            red,
            green,
            blue,
            white,
        }
    }

    /// Return this color dimmed to `brightness` out of 255.
    ///
    /// Works like [`Rgb::scaled`], and dims the white channel too.
    #[must_use]
    pub const fn scaled(self, brightness: u8) -> Self {
        Self {
            red: vesc_math::scale_u8(self.red, brightness),
            green: vesc_math::scale_u8(self.green, brightness),
            blue: vesc_math::scale_u8(self.blue, brightness),
            white: vesc_math::scale_u8(self.white, brightness),
        }
    }
}

/// A color type the drivers can send: [`Rgb`] or [`Rgbw`].
///
/// You only need to name this trait in code that is generic over both. It is
/// sealed, meaning other crates cannot implement it. For LEDs with a different
/// layout, send raw bytes with
/// [`Ws2812Bitbang::write_bytes`](super::Ws2812Bitbang::write_bytes) or fill the
/// pulses with [`Ws2812Strip::paint`](super::Ws2812Strip::paint).
pub trait Pixel: Copy + sealed::Sealed {
    /// How many bytes one LED takes: 3 for [`Rgb`], 4 for [`Rgbw`].
    const CHANNELS: usize;

    #[doc(hidden)]
    type Wire: AsRef<[u8]> + IntoIterator<Item = u8> + Clone;

    #[doc(hidden)]
    fn to_wire(self, order: ColorOrder) -> Self::Wire;
}

impl Pixel for Rgb {
    const CHANNELS: usize = 3;
    type Wire = [u8; 3];

    fn to_wire(self, order: ColorOrder) -> Self::Wire {
        match order {
            ColorOrder::Grb => [self.green, self.red, self.blue],
            ColorOrder::Rgb => [self.red, self.green, self.blue],
        }
    }
}

impl Pixel for Rgbw {
    const CHANNELS: usize = 4;
    type Wire = [u8; 4];

    fn to_wire(self, order: ColorOrder) -> Self::Wire {
        match order {
            ColorOrder::Grb => [self.green, self.red, self.blue, self.white],
            ColorOrder::Rgb => [self.red, self.green, self.blue, self.white],
        }
    }
}

/// Return the `MAX_PULSES` that a [`Ws2812Strip`](super::Ws2812Strip) needs for
/// a number of LEDs.
///
/// That is one pulse per bit, 24 for an [`Rgb`] LED or 32 for an [`Rgbw`] LED,
/// plus one to end the frame.
///
/// The braces in the example are Rust syntax for computing a const generic
/// argument, much like a `constexpr` template argument in C++.
///
/// # Examples
///
/// ```
/// use vescpkg_rs::stm32::ws2812::{Rgb, Ws2812Strip, pulses_for_leds};
///
/// type TailLight = Ws2812Strip<{ pulses_for_leds::<Rgb>(12) }>;
///
/// assert_eq!(pulses_for_leds::<Rgb>(12), 12 * 24 + 1);
/// ```
#[must_use]
pub const fn pulses_for_leds<P: Pixel>(leds: usize) -> usize {
    leds.saturating_mul(P::CHANNELS)
        .saturating_mul(8)
        .saturating_add(1)
}
