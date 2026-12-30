mod sealed {
    pub trait Sealed {}

    impl Sealed for super::Rgb {}
    impl Sealed for super::Rgbw {}
}

/// Wire order of the red, green, and blue color channels.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub enum ColorOrder {
    /// Green, red, blue (standard WS2812 / WS2812B order).
    #[default]
    Grb,
    /// Red, green, blue.
    Rgb,
}

/// Three-channel RGB pixel color.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Rgb {
    /// Red channel intensity.
    pub red: u8,
    /// Green channel intensity.
    pub green: u8,
    /// Blue channel intensity.
    pub blue: u8,
}

impl Rgb {
    /// All channels off.
    pub const OFF: Self = Self::new(0, 0, 0);
    /// Full-brightness red.
    pub const RED: Self = Self::new(u8::MAX, 0, 0);
    /// Full-brightness green.
    pub const GREEN: Self = Self::new(0, u8::MAX, 0);
    /// Full-brightness blue.
    pub const BLUE: Self = Self::new(0, 0, u8::MAX);
    /// Full-brightness white.
    pub const WHITE: Self = Self::new(u8::MAX, u8::MAX, u8::MAX);

    /// Construct an RGB pixel from channel values.
    #[must_use]
    pub const fn new(red: u8, green: u8, blue: u8) -> Self {
        Self { red, green, blue }
    }

    /// Scale each channel by `brightness / 255` using rounded integer scaling.
    #[must_use]
    pub const fn scaled(self, brightness: u8) -> Self {
        Self {
            red: vesc_math::scale_u8(self.red, brightness),
            green: vesc_math::scale_u8(self.green, brightness),
            blue: vesc_math::scale_u8(self.blue, brightness),
        }
    }
}

/// Four-channel RGBW pixel color.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Rgbw {
    /// Red channel intensity.
    pub red: u8,
    /// Green channel intensity.
    pub green: u8,
    /// Blue channel intensity.
    pub blue: u8,
    /// White channel intensity.
    pub white: u8,
}

impl Rgbw {
    /// All channels off.
    pub const OFF: Self = Self::new(0, 0, 0, 0);

    /// Construct an RGBW pixel from channel values.
    #[must_use]
    pub const fn new(red: u8, green: u8, blue: u8, white: u8) -> Self {
        Self {
            red,
            green,
            blue,
            white,
        }
    }

    /// Scale each channel by `brightness / 255` using rounded integer scaling.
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

/// Sealed trait for pixel formats supported by WS2812 drivers.
pub trait Pixel: Copy + sealed::Sealed {
    /// Number of wire bytes per pixel.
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

/// Return the DMA pulse count required for `leds` pixels of type `P`, saturating on overflow.
#[must_use]
pub const fn pulses_for_leds<P: Pixel>(leds: usize) -> usize {
    leds.saturating_mul(P::CHANNELS)
        .saturating_mul(8)
        .saturating_add(1)
}
