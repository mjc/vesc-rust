//! Wire-order LED pixel types and exact SWAR packed-`u32` integer color math.
//!
//! Every [`Pixel`] type stores its bytes in the exact order the LEDs expect on
//! the wire, so sending a `&[Grb]` or `&[Grbw]` slice requires zero runtime
//! conversion. Color math uses SWAR (SIMD Within A Register) on packed `u32`
//! channels, evaluating exact half-up `round(x * s / 255)` scaling and
//! `round((a * (255 - t) + b * t) / 255)` blending for all four channels in
//! parallel with zero floating-point instructions and zero division.

/// Exact half-up division by 255 for two independent 16-bit lanes in `t`.
///
/// Precondition: each 16-bit lane of `t` holds `v + 128` where `v <= 255 * 255`,
/// so each lane is at most `65,153 <= 65,535` and never carries across lanes.
#[inline]
const fn swar_div255_round(t: u32) -> u32 {
    (t.wrapping_add((t >> 8) & 0x00ff_00ff) >> 8) & 0x00ff_00ff
}

/// Scale all four byte lanes of `px` by `scale / 255`, rounded half-up.
///
/// Channel-order independent: works identically on any packed 3- or 4-byte
/// wire layout.
#[inline]
#[must_use]
pub const fn swar_scale(px: u32, scale: u8) -> u32 {
    let s = u32::from_le_bytes([scale, 0, 0, 0]);
    let lo = (px & 0x00ff_00ff).wrapping_mul(s).wrapping_add(0x0080_0080);
    let hi = ((px >> 8) & 0x00ff_00ff)
        .wrapping_mul(s)
        .wrapping_add(0x0080_0080);
    swar_div255_round(lo) | (swar_div255_round(hi) << 8)
}

/// Blend all four byte lanes from `orig` toward `target` by `alpha / 255`,
/// rounded half-up.
///
/// `alpha == 0` returns `orig` and `alpha == 255` returns `target`.
/// Channel-order independent.
#[inline]
#[must_use]
pub const fn swar_blend(orig: u32, target: u32, alpha: u8) -> u32 {
    let a = u32::from_le_bytes([alpha, 0, 0, 0]);
    let inv = 255_u32.wrapping_sub(a);
    let lo = (orig & 0x00ff_00ff)
        .wrapping_mul(inv)
        .wrapping_add((target & 0x00ff_00ff).wrapping_mul(a))
        .wrapping_add(0x0080_0080);
    let hi = ((orig >> 8) & 0x00ff_00ff)
        .wrapping_mul(inv)
        .wrapping_add(((target >> 8) & 0x00ff_00ff).wrapping_mul(a))
        .wrapping_add(0x0080_0080);
    swar_div255_round(lo) | (swar_div255_round(hi) << 8)
}

/// Saturating per-byte addition of all four lanes in `a` and `b`.
#[inline]
#[must_use]
pub const fn swar_add_sat(a: u32, b: u32) -> u32 {
    let [a0, a1, a2, a3] = a.to_le_bytes();
    let [b0, b1, b2, b3] = b.to_le_bytes();
    u32::from_le_bytes([
        a0.saturating_add(b0),
        a1.saturating_add(b1),
        a2.saturating_add(b2),
        a3.saturating_add(b3),
    ])
}

/// Quadratic gamma correction (`round(c^2 / 255)`) applied to all four byte lanes.
#[inline]
#[must_use]
pub const fn swar_gamma(px: u32) -> u32 {
    let [b0, b1, b2, b3] = px.to_le_bytes();
    u32::from_le_bytes([
        vesc_math::scale_u8(b0, b0),
        vesc_math::scale_u8(b1, b1),
        vesc_math::scale_u8(b2, b2),
        vesc_math::scale_u8(b3, b3),
    ])
}

/// Division-free `value / 43` for `u8`, avoiding `__aeabi_uidiv` on Cortex-M0.
#[inline]
const fn div_by_43(value: u8) -> u8 {
    let v = u32::from_le_bytes([value, 0, 0, 0]);
    ((v.wrapping_mul(191)) >> 13).to_le_bytes()[0]
}

/// Convert an 8-bit hue and brightness value into RGB `[r, g, b]` without
/// floats or division.
#[inline]
#[must_use]
pub const fn hsv_to_rgb(hue: u8, val: u8) -> [u8; 3] {
    let region = div_by_43(hue);
    let remainder = hue.wrapping_sub(region.wrapping_mul(43));
    let ramp = remainder.wrapping_mul(6);
    let pos = if region & 1 == 0 {
        ramp
    } else {
        u8::MAX.wrapping_sub(ramp)
    };
    let mid = if val == u8::MAX {
        pos
    } else {
        vesc_math::scale_u8(val, pos)
    };
    match region {
        0 => [val, mid, 0],
        1 => [mid, val, 0],
        2 => [0, val, mid],
        3 => [0, mid, val],
        4 => [mid, 0, val],
        _ => [val, 0, mid],
    }
}

/// Wire-order-independent packed RGBW color (`0xWWRRGGBB`) used by patterns
/// and combinators before converting to a strip's wire [`Pixel`] format.
///
/// Using a single `u32` lets all four channels pass in one ARM register and
/// scale or blend in parallel via SWAR arithmetic.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(transparent)]
pub struct Color(u32);

impl Color {
    /// All channels off.
    pub const OFF: Self = Self(0);
    /// Full-brightness red.
    pub const RED: Self = Self::rgb(255, 0, 0);
    /// Full-brightness green.
    pub const GREEN: Self = Self::rgb(0, 255, 0);
    /// Full-brightness blue.
    pub const BLUE: Self = Self::rgb(0, 0, 255);
    /// Full-brightness RGB white (`w = 0`).
    pub const WHITE: Self = Self::rgb(255, 255, 255);
    /// Dedicated white channel only (`r = g = b = 0, w = 255`) for RGBW strips.
    pub const WHITE_CHANNEL: Self = Self::rgbw(0, 0, 0, 255);
    /// Warm amber.
    pub const AMBER: Self = Self::rgb(255, 140, 0);
    /// Full-brightness cyan.
    pub const CYAN: Self = Self::rgb(0, 255, 255);
    /// Full-brightness magenta.
    pub const MAGENTA: Self = Self::rgb(255, 0, 255);
    /// Full-brightness yellow.
    pub const YELLOW: Self = Self::rgb(255, 255, 0);

    /// Construct an RGB color with `white = 0`.
    #[inline]
    #[must_use]
    pub const fn rgb(red: u8, green: u8, blue: u8) -> Self {
        Self(u32::from_be_bytes([0, red, green, blue]))
    }

    /// Construct an RGBW color.
    #[inline]
    #[must_use]
    pub const fn rgbw(red: u8, green: u8, blue: u8, white: u8) -> Self {
        Self(u32::from_be_bytes([white, red, green, blue]))
    }

    /// Construct a color from raw `0xWWRRGGBB` bits.
    #[inline]
    #[must_use]
    pub const fn from_wwrrggbb(bits: u32) -> Self {
        Self(bits)
    }

    /// Return the raw `0xWWRRGGBB` packed representation.
    #[inline]
    #[must_use]
    pub const fn to_wwrrggbb(self) -> u32 {
        self.0
    }

    /// Construct an RGB color from an 8-bit hue and value (full saturation).
    #[inline]
    #[must_use]
    pub const fn from_hsv(hue: u8, val: u8) -> Self {
        let [r, g, b] = hsv_to_rgb(hue, val);
        Self::rgb(r, g, b)
    }

    /// Red channel (`0..=255`).
    #[inline]
    #[must_use]
    pub const fn red(self) -> u8 {
        self.0.to_be_bytes()[1]
    }

    /// Green channel (`0..=255`).
    #[inline]
    #[must_use]
    pub const fn green(self) -> u8 {
        self.0.to_be_bytes()[2]
    }

    /// Blue channel (`0..=255`).
    #[inline]
    #[must_use]
    pub const fn blue(self) -> u8 {
        self.0.to_be_bytes()[3]
    }

    /// White channel (`0..=255`).
    #[inline]
    #[must_use]
    pub const fn white(self) -> u8 {
        self.0.to_be_bytes()[0]
    }

    /// Unpack `[red, green, blue, white]`.
    #[inline]
    #[must_use]
    pub const fn to_rgbw(self) -> [u8; 4] {
        let [w, r, g, b] = self.0.to_be_bytes();
        [r, g, b, w]
    }

    /// Dim every channel by `brightness / 255` using exact SWAR integer math.
    #[inline]
    #[must_use]
    pub const fn scaled(self, brightness: u8) -> Self {
        Self(swar_scale(self.0, brightness))
    }

    /// Linearly blend from `self` toward `target` by `alpha / 255` using exact
    /// SWAR integer math.
    #[inline]
    #[must_use]
    pub const fn blend(self, target: Self, alpha: u8) -> Self {
        Self(swar_blend(self.0, target.0, alpha))
    }

    /// Add `other` onto `self` with per-channel saturation at `255`.
    #[inline]
    #[must_use]
    pub const fn add_sat(self, other: Self) -> Self {
        Self(swar_add_sat(self.0, other.0))
    }

    /// Apply quadratic gamma (`round(c^2 / 255)`) to each channel.
    #[inline]
    #[must_use]
    pub const fn gamma(self) -> Self {
        Self(swar_gamma(self.0))
    }

    /// Convert to any wire-order [`Pixel`] type (`Grb`, `Rgb`, `Grbw`, `Rgbw`,
    /// or `Wrgb`).
    #[inline]
    #[must_use]
    pub fn into_pixel<P: Pixel>(self) -> P {
        P::from_color(self)
    }
}

mod sealed {
    /// # Safety
    ///
    /// The type must consist only of `u8` fields in wire order, without padding.
    pub unsafe trait WireLayout: Copy {}
}

/// A color type laid out in exact wire byte order: [`Grb`], [`Rgb`], [`Grbw`],
/// [`Rgbw`], or [`Wrgb`].
///
/// Sealed so [`Pixel::slice_as_bytes`] is guaranteed sound with zero padding.
pub trait Pixel: sealed::WireLayout + Default + Eq {
    /// How many bytes one LED takes: `3` for RGB strips, `4` for RGBW strips.
    const CHANNELS: usize = size_of::<Self>();

    /// Convert a wire-order-independent [`Color`] into this wire layout.
    #[must_use]
    fn from_color(color: Color) -> Self;

    /// Convert this pixel into a wire-order-independent [`Color`].
    #[must_use]
    fn to_color(self) -> Color;

    /// View one pixel as its wire bytes.
    #[inline]
    #[must_use]
    fn as_wire_bytes(&self) -> &[u8] {
        // SAFETY: `WireLayout` types are `#[repr(C)]` structs of `u8` with no
        // padding, so the whole value is initialized `u8` bytes.
        unsafe { core::slice::from_raw_parts(core::ptr::from_ref(self).cast(), Self::CHANNELS) }
    }

    /// View a contiguous pixel slice as raw wire bytes (zero copy).
    #[inline]
    #[must_use]
    fn slice_as_bytes(pixels: &[Self]) -> &[u8] {
        // SAFETY: `WireLayout` types are `#[repr(C)]` structs of `u8` with no
        // padding, so the slice's whole memory is initialized `u8` bytes.
        unsafe { core::slice::from_raw_parts(pixels.as_ptr().cast(), size_of_val(pixels)) }
    }
}

/// Define a 3-channel RGB wire-order pixel type.
macro_rules! pixel_rgb {
    (
        $(#[$doc:meta])*
        $name:ident { $b0:ident, $b1:ident, $b2:ident }
        new($red:ident, $green:ident, $blue:ident)
    ) => {
        $(#[$doc])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
        #[repr(C)]
        pub struct $name {
            #[doc = concat!("How bright ", stringify!($b0), " is.")]
            pub $b0: u8,
            #[doc = concat!("How bright ", stringify!($b1), " is.")]
            pub $b1: u8,
            #[doc = concat!("How bright ", stringify!($b2), " is.")]
            pub $b2: u8,
        }

        // SAFETY: `repr(C)` struct containing only three `u8` fields in wire order.
        unsafe impl sealed::WireLayout for $name {}

        impl Pixel for $name {
            #[inline]
            fn from_color(color: Color) -> Self {
                Self::new(color.red(), color.green(), color.blue())
            }

            #[inline]
            fn to_color(self) -> Color {
                Color::rgb(self.red, self.green, self.blue)
            }
        }

        impl From<Color> for $name {
            #[inline]
            fn from(color: Color) -> Self {
                Self::from_color(color)
            }
        }

        impl From<$name> for Color {
            #[inline]
            fn from(pixel: $name) -> Self {
                pixel.to_color()
            }
        }

        impl $name {
            /// Off.
            pub const OFF: Self = Self { $b0: 0, $b1: 0, $b2: 0 };
            /// Full-brightness red.
            pub const RED: Self = Self { red: u8::MAX, ..Self::OFF };
            /// Full-brightness green.
            pub const GREEN: Self = Self { green: u8::MAX, ..Self::OFF };
            /// Full-brightness blue.
            pub const BLUE: Self = Self { blue: u8::MAX, ..Self::OFF };
            /// Full-brightness RGB white.
            pub const WHITE: Self = Self { red: u8::MAX, green: u8::MAX, blue: u8::MAX };

            /// Create a color from `(red, green, blue)`, whatever byte order
            /// the LEDs use on the wire.
            #[inline]
            #[must_use]
            pub const fn new($red: u8, $green: u8, $blue: u8) -> Self {
                Self { $b0, $b1, $b2 }
            }

            /// Create a color from an 8-bit hue and value (full saturation).
            #[inline]
            #[must_use]
            pub const fn from_hsv(hue: u8, val: u8) -> Self {
                let [red, green, blue] = hsv_to_rgb(hue, val);
                Self::new(red, green, blue)
            }

            #[inline]
            const fn pack(self) -> u32 {
                u32::from_le_bytes([self.$b0, self.$b1, self.$b2, 0])
            }

            #[inline]
            const fn unpack(bits: u32) -> Self {
                let [c0, c1, c2, _] = bits.to_le_bytes();
                Self { $b0: c0, $b1: c1, $b2: c2 }
            }

            /// Return this color dimmed to `brightness` out of 255 (exact
            /// half-up SWAR integer rounding).
            #[inline]
            #[must_use]
            pub const fn scaled(self, brightness: u8) -> Self {
                Self::unpack(swar_scale(self.pack(), brightness))
            }

            /// Blend from `self` toward `target` by `alpha` out of 255 (exact
            /// half-up SWAR integer rounding).
            #[inline]
            #[must_use]
            pub const fn blend(self, target: Self, alpha: u8) -> Self {
                Self::unpack(swar_blend(self.pack(), target.pack(), alpha))
            }

            /// Add `other` onto `self` with per-channel saturation at `255`.
            #[inline]
            #[must_use]
            pub const fn add_sat(self, other: Self) -> Self {
                Self::unpack(swar_add_sat(self.pack(), other.pack()))
            }

            /// Apply quadratic gamma (`round(c^2 / 255)`) to each channel.
            #[inline]
            #[must_use]
            pub const fn gamma(self) -> Self {
                Self::unpack(swar_gamma(self.pack()))
            }
        }
    };
}

/// Define a 4-channel RGBW wire-order pixel type.
macro_rules! pixel_rgbw {
    (
        $(#[$doc:meta])*
        $name:ident { $b0:ident, $b1:ident, $b2:ident, $b3:ident }
        new($red:ident, $green:ident, $blue:ident, $white:ident)
    ) => {
        $(#[$doc])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
        #[repr(C)]
        pub struct $name {
            #[doc = concat!("How bright ", stringify!($b0), " is.")]
            pub $b0: u8,
            #[doc = concat!("How bright ", stringify!($b1), " is.")]
            pub $b1: u8,
            #[doc = concat!("How bright ", stringify!($b2), " is.")]
            pub $b2: u8,
            #[doc = concat!("How bright ", stringify!($b3), " is.")]
            pub $b3: u8,
        }

        // SAFETY: `repr(C)` struct containing only four `u8` fields in wire order.
        unsafe impl sealed::WireLayout for $name {}

        impl Pixel for $name {
            #[inline]
            fn from_color(color: Color) -> Self {
                let [r, g, b, w] = color.to_rgbw();
                Self::new(r, g, b, w)
            }

            #[inline]
            fn to_color(self) -> Color {
                Color::rgbw(self.red, self.green, self.blue, self.white)
            }
        }

        impl From<Color> for $name {
            #[inline]
            fn from(color: Color) -> Self {
                Self::from_color(color)
            }
        }

        impl From<$name> for Color {
            #[inline]
            fn from(pixel: $name) -> Self {
                pixel.to_color()
            }
        }

        impl $name {
            /// Off.
            pub const OFF: Self = Self { $b0: 0, $b1: 0, $b2: 0, $b3: 0 };
            /// Full-brightness red.
            pub const RED: Self = Self { red: u8::MAX, ..Self::OFF };
            /// Full-brightness green.
            pub const GREEN: Self = Self { green: u8::MAX, ..Self::OFF };
            /// Full-brightness blue.
            pub const BLUE: Self = Self { blue: u8::MAX, ..Self::OFF };
            /// Full-brightness dedicated white channel.
            pub const WHITE: Self = Self { white: u8::MAX, ..Self::OFF };

            /// Create a color from `(red, green, blue, white)`, whatever byte
            /// order the LEDs use on the wire.
            #[inline]
            #[must_use]
            pub const fn new($red: u8, $green: u8, $blue: u8, $white: u8) -> Self {
                Self { $b0, $b1, $b2, $b3 }
            }

            /// Create an RGB color (`white = 0`) from an 8-bit hue and value.
            #[inline]
            #[must_use]
            pub const fn from_hsv(hue: u8, val: u8) -> Self {
                let [red, green, blue] = hsv_to_rgb(hue, val);
                Self::new(red, green, blue, 0)
            }

            #[inline]
            const fn pack(self) -> u32 {
                u32::from_le_bytes([self.$b0, self.$b1, self.$b2, self.$b3])
            }

            #[inline]
            const fn unpack(bits: u32) -> Self {
                let [c0, c1, c2, c3] = bits.to_le_bytes();
                Self { $b0: c0, $b1: c1, $b2: c2, $b3: c3 }
            }

            /// Return this color dimmed to `brightness` out of 255 (exact
            /// half-up SWAR integer rounding).
            #[inline]
            #[must_use]
            pub const fn scaled(self, brightness: u8) -> Self {
                Self::unpack(swar_scale(self.pack(), brightness))
            }

            /// Blend from `self` toward `target` by `alpha` out of 255 (exact
            /// half-up SWAR integer rounding).
            #[inline]
            #[must_use]
            pub const fn blend(self, target: Self, alpha: u8) -> Self {
                Self::unpack(swar_blend(self.pack(), target.pack(), alpha))
            }

            /// Add `other` onto `self` with per-channel saturation at `255`.
            #[inline]
            #[must_use]
            pub const fn add_sat(self, other: Self) -> Self {
                Self::unpack(swar_add_sat(self.pack(), other.pack()))
            }

            /// Apply quadratic gamma (`round(c^2 / 255)`) to each channel.
            #[inline]
            #[must_use]
            pub const fn gamma(self) -> Self {
                Self::unpack(swar_gamma(self.pack()))
            }
        }
    };
}

pixel_rgb! {
    /// Three-channel pixel in green-red-blue wire order (WS2812 / WS2812B / SK6812 RGB).
    ///
    /// This is the right type for most strips. Construct with `(red, green, blue)`
    /// via [`Grb::new`]; bytes are stored in wire order `[green, red, blue]`.
    Grb { green, red, blue }
    new(red, green, blue)
}

pixel_rgb! {
    /// Three-channel pixel in red-green-blue wire order (WS2811 and compatible strips).
    Rgb { red, green, blue }
    new(red, green, blue)
}

pixel_rgbw! {
    /// Four-channel pixel in green-red-blue-white wire order (SK6812 RGBW).
    Grbw { green, red, blue, white }
    new(red, green, blue, white)
}

pixel_rgbw! {
    /// Four-channel pixel in red-green-blue-white wire order.
    Rgbw { red, green, blue, white }
    new(red, green, blue, white)
}

pixel_rgbw! {
    /// Four-channel pixel in white-red-green-blue wire order (used by some Refloat/VESC strips).
    Wrgb { white, red, green, blue }
    new(red, green, blue, white)
}

impl From<Rgb> for Grb {
    #[inline]
    fn from(p: Rgb) -> Self {
        Self::new(p.red, p.green, p.blue)
    }
}

impl From<Grb> for Rgb {
    #[inline]
    fn from(p: Grb) -> Self {
        Self::new(p.red, p.green, p.blue)
    }
}

impl From<Grb> for Grbw {
    #[inline]
    fn from(p: Grb) -> Self {
        Self::new(p.red, p.green, p.blue, 0)
    }
}

impl From<Rgb> for Rgbw {
    #[inline]
    fn from(p: Rgb) -> Self {
        Self::new(p.red, p.green, p.blue, 0)
    }
}

/// Return the number of timer pulses needed for `leds` pixels of type `P`:
/// `leds * P::CHANNELS * 8 + 1` (one pulse per bit plus one trailing reset pulse).
#[must_use]
pub const fn pulses_for_leds<P: Pixel>(leds: usize) -> usize {
    leds.saturating_mul(P::CHANNELS)
        .saturating_mul(8)
        .saturating_add(1)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn swar_scale_is_exact_half_up_for_all_65536_byte_pairs() {
        for x in 0..=u8::MAX {
            for s in 0..=u8::MAX {
                let exact = u8::try_from((u32::from(x) * u32::from(s) * 2 + 255) / 510).unwrap();
                let got = Color::rgb(x, x, x).scaled(s);
                assert_eq!(got.red(), exact, "x={x} s={s}");
                assert_eq!(got.green(), exact, "x={x} s={s}");
                assert_eq!(got.blue(), exact, "x={x} s={s}");
            }
        }
    }

    #[test]
    fn swar_blend_matches_exact_half_up_across_channels_without_lane_bleed() {
        let a = Color::rgbw(255, 0, 128, 255);
        let b = Color::rgbw(0, 255, 64, 255);
        for alpha in 0..=u8::MAX {
            let got = a.blend(b, alpha);
            for (got_ch, (ac, bc)) in got
                .to_rgbw()
                .into_iter()
                .zip(a.to_rgbw().into_iter().zip(b.to_rgbw()))
            {
                let num = u32::from(ac) * u32::from(255 - alpha) + u32::from(bc) * u32::from(alpha);
                let exact = u8::try_from((num * 2 + 255) / 510).unwrap();
                assert_eq!(got_ch, exact, "alpha={alpha} a={ac} b={bc}");
            }
        }
    }

    #[test]
    fn wire_layouts_match_exact_byte_order() {
        assert_eq!(Grb::new(1, 2, 3).as_wire_bytes(), &[2, 1, 3]);
        assert_eq!(Rgb::new(1, 2, 3).as_wire_bytes(), &[1, 2, 3]);
        assert_eq!(Grbw::new(1, 2, 3, 4).as_wire_bytes(), &[2, 1, 3, 4]);
        assert_eq!(Rgbw::new(1, 2, 3, 4).as_wire_bytes(), &[1, 2, 3, 4]);
        assert_eq!(Wrgb::new(1, 2, 3, 4).as_wire_bytes(), &[4, 1, 2, 3]);
        let pair = [Grb::new(10, 20, 30), Grb::new(40, 50, 60)];
        assert_eq!(Grb::slice_as_bytes(&pair), &[20, 10, 30, 50, 40, 60]);
    }
}
