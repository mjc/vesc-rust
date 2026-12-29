pub use crate::buffer::{
    decode_float32_auto, saturating_round_f32_to_i8, saturating_round_f32_to_i32,
    saturating_round_f32_to_u8, saturating_round_f32_to_u16, saturating_round_f32_to_u32,
};

/// Semantic value encoded as a scaled integer field in VESC wire messages.
pub trait CustomConfigScaledValue: Sized {
    /// Decode a scaled wire value into this semantic type, rejecting invalid values.
    fn decode_scaled(value: f32) -> Option<Self>;

    /// Return the unscaled scalar before multiplying by the field scale factor.
    fn encode_scaled(self) -> f32;
}

impl CustomConfigScaledValue for f32 {
    #[inline]
    fn decode_scaled(value: f32) -> Option<Self> {
        Some(value)
    }

    #[inline]
    fn encode_scaled(self) -> f32 {
        self
    }
}

/// Project an `Option<T>` or `Result<T, E>` decode output into `Option<T>`.
pub trait IntoOption<T> {
    /// Convert this fallible decode result into `Option<T>`.
    fn into_option(self) -> Option<T>;
}

impl<T> IntoOption<T> for Option<T> {
    #[inline]
    fn into_option(self) -> Option<T> {
        self
    }
}

impl<T, E> IntoOption<T> for Result<T, E> {
    #[inline]
    fn into_option(self) -> Option<T> {
        self.ok()
    }
}

/// Normalize a fallible decode output into `Option<T>`.
#[inline]
pub fn into_option<T, R: IntoOption<T>>(value: R) -> Option<T> {
    value.into_option()
}

/// Convert `i32` to `f32` for scaled 32-bit VESC wire decoding.
#[must_use]
#[inline]
#[expect(
    clippy::as_conversions,
    clippy::cast_precision_loss,
    reason = "wire scaling converts 32-bit signed integers into f32"
)]
pub const fn i32_to_f32(value: i32) -> f32 {
    value as f32
}

/// Convert `u32` to `f32` for scaled 32-bit VESC wire decoding.
#[must_use]
#[inline]
#[expect(
    clippy::as_conversions,
    clippy::cast_precision_loss,
    reason = "wire scaling converts 32-bit unsigned integers into f32"
)]
pub const fn u32_to_f32(value: u32) -> f32 {
    value as f32
}
