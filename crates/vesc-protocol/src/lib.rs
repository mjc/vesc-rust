//! Typed `no_std` general VESC framing and wire-cursor primitives for host tools and packages.
//!
//! Device builds must stay `no_std` and must not link `alloc` or `std`.
//!
//! This crate owns general VESC framing (`app_data`), checked endian slice
//! cursors (`LeReader`, `BeReader`, `LeWriter`, `BeWriter`), VESC buffer
//! primitive encodings, and the [`wire_enum!`] macro. Domain-specific package
//! protocols belong in their own crates (such as `refloat-protocol` or `keel-protocol`).

#![no_std]
#![deny(warnings)]
#![forbid(unused_extern_crates)]
// Embedded package code has no unwinder or operator console. Reject explicit
// crash paths in production while still allowing ordinary assertions in tests.
#![cfg_attr(
    not(test),
    deny(
        clippy::allow_attributes,
        clippy::allow_attributes_without_reason,
        clippy::arithmetic_side_effects,
        clippy::as_conversions,
        clippy::expect_used,
        clippy::indexing_slicing,
        clippy::mem_forget,
        clippy::missing_safety_doc,
        clippy::multiple_unsafe_ops_per_block,
        clippy::panic,
        clippy::todo,
        clippy::undocumented_unsafe_blocks,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

#[cfg(test)]
extern crate std;

/// Fixed-shape VESC app-data request and header parsing.
pub mod app_data;
/// Versioned VESC firmware `app_configuration` interchange schemas and persistence-proof types.
pub mod appconf;
/// VESC firmware buffer-compatible primitive encoders and checked slice cursors.
pub mod buffer;
/// VESC CAN-target forwarding (`COMM_FORWARD_CAN`) and local bus discovery (`COMM_PING_CAN`).
pub mod can;
/// Canonical VESC communication command identifiers.
pub mod comm;
/// VESC UART CRC-16/XMODEM checksum helpers.
pub mod crc;
mod declaration_macros;
/// Short VESC UART framing (`0x02 <len> <payload> <crc16_be> 0x03`).
pub mod short_frame;
pub mod telemetry;
mod wire_support;

pub use buffer::{BeReader, BeWriter, CursorError, LeReader, LeWriter, ReadBoolError};
pub use crc::{crc16, crc16_update, crc32_ieee, crc32_ieee_update, crc32c, crc32c_update};
pub use short_frame::{
    PACKET_START_16B, PACKET_START_24B, SHORT_FRAME_END, SHORT_FRAME_OVERHEAD, SHORT_FRAME_START,
    ShortFrameDecoder, ShortFrameError, encode_short_frame, parse_short_frame,
    push_short_frame_byte, seal_short_frame, write_short_frame,
};
/// Derive fixed-layout wire encoding and decoding without linking firmware crates.
///
/// ```
/// use vesc_protocol::{VescMessage, wire_enum};
///
/// wire_enum! {
///     pub enum Mode {
///         Idle = 0,
///         Active = 1,
///     }
/// }
///
/// #[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
/// #[vesc_message(id = 0x2a, endian = "be")]
/// struct Status {
///     #[vesc_message(wire = u8)]
///     mode: Mode,
///     #[vesc_message(scale = 10.0, wire = i16)]
///     voltage: f32,
///     #[vesc_message(float32_auto)]
///     current: f32,
/// }
///
/// let msg = Status {
///     mode: Mode::Active,
///     voltage: 50.4,
///     current: 12.5,
/// };
/// let bytes = msg.to_wire_bytes();
/// assert_eq!(bytes.len(), Status::WIRE_LEN);
/// assert_eq!(Status::decode(&bytes), Some(msg));
/// assert_eq!(Status::decode(&[0x2a, 99, 0, 0, 0, 0, 0, 0]), None);
/// ```
#[cfg(feature = "derive")]
pub use vescpkg_derive::VescProtocolMessage as VescMessage;
pub use wire_support::CustomConfigScaledValue;

/// Hidden runtime helpers called by `#[derive(vesc_protocol::VescMessage)]`.
#[doc(hidden)]
pub mod __wire_support {
    pub use crate::buffer::{float32_auto_bits, saturating_round_f32_to_i16};
    pub use crate::wire_support::{
        IntoOption, decode_float32_auto, i32_to_f32, into_option, saturating_round_f32_to_i8,
        saturating_round_f32_to_i32, saturating_round_f32_to_u8, saturating_round_f32_to_u16,
        saturating_round_f32_to_u32, u32_to_f32,
    };
}

/// Error returned when a wire byte does not match a known [`wire_enum!`] variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct UnknownWireId(u8);

impl UnknownWireId {
    /// Construct an unknown-wire-ID error from the rejected byte.
    #[must_use]
    pub const fn new(id: u8) -> Self {
        Self(id)
    }

    /// Return the rejected wire byte.
    #[must_use]
    pub const fn get(self) -> u8 {
        self.0
    }
}

impl From<UnknownWireId> for u8 {
    #[inline]
    fn from(error: UnknownWireId) -> Self {
        error.0
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::fmt::Display for UnknownWireId {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "unknown wire ID: {}", self.0)
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::error::Error for UnknownWireId {}

/// Non-zero wire image version (`1..=u32::MAX`).
///
/// Absent prior installed versions are represented as `Option<ImageVersion>` and
/// encoded as `0` on the wire.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct ImageVersion(core::num::NonZeroU32);

impl ImageVersion {
    /// Wrap a validated [`core::num::NonZeroU32`].
    #[inline]
    #[must_use]
    pub const fn new(version: core::num::NonZeroU32) -> Self {
        Self(version)
    }

    /// Construct a version from a raw wire word, rejecting `0`.
    #[inline]
    #[must_use]
    pub const fn try_new(raw: u32) -> Option<Self> {
        match core::num::NonZeroU32::new(raw) {
            Some(v) => Some(Self(v)),
            None => None,
        }
    }

    /// Return the underlying non-zero `u32` version.
    #[inline]
    #[must_use]
    pub const fn get(self) -> u32 {
        self.0.get()
    }

    /// Return the little-endian wire encoding of this version.
    #[inline]
    #[must_use]
    pub const fn to_le_bytes(self) -> [u8; 4] {
        self.0.get().to_le_bytes()
    }

    /// Return the big-endian wire encoding of this version.
    #[inline]
    #[must_use]
    pub const fn to_be_bytes(self) -> [u8; 4] {
        self.0.get().to_be_bytes()
    }

    /// Serialize an optional version (`None` encodes as `0`).
    #[inline]
    #[must_use]
    pub const fn option_to_raw(version: Option<Self>) -> u32 {
        match version {
            Some(v) => v.get(),
            None => 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::ImageVersion;

    #[test]
    fn image_version_rejects_zero_and_round_trips_bytes() {
        assert_eq!(ImageVersion::try_new(0), None);
        assert_eq!(ImageVersion::option_to_raw(None), 0);
        let version = ImageVersion::try_new(0x0102_0304).expect("non-zero version");
        assert_eq!(version.get(), 0x0102_0304);
        assert_eq!(ImageVersion::option_to_raw(Some(version)), 0x0102_0304);
        assert_eq!(version.to_le_bytes(), [0x04, 0x03, 0x02, 0x01]);
        assert_eq!(version.to_be_bytes(), [0x01, 0x02, 0x03, 0x04]);
    }
}
