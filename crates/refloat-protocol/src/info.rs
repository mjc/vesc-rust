//! Refloat `COMMAND_INFO` (`0`) v1 and v2 response decoders (`cmd_info` in `lukash/refloat` `src/main.c`).

use bitflags::bitflags;
use vesc_protocol::BeReader;

use crate::{Command, DecodeError, decode_app_data_header, decode_vesc_payload_header, trim_nul};

/// Fixed string buffer length used in `COMMAND_INFO` v2 (`package_name` and `version_suffix`).
pub const INFO_STRING_LEN: usize = 20;
/// Exact byte length of a `COMMAND_INFO` v1 body after `[101, 0]`.
pub const INFO_V1_BODY_LEN: usize = 3;
/// Exact byte length of a `COMMAND_INFO` v2 body after `[101, 0]` (`2 + 20 + 3 + 20 + 4 + 4 + 4 + 1`).
pub const INFO_V2_BODY_LEN: usize = 2 + INFO_STRING_LEN + 3 + INFO_STRING_LEN + 3 * 4 + 1;

bitflags! {
    /// Refloat package capability bitmap carried in `COMMAND_INFO` v2.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct Capabilities: u32 {
        /// LEDs are configured (`mode != LED_MODE_OFF`, bit 0).
        const LEDS = 1 << 0;
        /// External Light Control Module mode is enabled (`LED_MODE_EXTERNAL`, bit 1).
        const EXTERNAL_LEDS = 1 << 1;
        /// GNSS receiver has reported an update (bit 2).
        const GNSS = 1 << 2;
        /// Onboard data recorder is available (bit 31).
        const DATA_RECORDER = 1 << 31;
    }
}

/// Decoded `COMMAND_INFO` v1 payload (`[version_x10, build, led_type]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct InfoV1 {
    /// Major version (`version_x10 / 10`).
    pub major: u8,
    /// Minor version (`version_x10 % 10`).
    pub minor: u8,
    /// Build number.
    pub build: u8,
    /// Legacy LED mode (`3` indicates external LCM).
    pub led_type: u8,
}

/// Decoded `COMMAND_INFO` v2 payload (zero-copy over the response slice).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct InfoV2<'a> {
    /// Echoed request flags byte.
    pub flags: u8,
    /// Package name trimmed at the first NUL byte.
    pub package_name: &'a [u8],
    /// Semantic major version.
    pub major: u8,
    /// Semantic minor version.
    pub minor: u8,
    /// Semantic patch version.
    pub patch: u8,
    /// Optional version suffix trimmed at the first NUL byte.
    pub version_suffix: &'a [u8],
    /// Short 32-bit git commit hash.
    pub git_hash: u32,
    /// Control loop / system tick rate in Hz.
    pub system_tick_rate_hz: u32,
    /// Advertised package capabilities with unknown future bits retained via [`Capabilities::from_bits_retain`].
    pub capabilities: Capabilities,
    /// Trailing extra flags byte.
    pub extra_flags: u8,
}

impl<'a> InfoV2<'a> {
    /// Borrow [`Self::package_name`] as UTF-8 if valid.
    #[must_use]
    pub fn package_name_str(&self) -> Option<&'a str> {
        core::str::from_utf8(self.package_name).ok()
    }

    /// Borrow [`Self::version_suffix`] as UTF-8 if valid.
    #[must_use]
    pub fn version_suffix_str(&self) -> Option<&'a str> {
        core::str::from_utf8(self.version_suffix).ok()
    }

    /// Return only the known capability bits defined by [`Capabilities`].
    #[inline]
    #[must_use]
    pub const fn known_capabilities(&self) -> Capabilities {
        Capabilities::from_bits_truncate(self.capabilities.bits())
    }

    /// Return the full raw 32-bit capability word including any unknown future bits.
    #[inline]
    #[must_use]
    pub const fn raw_capabilities(&self) -> u32 {
        self.capabilities.bits()
    }
}

/// Decoded `COMMAND_INFO` (`0`) response body.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InfoReply<'a> {
    /// Legacy 3-byte v1 response.
    V1(InfoV1),
    /// Structured 58-byte v2 response.
    V2(InfoV2<'a>),
}

/// Decode a `COMMAND_INFO` response body immediately following `[101, 0]`.
///
/// # Errors
///
/// Returns [`DecodeError::Length`] if truncated or [`DecodeError::UnsupportedVersion`]
/// if a multi-byte response does not match v1 (`3 B`) or v2 (`version == 2`, `>= 58 B`).
pub fn decode_info_body(after_cmd: &[u8]) -> Result<InfoReply<'_>, DecodeError> {
    if let [version, build, led_type] = *after_cmd {
        let (major, minor) = vescpkg_rs_units::const_div::div_rem_const_u8::<10>(version);
        return Ok(InfoReply::V1(InfoV1 {
            major,
            minor,
            build,
            led_type,
        }));
    }
    let body = after_cmd
        .first_chunk::<INFO_V2_BODY_LEN>()
        .ok_or(DecodeError::Length)?;
    let mut input = BeReader::new(body);
    if input.read_u8()? != 2 {
        return Err(DecodeError::UnsupportedVersion);
    }
    Ok(InfoReply::V2(InfoV2 {
        flags: input.read_u8()?,
        package_name: trim_nul(input.read_slice(INFO_STRING_LEN)?),
        major: input.read_u8()?,
        minor: input.read_u8()?,
        patch: input.read_u8()?,
        version_suffix: trim_nul(input.read_slice(INFO_STRING_LEN)?),
        git_hash: input.read_u32()?,
        system_tick_rate_hz: input.read_u32()?,
        capabilities: Capabilities::from_bits_retain(input.read_u32()?),
        extra_flags: input.read_u8()?,
    }))
}

/// Decode a `COMMAND_INFO` response from a `COMM_CUSTOM_APP_DATA` payload (`[101, 0, ...]`).
///
/// # Errors
///
/// Returns [`DecodeError::Header`] if the prefix does not match `[101, 0]`, or any error
/// from [`decode_info_body`].
#[inline]
pub fn decode_info_app_data(payload: &[u8]) -> Result<InfoReply<'_>, DecodeError> {
    decode_info_body(decode_app_data_header(payload, Command::Info)?)
}

/// Decode a `COMMAND_INFO` response from a full VESC payload (`[36, 101, 0, ...]`).
///
/// # Errors
///
/// Returns [`DecodeError::Header`] if the prefix does not match `[36, 101, 0]`, or any error
/// from [`decode_info_body`].
#[inline]
pub fn decode_info_vesc_payload(payload: &[u8]) -> Result<InfoReply<'_>, DecodeError> {
    decode_info_body(decode_vesc_payload_header(payload, Command::Info)?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn decodes_info_v1_and_v2_and_retains_unknown_capability_bits() {
        assert_eq!(
            decode_info_body(&[13, 1, 3]),
            Ok(InfoReply::V1(InfoV1 {
                major: 1,
                minor: 3,
                build: 1,
                led_type: 3,
            }))
        );
        assert_eq!(
            decode_info_vesc_payload(&[36, 101, 0, 13, 1, 3]),
            Ok(InfoReply::V1(InfoV1 {
                major: 1,
                minor: 3,
                build: 1,
                led_type: 3,
            }))
        );

        let mut v2 = [0u8; INFO_V2_BODY_LEN];
        v2[0] = 2;
        v2[1] = 0;
        v2[2..9].copy_from_slice(b"Refloat");
        v2[22] = 1;
        v2[23] = 3;
        v2[24] = 2;
        v2[25..29].copy_from_slice(b"beta");
        v2[45..49].copy_from_slice(&0x4d80_0386u32.to_be_bytes());
        v2[49..53].copy_from_slice(&10_000u32.to_be_bytes());
        let unknown_bit = 0x100u32;
        let caps = (Capabilities::LEDS | Capabilities::EXTERNAL_LEDS | Capabilities::DATA_RECORDER)
            .bits()
            | unknown_bit;
        v2[53..57].copy_from_slice(&caps.to_be_bytes());
        v2[57] = 0;

        let InfoReply::V2(info) = decode_info_body(&v2).expect("valid v2 info") else {
            panic!("expected v2");
        };
        assert_eq!(info.package_name_str(), Some("Refloat"));
        assert_eq!((info.major, info.minor, info.patch), (1, 3, 2));
        assert_eq!(info.version_suffix_str(), Some("beta"));
        assert_eq!(info.capabilities.bits(), 0x8000_0103);
        assert_eq!(info.git_hash, 0x4d80_0386);
        assert_eq!(info.system_tick_rate_hz, 10_000);
        assert!(info.capabilities.contains(Capabilities::EXTERNAL_LEDS));
        assert!(info.capabilities.contains(Capabilities::DATA_RECORDER));
        assert_eq!(info.raw_capabilities(), caps);
        assert_eq!(
            info.known_capabilities(),
            Capabilities::LEDS | Capabilities::EXTERNAL_LEDS | Capabilities::DATA_RECORDER
        );
        assert_eq!(info.raw_capabilities() & unknown_bit, unknown_bit);
    }

    #[test]
    fn decodes_info_v1_version_across_all_bytes() {
        for version in 0u8..=u8::MAX {
            assert_eq!(
                decode_info_body(&[version, 7, 3]),
                Ok(InfoReply::V1(InfoV1 {
                    major: version / 10,
                    minor: version % 10,
                    build: 7,
                    led_type: 3,
                }))
            );
        }
    }

    proptest! {
        #[test]
        fn decode_info_body_never_panics(bytes in prop::collection::vec(any::<u8>(), 0..96)) {
            let _ = decode_info_body(&bytes);
        }
    }
}
