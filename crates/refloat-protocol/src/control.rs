//! Refloat lights and alerts control codecs (`COMMAND_LIGHTS_CONTROL = 20` and
//! `COMMAND_ALERTS_CONTROL = 36` in `lukash/refloat` `src/main.c`).

use bitflags::bitflags;
use vesc_protocol::app_data::parse_fixed_app_data_request;
use vesc_protocol::buffer::flag_if;
use vesc_protocol::{BeReader, BeWriter, SHORT_FRAME_OVERHEAD};

use crate::{
    COMM_CUSTOM_APP_DATA, Command, DecodeError, EncodeError, PACKAGE_ID, check_capacity,
    decode_app_data_header, decode_vesc_payload_header, seal_frame_with_app_data,
};

/// `COMMAND_ALERTS_CONTROL` opcode clearing a persistent fatal error (`1`).
pub const ALERTS_CONTROL_CLEAR_FATAL: u8 = 1;
/// Exact `COMM_CUSTOM_APP_DATA` length for `COMMAND_LIGHTS_CONTROL` (`[101, 20, mask(4), value]`).
pub const LIGHTS_CONTROL_APP_DATA_LEN: usize = 7;
/// Exact `COMM_CUSTOM_APP_DATA` length for `COMMAND_ALERTS_CONTROL` (`[101, 36, opcode]`).
pub const ALERTS_CONTROL_APP_DATA_LEN: usize = 3;
/// Exact `COMM_CUSTOM_APP_DATA` length for a `LightsStatus` response (`[101, 20, value]`).
pub const LIGHTS_STATUS_APP_DATA_LEN: usize = 3;

bitflags! {
    /// Bitmask selecting which fields of `COMMAND_LIGHTS_CONTROL` (`20`) to apply.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct LightsControlMask: u32 {
        /// Update overall lights enabled flag (`bit 0`).
        const ENABLED = 1 << 0;
        /// Update headlights enabled flag (`bit 1`).
        const HEADLIGHTS_ENABLED = 1 << 1;
    }
}

/// Runtime LED enable flags returned by `COMMAND_LIGHTS_CONTROL` (`20`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LightsStatus {
    /// Master lights enable (`bit 0`).
    pub enabled: bool,
    /// Headlights enable (`bit 1`).
    pub headlights_enabled: bool,
}

impl LightsStatus {
    /// Encode into the 1-byte wire value (`headlights_enabled << 1 | enabled`).
    #[inline]
    #[must_use]
    pub const fn encode(self) -> u8 {
        flag_if(self.enabled, 1) | flag_if(self.headlights_enabled, 2)
    }

    /// Encode as a 3-byte `COMM_CUSTOM_APP_DATA` payload (`[101, 20, value]`).
    #[inline]
    #[must_use]
    pub const fn encode_app_data(self) -> [u8; LIGHTS_STATUS_APP_DATA_LEN] {
        [PACKAGE_ID, Command::LightsControl.id(), self.encode()]
    }

    /// Encode as a `COMM_CUSTOM_APP_DATA` payload into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] if `out.len() < 3` without modifying `out`.
    pub fn encode_app_data_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        check_capacity(LIGHTS_STATUS_APP_DATA_LEN, out.len())?;
        let mut w = BeWriter::new(out);
        let _ = w.write_bytes(&self.encode_app_data());
        Ok(w.written())
    }

    /// Encode as a sealed short VESC frame (`[0x02, 4, 36, 101, 20, value, crc(2), 0x03]`).
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] if `out.len() < 9` without modifying `out`.
    pub fn encode_frame_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        let app_data_len = 1 + LIGHTS_STATUS_APP_DATA_LEN;
        let required = app_data_len + SHORT_FRAME_OVERHEAD;
        check_capacity(required, out.len())?;
        let Some(payload) = out.get_mut(2..2 + app_data_len) else {
            return Err(EncodeError::BufferTooSmall {
                required,
                available: out.len(),
            });
        };
        let mut w = BeWriter::new(payload);
        let _ = w.write_u8(COMM_CUSTOM_APP_DATA);
        let _ = w.write_bytes(&self.encode_app_data());
        seal_frame_with_app_data(out, app_data_len)
    }

    /// Decode the 1-byte body following `[101, 20]` (`lights_control_response`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Length`] when empty or [`DecodeError::InvalidFlags`]
    /// if unknown upper bits are set.
    #[inline]
    pub fn decode_body(after_cmd: &[u8]) -> Result<Self, DecodeError> {
        let Some(&raw) = after_cmd.first() else {
            return Err(DecodeError::Length);
        };
        if raw & !0b11 != 0 {
            return Err(DecodeError::InvalidFlags);
        }
        Ok(Self {
            enabled: raw & (1 << 0) != 0,
            headlights_enabled: raw & (1 << 1) != 0,
        })
    }

    /// Alias for [`Self::decode_body`].
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Length`] or [`DecodeError::InvalidFlags`].
    #[inline]
    pub fn decode(after_cmd: &[u8]) -> Result<Self, DecodeError> {
        Self::decode_body(after_cmd)
    }

    /// Decode from a `COMM_CUSTOM_APP_DATA` payload (`[101, 20, value]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`] or [`DecodeError::InvalidFlags`].
    #[inline]
    pub fn decode_app_data(payload: &[u8]) -> Result<Self, DecodeError> {
        let [value] =
            parse_fixed_app_data_request::<1>(payload, PACKAGE_ID, Command::LightsControl.id())
                .map_err(|err| match err {
                    vesc_protocol::app_data::FixedAppDataRequestError::Length { .. } => {
                        DecodeError::Length
                    }
                    vesc_protocol::app_data::FixedAppDataRequestError::PackageId { .. }
                    | vesc_protocol::app_data::FixedAppDataRequestError::Command { .. } => {
                        DecodeError::Header
                    }
                })?;
        Self::decode_body(&[*value])
    }

    /// Decode from a full VESC payload (`[36, 101, 20, value]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`], [`DecodeError::Length`], or [`DecodeError::InvalidFlags`].
    #[inline]
    pub fn decode_vesc_payload(payload: &[u8]) -> Result<Self, DecodeError> {
        let [COMM_CUSTOM_APP_DATA, app_data @ ..] = payload else {
            return Err(DecodeError::Header);
        };
        Self::decode_app_data(app_data)
    }
}

/// Request payload for `COMMAND_LIGHTS_CONTROL` (`20`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LightsControlRequest {
    /// Mask of fields to update.
    pub mask: LightsControlMask,
    /// Desired status values for masked bits.
    pub status: LightsStatus,
}

impl LightsControlRequest {
    /// Encode as a 7-byte `COMM_CUSTOM_APP_DATA` payload (`[101, 20, mask(4 BE), value]`).
    #[inline]
    #[must_use]
    pub const fn encode_app_data(self) -> [u8; LIGHTS_CONTROL_APP_DATA_LEN] {
        let [m0, m1, m2, m3] = self.mask.bits().to_be_bytes();
        [
            PACKAGE_ID,
            Command::LightsControl.id(),
            m0,
            m1,
            m2,
            m3,
            self.status.encode(),
        ]
    }

    /// Encode as a `COMM_CUSTOM_APP_DATA` payload into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] if `out.len() < 7` without modifying `out`.
    pub fn encode_app_data_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        check_capacity(LIGHTS_CONTROL_APP_DATA_LEN, out.len())?;
        let mut w = BeWriter::new(out);
        let _ = w.write_bytes(&self.encode_app_data());
        Ok(w.written())
    }

    /// Encode as a sealed short VESC frame (`[0x02, 8, 36, 101, 20, mask(4 BE), value, crc(2), 0x03]`).
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] if `out.len() < 13` without modifying `out`.
    pub fn encode_frame_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        let app_data_len = 1 + LIGHTS_CONTROL_APP_DATA_LEN;
        let required = app_data_len + SHORT_FRAME_OVERHEAD;
        check_capacity(required, out.len())?;
        let Some(payload) = out.get_mut(2..2 + app_data_len) else {
            return Err(EncodeError::BufferTooSmall {
                required,
                available: out.len(),
            });
        };
        let mut w = BeWriter::new(payload);
        let _ = w.write_u8(COMM_CUSTOM_APP_DATA);
        let _ = w.write_bytes(&self.encode_app_data());
        seal_frame_with_app_data(out, app_data_len)
    }

    /// Decode the 5-byte body following `[101, 20]` (`[mask(4 BE), value]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Length`] when length is not 5 bytes or [`DecodeError::InvalidFlags`]
    /// if unknown mask or status bits are set.
    #[inline]
    pub fn decode_body(after_cmd: &[u8]) -> Result<Self, DecodeError> {
        if after_cmd.len() != 5 {
            return Err(DecodeError::Length);
        }
        let mut r = BeReader::new(after_cmd);
        let raw_mask = r.read_u32().map_err(|_| DecodeError::Length)?;
        let raw_status = r.read_u8().map_err(|_| DecodeError::Length)?;
        let mask = LightsControlMask::from_bits(raw_mask).ok_or(DecodeError::InvalidFlags)?;
        let status = LightsStatus::decode_body(&[raw_status])?;
        Ok(Self { mask, status })
    }

    /// Decode from a `COMM_CUSTOM_APP_DATA` payload (`[101, 20, mask(4 BE), value]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`], [`DecodeError::Length`], or [`DecodeError::InvalidFlags`].
    #[inline]
    pub fn decode_app_data(payload: &[u8]) -> Result<Self, DecodeError> {
        let body = decode_app_data_header(payload, Command::LightsControl)?;
        Self::decode_body(body)
    }

    /// Decode from a full VESC payload (`[36, 101, 20, mask(4 BE), value]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`], [`DecodeError::Length`], or [`DecodeError::InvalidFlags`].
    #[inline]
    pub fn decode_vesc_payload(payload: &[u8]) -> Result<Self, DecodeError> {
        let body = decode_vesc_payload_header(payload, Command::LightsControl)?;
        Self::decode_body(body)
    }
}

/// Commands accepted by `COMMAND_ALERTS_CONTROL` (`36`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AlertsControl {
    /// Clear a persistent fatal error (`[101, 36, 1]`).
    ClearFatalError,
}

impl AlertsControl {
    /// Encode as a 3-byte `COMM_CUSTOM_APP_DATA` payload (`[101, 36, opcode]`).
    #[inline]
    #[must_use]
    pub const fn encode_app_data(self) -> [u8; ALERTS_CONTROL_APP_DATA_LEN] {
        let opcode = match self {
            Self::ClearFatalError => ALERTS_CONTROL_CLEAR_FATAL,
        };
        [PACKAGE_ID, Command::AlertsControl.id(), opcode]
    }

    /// Encode as a `COMM_CUSTOM_APP_DATA` payload into `out`.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] if `out.len() < 3` without modifying `out`.
    pub fn encode_app_data_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        check_capacity(ALERTS_CONTROL_APP_DATA_LEN, out.len())?;
        let mut w = BeWriter::new(out);
        let _ = w.write_bytes(&self.encode_app_data());
        Ok(w.written())
    }

    /// Encode as a sealed short VESC frame (`[0x02, 4, 36, 101, 36, opcode, crc(2), 0x03]`).
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] if `out.len() < 9` without modifying `out`.
    pub fn encode_frame_into(self, out: &mut [u8]) -> Result<usize, EncodeError> {
        let app_data_len = 1 + ALERTS_CONTROL_APP_DATA_LEN;
        let required = app_data_len + SHORT_FRAME_OVERHEAD;
        check_capacity(required, out.len())?;
        let Some(payload) = out.get_mut(2..2 + app_data_len) else {
            return Err(EncodeError::BufferTooSmall {
                required,
                available: out.len(),
            });
        };
        let mut w = BeWriter::new(payload);
        let _ = w.write_u8(COMM_CUSTOM_APP_DATA);
        let _ = w.write_bytes(&self.encode_app_data());
        seal_frame_with_app_data(out, app_data_len)
    }

    /// Decode the 1-byte body following `[101, 36]` (`[opcode]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Length`] if length is not 1 or [`DecodeError::UnsupportedVersion`]
    /// if the opcode is unknown.
    #[inline]
    pub fn decode_body(after_cmd: &[u8]) -> Result<Self, DecodeError> {
        let [opcode] = after_cmd else {
            return Err(DecodeError::Length);
        };
        match *opcode {
            ALERTS_CONTROL_CLEAR_FATAL => Ok(Self::ClearFatalError),
            _ => Err(DecodeError::UnsupportedVersion),
        }
    }

    /// Decode from a `COMM_CUSTOM_APP_DATA` payload (`[101, 36, opcode]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`], [`DecodeError::Length`], or
    /// [`DecodeError::UnsupportedVersion`].
    #[inline]
    pub fn decode_app_data(payload: &[u8]) -> Result<Self, DecodeError> {
        let body = decode_app_data_header(payload, Command::AlertsControl)?;
        Self::decode_body(body)
    }

    /// Decode from a full VESC payload (`[36, 101, 36, opcode]`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Header`], [`DecodeError::Length`], or
    /// [`DecodeError::UnsupportedVersion`].
    #[inline]
    pub fn decode_vesc_payload(payload: &[u8]) -> Result<Self, DecodeError> {
        let body = decode_vesc_payload_header(payload, Command::AlertsControl)?;
        Self::decode_body(body)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lights_and_alerts_control_round_trip() {
        let status = LightsStatus {
            enabled: true,
            headlights_enabled: true,
        };
        assert_eq!(status.encode(), 0b11);
        assert_eq!(LightsStatus::decode(&[0b11]), Ok(status));
        assert_eq!(
            LightsStatus::decode(&[0b100]),
            Err(DecodeError::InvalidFlags)
        );
        let mut s_frame = [0u8; 9];
        assert_eq!(status.encode_frame_into(&mut s_frame), Ok(9));
        let payload = vesc_protocol::parse_short_frame(&s_frame).expect("valid frame");
        assert_eq!(LightsStatus::decode_vesc_payload(payload), Ok(status));

        let req = LightsControlRequest {
            mask: LightsControlMask::ENABLED | LightsControlMask::HEADLIGHTS_ENABLED,
            status,
        };
        let app = req.encode_app_data();
        assert_eq!(app, [101, 20, 0, 0, 0, 3, 3]);
        assert_eq!(LightsControlRequest::decode_app_data(&app), Ok(req));
        assert_eq!(
            LightsControlRequest::decode_body(&[0, 0, 0, 4, 0]),
            Err(DecodeError::InvalidFlags)
        );
        assert_eq!(
            LightsControlRequest::decode_body(&[0, 0, 0, 3]),
            Err(DecodeError::Length)
        );
        let mut r_frame = [0u8; 13];
        assert_eq!(req.encode_frame_into(&mut r_frame), Ok(13));
        let r_payload = vesc_protocol::parse_short_frame(&r_frame).expect("valid frame");
        assert_eq!(
            LightsControlRequest::decode_vesc_payload(r_payload),
            Ok(req)
        );

        let alert = AlertsControl::ClearFatalError;
        let a_app = alert.encode_app_data();
        assert_eq!(a_app, [101, 36, 1]);
        assert_eq!(AlertsControl::decode_app_data(&a_app), Ok(alert));
        assert_eq!(
            AlertsControl::decode_body(&[2]),
            Err(DecodeError::UnsupportedVersion)
        );
        assert_eq!(
            AlertsControl::decode_body(&[1, 0]),
            Err(DecodeError::Length)
        );
        let mut a_frame = [0u8; 9];
        assert_eq!(alert.encode_frame_into(&mut a_frame), Ok(9));
        let a_payload = vesc_protocol::parse_short_frame(&a_frame).expect("valid frame");
        assert_eq!(AlertsControl::decode_vesc_payload(a_payload), Ok(alert));

        let mut tiny = [0xaa; 2];
        assert_eq!(
            alert.encode_app_data_into(&mut tiny),
            Err(EncodeError::BufferTooSmall {
                required: 3,
                available: 2
            })
        );
        assert_eq!(tiny, [0xaa; 2]);
    }
}
