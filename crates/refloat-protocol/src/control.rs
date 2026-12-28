//! Refloat lights and alerts control codecs (`COMMAND_LIGHTS_CONTROL = 20` and
//! `COMMAND_ALERTS_CONTROL = 36` in `lukash/refloat` `src/main.c`).

use bitflags::bitflags;

use crate::{Command, DecodeError, PACKAGE_ID};

/// `COMMAND_ALERTS_CONTROL` opcode clearing a persistent fatal error (`1`).
pub const ALERTS_CONTROL_CLEAR_FATAL: u8 = 1;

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
        let mut raw = 0u8;
        if self.enabled {
            raw |= 1 << 0;
        }
        if self.headlights_enabled {
            raw |= 1 << 1;
        }
        raw
    }

    /// Decode the 1-byte body following `[101, 20]` (`lights_control_response`).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::Length`] when empty or [`DecodeError::InvalidFlags`]
    /// if unknown upper bits are set.
    #[inline]
    pub fn decode(after_cmd: &[u8]) -> Result<Self, DecodeError> {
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
    pub const fn encode_app_data(self) -> [u8; 7] {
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
    pub const fn encode_app_data(self) -> [u8; 3] {
        let opcode = match self {
            Self::ClearFatalError => ALERTS_CONTROL_CLEAR_FATAL,
        };
        [PACKAGE_ID, Command::AlertsControl.id(), opcode]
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

        let req = LightsControlRequest {
            mask: LightsControlMask::ENABLED | LightsControlMask::HEADLIGHTS_ENABLED,
            status,
        };
        assert_eq!(req.encode_app_data(), [101, 20, 0, 0, 0, 3, 3]);
        assert_eq!(
            AlertsControl::ClearFatalError.encode_app_data(),
            [101, 36, 1]
        );
    }
}
