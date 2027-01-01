//! External LCM protocol state and packet handling.
//!
//! The wire shapes mirror Float Out Boy v1.2.1 `src/lcm.c` and the lights
//! command in `src/main.c`. This module owns only the external protocol seam;
//! internal LED DMA rendering remains a separate runtime slice.

use super::FloatOutBoyPackageState;
use super::FloatOutBoyShared;
#[cfg(test)]
use crate::leds::FloatOutBoyLedMode;
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand, FloatOutBoyMode,
    FloatOutBoyRunState,
};
use vescpkg_rs::{AppDataReply, FirmwareMotorTelemetry};

use refloat_protocol::{
    LCM_POLL_APP_HEADER, LcmDeviceInfo, LcmGetBattery, LcmPollTelemetry, LightsStatus,
    MAX_LCM_NAME_LENGTH, MAX_LCM_PAYLOAD_LENGTH,
};
use vesc_protocol::buffer::saturating_round_f32_to_i16;

const LCM_EXTERNAL_LEDS_FLAG: u8 = 1 << 0; // overall bit 24
const LCM_LIGHTS_OFF_LIFTED_FLAG: u8 = 1 << 1; // overall bit 25
const LCM_PENDING: u8 = 1 << 2;

/// A configured brightness update. Main replaces this whole word on refresh.
/// `AppData` consumes it once, so a live override survives ordinary polling.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) struct LcmSyncSnapshot {
    pub(in crate::package) riding_brightness: u8,
    pub(in crate::package) idle_brightness: u8,
    pub(in crate::package) status_brightness: u8,
    pub(in crate::package) external_leds_enabled: bool,
    pub(in crate::package) lights_off_when_lifted: bool,
    pub(in crate::package) pending: bool,
}

impl LcmSyncSnapshot {
    #[inline]
    #[must_use]
    pub(in crate::package) const fn flags(self) -> u8 {
        let mut flags = if self.pending { LCM_PENDING } else { 0 };
        if self.external_leds_enabled {
            flags |= LCM_EXTERNAL_LEDS_FLAG;
        }
        if self.lights_off_when_lifted {
            flags |= LCM_LIGHTS_OFF_LIFTED_FLAG;
        }
        flags
    }

    pub(in crate::package) const fn pack(self) -> u32 {
        u32::from_le_bytes([
            self.riding_brightness,
            self.idle_brightness,
            self.status_brightness,
            self.flags(),
        ])
    }

    /// Unpack a snapshot from a single `u32`.
    #[inline]
    #[must_use]
    pub(in crate::package) const fn unpack(bits: u32) -> Self {
        let [riding_brightness, idle_brightness, status_brightness, flags] = bits.to_le_bytes();
        Self {
            riding_brightness,
            idle_brightness,
            status_brightness,
            external_leds_enabled: flags & LCM_EXTERNAL_LEDS_FLAG != 0,
            lights_off_when_lifted: flags & LCM_LIGHTS_OFF_LIFTED_FLAG != 0,
            pending: flags & LCM_PENDING != 0,
        }
    }
}

impl vescpkg_rs::PackU32 for LcmSyncSnapshot {
    fn pack_u32(self) -> u32 {
        self.pack()
    }

    fn unpack_u32(bits: u32) -> Self {
        Self::unpack(bits)
    }
}

fn brightness_from_ratio_clamped(ratio: f32) -> u8 {
    crate::protocol::saturating_trunc_f32_to_u8((ratio * 100.0).clamp(0.0, 100.0)).min(100)
}

fn copy_prefix(dst: &mut [u8], src: &[u8]) -> usize {
    // The ARM build retains a panic path for variable-length copy_from_slice.
    for (slot, &byte) in dst.iter_mut().zip(src) {
        *slot = byte;
    }
    dst.len().min(src.len())
}

pub(super) fn configured_brightness(
    config: &crate::config::FloatOutBoyConfig,
    status: crate::leds::FloatOutBoyLedRuntimeStatus,
) -> [u8; 3] {
    if !status.enabled {
        return [0; 3];
    }

    let front = config.front_brightness();
    let (active, status) = if status.headlights_enabled {
        (
            config.headlights_brightness(),
            config.status_brightness_on(),
        )
    } else {
        (front, config.status_brightness_off())
    };
    [active, front, status].map(|ratio| brightness_from_ratio_clamped(ratio.as_ratio()))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) struct LcmState {
    /// None disables the external controller. Otherwise keep its lift policy.
    lights_off_when_lifted: Option<bool>,
    brightness: [u8; 3],
    name: vescpkg_rs::InlineBytes<{ MAX_LCM_NAME_LENGTH - 1 }>,
    payload: vescpkg_rs::InlineBytes<MAX_LCM_PAYLOAD_LENGTH>,
}

impl Default for LcmState {
    fn default() -> Self {
        Self::new()
    }
}

impl LcmState {
    pub(in crate::package) fn init_in_place()
    -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_zeroed_in_place!(Self {
            zeroed {
                brightness: vescpkg_rs::pin_init::zeroed(),
                name: vescpkg_rs::pin_init::zeroed(),
                payload: vescpkg_rs::pin_init::zeroed(),
            },
            lights_off_when_lifted: None,
        })
    }

    // Keep the buffer initialization in its own frame so the loader's direct
    // `package_lib_init` frame stays below the 1,024-byte stack budget.
    #[inline(never)]
    pub(in crate::package) fn new() -> Self {
        Self {
            lights_off_when_lifted: None,
            brightness: [0; 3],
            name: vescpkg_rs::InlineBytes::EMPTY,
            payload: vescpkg_rs::InlineBytes::EMPTY,
        }
    }

    pub(in crate::package) fn sync(&mut self, sync: LcmSyncSnapshot) -> Option<EnabledLcm<'_>> {
        if sync.pending {
            self.lights_off_when_lifted = sync
                .external_leds_enabled
                .then_some(sync.lights_off_when_lifted);
        }
        let lights_off_when_lifted = self.lights_off_when_lifted?;
        if sync.pending {
            self.brightness = [
                sync.riding_brightness,
                sync.idle_brightness,
                sync.status_brightness,
            ]
            .map(|value| value.min(100));
        }
        Some(EnabledLcm {
            state: self,
            lights_off_when_lifted,
        })
    }

    fn poll_request(&mut self, payload: &[u8]) {
        if !payload.is_empty() {
            self.name
                .set_prefix(LcmDeviceInfo::decode(payload).name_bytes);
        }
    }
}

/// Borrowed access to operations that are valid while external LCM LEDs are enabled.
pub(in crate::package) struct EnabledLcm<'a> {
    state: &'a mut LcmState,
    lights_off_when_lifted: bool,
}

impl EnabledLcm<'_> {
    pub(in crate::package) const fn lights_off_when_lifted(&self) -> bool {
        self.lights_off_when_lifted
    }

    pub(in crate::package) fn encode_poll_reply(
        &mut self,
        ride: &crate::package::RideData,
        payload: &[u8],
        telemetry: FirmwareMotorTelemetry,
        reply: &mut AppDataReply<'_>,
    ) -> bool {
        self.state.poll_request(payload);

        let ride_state = ride.ride_state();
        let mut state = ride_state.float_state_compat() & 0x0f;
        state |= ride.footpad().state().id() << 4;
        if ride_state.mode() == FloatOutBoyMode::Handtest {
            state |= 0x80;
        }
        let duty_or_pitch = if ride_state.run_state() == FloatOutBoyRunState::Running {
            brightness_from_ratio_clamped(ride.duty_cycle().magnitude().as_ratio())
        } else if self.lights_off_when_lifted {
            crate::protocol::saturating_trunc_f32_to_u8(ride.pitch().as_degrees().abs())
        } else {
            0
        };

        let (_, fault) = telemetry.firmware_fault().active_and_wire_code();
        let header = LcmPollTelemetry {
            flags: state,
            fault: fault.wire_code(),
            level: duty_or_pitch,
            erpm: saturating_round_f32_to_i16(
                telemetry
                    .electrical_speed()
                    .rpm()
                    .as_revolutions_per_minute(),
            ),
            input_amps: saturating_round_f32_to_i16(
                telemetry.battery_current_unfiltered().current().as_amps(),
            ),
            decivolts: saturating_round_f32_to_i16(
                telemetry.input_voltage().voltage().as_volts() * 10.0,
            ),
        };
        let relay = self.state.payload.as_slice();
        let header_len = LcmPollTelemetry::WITH_BRIGHTNESS_LEN;
        let total_len = header_len.saturating_add(relay.len());
        let written = reply
            .write_with_scratch(|scratch| {
                let dst = scratch
                    .get_mut(..total_len)
                    .ok_or(vescpkg_rs::AppDataReplyError::PayloadTooLarge)?;
                let (dst_header, dst_relay) = dst
                    .split_at_mut_checked(header_len)
                    .ok_or(vescpkg_rs::AppDataReplyError::SliceOutOfBounds)?;
                let [erpm_hi, erpm_lo] = header.erpm.to_be_bytes();
                let [amps_hi, amps_lo] = header.input_amps.to_be_bytes();
                let [volts_hi, volts_lo] = header.decivolts.to_be_bytes();
                dst_header.copy_from_slice(&[
                    LCM_POLL_APP_HEADER[0],
                    LCM_POLL_APP_HEADER[1],
                    header.flags,
                    header.fault,
                    header.level,
                    erpm_hi,
                    erpm_lo,
                    amps_hi,
                    amps_lo,
                    volts_hi,
                    volts_lo,
                    self.state.brightness[0],
                    self.state.brightness[1],
                    self.state.brightness[2],
                ]);
                let _ = copy_prefix(dst_relay, relay);
                Ok(total_len)
            })
            .is_ok();
        self.state.payload.clear();
        written
    }

    pub(in crate::package) fn apply_light_control(&mut self, payload: &[u8]) {
        let [b0, b1, b2, extra @ ..] = payload else {
            return;
        };
        self.state.brightness = [*b0, *b1, *b2].map(|value| value.min(100));
        self.state.payload.set_prefix(extra);
    }
}

pub(in crate::package) fn encode_disabled_poll_reply(reply: &mut AppDataReply<'_>) -> bool {
    reply.write_bytes(&LCM_POLL_APP_HEADER).is_ok()
}

pub(in crate::package) fn encode_light_info_reply(
    enabled: Option<&EnabledLcm<'_>>,
    reply: &mut AppDataReply<'_>,
) -> bool {
    let cmd = FloatOutBoyAppDataCommand::LcmLightInfo.id();
    let Some(lcm) = enabled else {
        return reply
            .write_bytes(&[FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, cmd, 0])
            .is_ok();
    };
    let [b0, b1, b2] = lcm.state.brightness;
    reply
        .write_bytes(&[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            cmd,
            3,
            b0,
            b1,
            b2,
            0,
            0,
            0,
            0,
            0,
            0,
        ])
        .is_ok()
}

pub(in crate::package) fn encode_device_info_reply(
    enabled: Option<&EnabledLcm<'_>>,
    reply: &mut AppDataReply<'_>,
) -> bool {
    let header = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::LcmDeviceInfo.id(),
    ];
    let Some(lcm) = enabled else {
        return reply.write_bytes(&header).is_ok();
    };
    let name = lcm.state.name.as_slice();
    reply
        .write_with_scratch(|scratch| {
            let len = name.len().saturating_add(3);
            let Some([id, cmd, body @ .., nul]) = scratch.get_mut(..len) else {
                return Err(vescpkg_rs::AppDataReplyError::PayloadTooLarge);
            };
            [*id, *cmd] = header;
            copy_prefix(body, name);
            *nul = 0;
            Ok(len)
        })
        .is_ok()
}

pub(in crate::package) fn battery(
    shared: &FloatOutBoyShared,
    telemetry: FirmwareMotorTelemetry,
    reply: &mut AppDataReply<'_>,
) -> bool {
    let message = if shared.runtime_flags().external_leds_enabled() {
        LcmGetBattery::Active(telemetry.battery_level().as_fraction())
    } else {
        LcmGetBattery::Disabled
    };
    let mut bytes = [0u8; 6];
    let Ok(len) = message.encode_app_data(&mut bytes) else {
        return false;
    };
    reply.write_bytes(bytes.get(..len).unwrap_or(&[])).is_ok()
}

pub(in crate::package) fn encode_lights_control_response(
    enabled: bool,
    headlights_enabled: bool,
) -> [u8; 3] {
    LightsStatus {
        enabled,
        headlights_enabled,
    }
    .encode_app_data()
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn external_leds_enabled(&self) -> bool {
        self.config.hardware_led_mode().uses_external_leds()
    }

    pub(in crate::package) fn lcm_sync_snapshot(&self) -> LcmSyncSnapshot {
        let [riding_brightness, idle_brightness, status_brightness] =
            if self.external_leds_enabled() {
                configured_brightness(&self.config, self.led_runtime_status())
            } else {
                [0; 3]
            };
        LcmSyncSnapshot {
            riding_brightness,
            idle_brightness,
            status_brightness,
            external_leds_enabled: self.external_leds_enabled(),
            lights_off_when_lifted: self.config.lights_off_when_lifted(),
            pending: true,
        }
    }

    pub(in crate::package) fn apply_lights_control_command(
        &mut self,
        mask: u8,
        value: u8,
        seq: u8,
    ) -> crate::leds::FloatOutBoyLedRuntimeStatus {
        if mask != 0 {
            self.set_led_runtime_overrides(
                (mask & 1 != 0).then_some(value & 1 != 0),
                (mask & 2 != 0).then_some(value & 2 != 0),
            );
        }
        self.lights_cmd_ack = seq & 0x3f;
        self.led_runtime_status()
    }

    #[cfg(test)]
    pub(in crate::package) fn set_lcm_hardware_mode_for_test(&mut self, mode: FloatOutBoyLedMode) {
        self.config.edit_via_wire(|editor| {
            let _ = editor.set(
                crate::config::FloatOutBoyConfigImage::HARDWARE_LED_MODE_FIELD,
                vescpkg_rs::WireByte::new(mode.id()),
            );
        });
        // Mode-only fixtures have no configured brightness until the first refresh.
        self.pending_lcm = Some(LcmSyncSnapshot {
            pending: true,
            external_leds_enabled: mode.uses_external_leds(),
            lights_off_when_lifted: self.config.lights_off_when_lifted(),
            ..LcmSyncSnapshot::default()
        });
    }
}

#[cfg(test)]
mod tests;
