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
    LCM_POLL_APP_HEADER, LcmBrightness, LcmDeviceInfo, LcmGetBattery, LcmPollTelemetry,
    LightsStatus, MAX_LCM_NAME_LENGTH, MAX_LCM_PAYLOAD_LENGTH, Percent,
};
use vesc_protocol::buffer::saturating_round_f32_to_i16;

/// Main publishes the latest update in one word. A poll consumes it once,
/// so brightness set by a light-control packet survives subsequent polls.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum LcmUpdate {
    #[default]
    Unchanged,
    Disabled,
    Enabled(LcmSettings),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) struct LcmSettings {
    brightness: LcmBrightness,
    lights_off_when_lifted: bool,
}

// The high byte tags this private mailbox. Zero is the empty, boot-time
// value. Tags 2 and 3 carry brightness with the lift policy in the low bit.
impl vescpkg_rs::PackU32 for LcmUpdate {
    fn pack_u32(self) -> u32 {
        match self {
            Self::Unchanged => 0,
            Self::Disabled => u32::from_le_bytes([0, 0, 0, 1]),
            Self::Enabled(settings) => {
                let [riding, idle, status] = settings.brightness.as_array();
                u32::from_le_bytes([
                    riding,
                    idle,
                    status,
                    2 | u8::from(settings.lights_off_when_lifted),
                ])
            }
        }
    }

    fn unpack_u32(bits: u32) -> Self {
        match bits.to_le_bytes() {
            [_, _, _, 0] => Self::Unchanged,
            [riding, idle, status, tag @ (2 | 3)] => Self::Enabled(LcmSettings {
                brightness: clamped_brightness([riding, idle, status]),
                lights_off_when_lifted: tag == 3,
            }),
            _ => Self::Disabled,
        }
    }
}

fn clamped_brightness(raw: [u8; 3]) -> LcmBrightness {
    let [riding, idle, status] = raw.map(|value| Percent::try_new(value).unwrap_or(Percent::MAX));
    LcmBrightness::new(riding, idle, status)
}

fn brightness_from_ratio_clamped(ratio: f32) -> Percent {
    let raw = crate::protocol::saturating_trunc_f32_to_u8(ratio * 100.0);
    Percent::try_new(raw).unwrap_or(Percent::MAX)
}

fn copy_prefix(dst: &mut [u8], src: &[u8]) -> usize {
    // The ARM build retains a panic path for variable-length copy_from_slice.
    for (slot, &byte) in dst.iter_mut().zip(src) {
        *slot = byte;
    }
    dst.len().min(src.len())
}

fn configured_brightness(
    config: &crate::config::FloatOutBoyConfig,
    status: LightsStatus,
) -> LcmBrightness {
    if !status.enabled {
        return LcmBrightness::new(Percent::MIN, Percent::MIN, Percent::MIN);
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
    let [riding, idle, status] =
        [active, front, status].map(|ratio| brightness_from_ratio_clamped(ratio.as_ratio()));
    LcmBrightness::new(riding, idle, status)
}

type DeviceName = vescpkg_rs::InlineBytes<{ MAX_LCM_NAME_LENGTH - 1 }>;
type Relay = vescpkg_rs::InlineBytes<MAX_LCM_PAYLOAD_LENGTH>;

#[derive(Default)]
pub(in crate::package) struct LcmState {
    active: Option<LcmSettings>,
    name: DeviceName,
    payload: Relay,
}

impl LcmState {
    pub(in crate::package) fn init_in_place()
    -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_zeroed_in_place!(Self {
            zeroed {
                name: vescpkg_rs::pin_init::zeroed(),
                payload: vescpkg_rs::pin_init::zeroed(),
            },
            active: None,
        })
    }

    pub(in crate::package) fn sync(&mut self, update: LcmUpdate) -> Option<EnabledLcm<'_>> {
        match update {
            LcmUpdate::Unchanged => {}
            LcmUpdate::Disabled => self.active = None,
            LcmUpdate::Enabled(settings) => self.active = Some(settings),
        }
        Some(EnabledLcm {
            settings: self.active.as_mut()?,
            name: &mut self.name,
            payload: &mut self.payload,
        })
    }
}

/// Only enabled controllers can change brightness or consume relay bytes.
pub(in crate::package) struct EnabledLcm<'a> {
    settings: &'a mut LcmSettings,
    name: &'a mut DeviceName,
    payload: &'a mut Relay,
}

impl EnabledLcm<'_> {
    pub(in crate::package) fn poll_level(
        &self,
        ride: &crate::package::RideData,
        pitch: impl FnOnce() -> vescpkg_rs::Angle,
    ) -> u8 {
        if ride.ride_state().run_state() == FloatOutBoyRunState::Running {
            brightness_from_ratio_clamped(ride.duty_cycle().magnitude().as_ratio()).get()
        } else if self.settings.lights_off_when_lifted {
            crate::protocol::saturating_trunc_f32_to_u8(pitch().as_degrees().abs())
        } else {
            0
        }
    }

    pub(in crate::package) fn encode_poll_reply(
        &mut self,
        ride: &crate::package::RideData,
        duty_or_pitch: u8,
        payload: &[u8],
        telemetry: FirmwareMotorTelemetry,
        reply: &mut AppDataReply<'_>,
    ) -> bool {
        if !payload.is_empty() {
            self.name
                .set_prefix(LcmDeviceInfo::decode(payload).name_bytes);
        }

        let ride_state = ride.ride_state();
        let mut state = ride_state.float_state_compat() & 0x0f;
        state |= ride.footpad().state().id() << 4;
        if ride_state.mode() == FloatOutBoyMode::Handtest {
            state |= 0x80;
        }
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
        let header = header.with_brightness(self.settings.brightness.as_array());
        let relay = self.payload.as_slice();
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
                dst_header.copy_from_slice(&header);
                let _ = copy_prefix(dst_relay, relay);
                Ok(total_len)
            })
            .is_ok();
        self.payload.clear();
        written
    }

    pub(in crate::package) fn apply_light_control(&mut self, payload: &[u8]) {
        if let Some((&brightness, extra)) = payload.split_first_chunk() {
            self.settings.brightness = clamped_brightness(brightness);
            self.payload.set_prefix(extra);
        }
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
    let [b0, b1, b2] = lcm.settings.brightness.as_array();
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
    let name = lcm.name.as_slice();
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

impl FloatOutBoyPackageState {
    pub(in crate::package) fn external_leds_enabled(&self) -> bool {
        self.config.hardware_led_mode().uses_external_leds()
    }

    pub(in crate::package) fn lcm_update(&self) -> LcmUpdate {
        if self.external_leds_enabled() {
            LcmUpdate::Enabled(LcmSettings {
                brightness: configured_brightness(&self.config, self.led_runtime_status()),
                lights_off_when_lifted: self.config.lights_off_when_lifted(),
            })
        } else {
            LcmUpdate::Disabled
        }
    }

    pub(in crate::package) fn apply_lights_control_command(
        &mut self,
        update: super::LedRuntimeOverrides,
        seq: u8,
    ) {
        self.set_led_runtime_overrides(update);
        self.lights_cmd_ack = seq;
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
        self.pending_lcm = if mode.uses_external_leds() {
            LcmUpdate::Enabled(LcmSettings {
                brightness: clamped_brightness([0; 3]),
                lights_off_when_lifted: self.config.lights_off_when_lifted(),
            })
        } else {
            LcmUpdate::Disabled
        };
    }
}

#[cfg(test)]
mod tests;
