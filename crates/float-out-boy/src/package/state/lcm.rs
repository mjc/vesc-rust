//! External LCM protocol state and packet handling.
//!
//! The wire shapes mirror Float Out Boy v1.2.1 `src/lcm.c` and the lights
//! command in `src/main.c`. This module owns only the external protocol seam;
//! internal LED DMA rendering remains a separate runtime slice.

use super::FloatOutBoyPackageState;
#[cfg(test)]
use crate::leds::FloatOutBoyLedMode;
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand, FloatOutBoyFootpadState,
    FloatOutBoyMode, FloatOutBoyPacket, FloatOutBoyRideState, FloatOutBoyRunState, degrees,
};
use vescpkg_rs::{Angle, AppDataReply, DutyCycle, MotorTelemetry, StatefulCallbackContext};

use refloat_protocol::{
    LCM_POLL_APP_HEADER, LcmBrightness, LcmDeviceInfo, LcmGetBattery, LcmLightInfo,
    LcmPollTelemetry, LightsStatus, MAX_LCM_NAME_LENGTH, MAX_LCM_PAYLOAD_LENGTH, Percent,
    encode_lcm_get_battery_app_data,
};
use vesc_protocol::buffer::saturating_round_f32_to_i16;

const POLL_RESPONSE_CAPACITY: usize =
    LcmPollTelemetry::WITH_BRIGHTNESS_LEN + MAX_LCM_PAYLOAD_LENGTH;

const fn percent_from_u8_clamped(percent: u8) -> Percent {
    match Percent::try_new(percent) {
        Some(value) => value,
        None => Percent::MAX,
    }
}

fn percent_from_ratio_clamped(ratio: f32) -> Percent {
    percent_from_u8_clamped(crate::protocol::saturating_trunc_f32_to_u8(
        (ratio * 100.0).clamp(0.0, 100.0),
    ))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) struct LcmPayload {
    bytes: [u8; MAX_LCM_PAYLOAD_LENGTH],
    size: usize,
}

impl LcmPayload {
    const EMPTY: Self = Self {
        bytes: [0; MAX_LCM_PAYLOAD_LENGTH],
        size: 0,
    };

    fn replace(&mut self, bytes: &[u8]) {
        self.size = copy_prefix(&mut self.bytes, bytes);
    }

    fn clear(&mut self) {
        self.size = 0;
    }

    fn as_slice(&self) -> &[u8] {
        self.bytes.get(..self.size).unwrap_or(&[])
    }
}

fn copy_prefix(dst: &mut [u8], src: &[u8]) -> usize {
    // The ARM build retains a panic path for variable-length copy_from_slice.
    for (slot, &byte) in dst.iter_mut().zip(src) {
        *slot = byte;
    }
    dst.len().min(src.len())
}

fn configured_brightness(
    config: &crate::config::FloatOutBoyConfigImage,
    status: crate::leds::FloatOutBoyLedRuntimeStatus,
) -> [Percent; 3] {
    if !status.enabled {
        return [Percent::MIN; 3];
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
    [active, front, status].map(|ratio| percent_from_ratio_clamped(ratio.as_ratio()))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct LcmState {
    brightness: [Percent; 3],
    name: [u8; MAX_LCM_NAME_LENGTH],
    payload: LcmPayload,
}

impl Default for LcmState {
    fn default() -> Self {
        Self::new()
    }
}

impl LcmState {
    // Keep the buffer initialization in its own frame so the loader's direct
    // `package_lib_init` frame stays below the 1,024-byte stack budget.
    #[inline(never)]
    pub(super) fn new() -> Self {
        Self {
            brightness: [Percent::MIN; 3],
            name: [0; MAX_LCM_NAME_LENGTH],
            payload: LcmPayload::EMPTY,
        }
    }

    pub(super) fn configure(
        &mut self,
        config: &crate::config::FloatOutBoyConfigImage,
        status: crate::leds::FloatOutBoyLedRuntimeStatus,
    ) {
        if config.hardware_led_mode().uses_external_leds() {
            self.brightness = configured_brightness(config, status);
        }
    }

    fn poll_request(&mut self, payload: &[u8]) {
        if payload.is_empty() {
            return;
        }

        self.name.fill(0);
        let payload = LcmDeviceInfo::decode(payload).name_bytes;
        if let Some(dst) = self.name.get_mut(..MAX_LCM_NAME_LENGTH - 1) {
            let _ = copy_prefix(dst, payload);
        }
    }

    fn light_control(&mut self, payload: &[u8]) {
        let [b0, b1, b2, extra @ ..] = payload else {
            return;
        };

        self.brightness = [*b0, *b1, *b2].map(percent_from_u8_clamped);
        self.payload.replace(extra);
    }
}

#[derive(Clone, Copy)]
pub(in crate::package) enum LcmPollSnapshot {
    Disabled,
    Enabled {
        lights_off_when_lifted: bool,
        brightness: [Percent; 3],
        payload: LcmPayload,
        ride_state: FloatOutBoyRideState,
        footpad_state: FloatOutBoyFootpadState,
        duty_cycle: DutyCycle,
        pitch: Angle,
    },
}

impl LcmPollSnapshot {
    pub(in crate::package) fn encode(
        self,
        telemetry: &impl MotorTelemetry,
    ) -> FloatOutBoyPacket<POLL_RESPONSE_CAPACITY> {
        let mut packet = FloatOutBoyPacket::new();
        let Self::Enabled {
            lights_off_when_lifted,
            brightness,
            payload,
            ride_state,
            footpad_state,
            duty_cycle,
            pitch,
        } = self
        else {
            packet.extend(&LCM_POLL_APP_HEADER);
            return packet;
        };

        let mut state = ride_state.float_state_compat() & 0x0f;
        state |= footpad_state.id() << 4;
        match ride_state.mode() {
            FloatOutBoyMode::Handtest => state |= 0x80,
            FloatOutBoyMode::Normal | FloatOutBoyMode::Flywheel => {}
        }
        let duty_or_pitch = if ride_state.run_state() == FloatOutBoyRunState::Running {
            crate::protocol::saturating_trunc_f32_to_u8(
                (duty_cycle.magnitude().as_ratio() * 100.0).clamp(0.0, 100.0),
            )
        } else if lights_off_when_lifted {
            crate::protocol::saturating_trunc_f32_to_u8(degrees(pitch).abs())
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
        packet.extend(&header.with_brightness(brightness.map(Percent::get)));
        packet.extend(payload.as_slice());
        packet
    }
}

// Keep response buffers off the common app-data dispatch frame.
#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn light_info(
    context: &mut StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    reply: &mut AppDataReply<'_>,
) -> bool {
    let info = context.with_state(|state| {
        if state.external_leds_enabled() {
            let [riding, idle, status] = state.lcm.brightness;
            LcmLightInfo::External {
                brightness: LcmBrightness::new(riding, idle, status),
            }
        } else {
            LcmLightInfo::Disabled
        }
    });
    let mut bytes = [0u8; 12];
    let Ok(encoded_len) = info.encode_app_data_into(&mut bytes) else {
        return false;
    };
    let len = match info {
        LcmLightInfo::Disabled => encoded_len,
        LcmLightInfo::External { .. } => bytes.len(),
    };
    reply.write(bytes.get(..len).unwrap_or(&[])).is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn device_info(
    context: &mut StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    reply: &mut AppDataReply<'_>,
) -> bool {
    let name = context.with_state(|state| state.external_leds_enabled().then_some(state.lcm.name));
    let mut packet =
        lcm_packet::<{ MAX_LCM_NAME_LENGTH + 2 }>(FloatOutBoyAppDataCommand::LcmDeviceInfo);
    if let Some(name) = name {
        let info = LcmDeviceInfo::decode(&name);
        let name_len = info.name_bytes.len().min(MAX_LCM_NAME_LENGTH - 1);
        packet.extend(info.name_bytes.get(..name_len).unwrap_or(&[]));
        packet.push(0);
    }
    reply.write(packet.as_bytes()).is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn battery(
    context: &mut StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    telemetry: &impl MotorTelemetry,
    reply: &mut AppDataReply<'_>,
) -> bool {
    let message = if context.with_state(FloatOutBoyPackageState::external_leds_enabled) {
        LcmGetBattery::Active(telemetry.battery_level().as_fraction())
    } else {
        LcmGetBattery::Disabled
    };
    let mut bytes = [0u8; 6];
    let Ok(len) = encode_lcm_get_battery_app_data(message, &mut bytes) else {
        return false;
    };
    reply.write(bytes.get(..len).unwrap_or(&[])).is_ok()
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

fn lcm_packet<const N: usize>(command: FloatOutBoyAppDataCommand) -> FloatOutBoyPacket<N> {
    let mut packet = FloatOutBoyPacket::new();
    packet.push(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID);
    packet.push(command.id());
    packet
}

impl FloatOutBoyPackageState {
    fn external_leds_enabled(&self) -> bool {
        self.serialized_config
            .hardware_led_mode()
            .uses_external_leds()
    }

    pub(in crate::package) fn take_lcm_poll_snapshot(&mut self, payload: &[u8]) -> LcmPollSnapshot {
        if !self.external_leds_enabled() {
            return LcmPollSnapshot::Disabled;
        }
        self.lcm.poll_request(payload);
        let snapshot = LcmPollSnapshot::Enabled {
            lights_off_when_lifted: self.serialized_config.lights_off_when_lifted(),
            brightness: self.lcm.brightness,
            payload: self.lcm.payload,
            ride_state: self.all_data_payloads.ride_state(),
            footpad_state: self.all_data_payloads.footpad().state(),
            duty_cycle: self.all_data_payloads.duty_cycle(),
            pitch: self.all_data_payloads.pitch(),
        };
        self.lcm.payload.clear();
        snapshot
    }

    pub(in crate::package) fn apply_lcm_light_control(&mut self, payload: &[u8]) {
        if self.external_leds_enabled() {
            self.lcm.light_control(payload);
        }
    }

    pub(in crate::package) fn apply_lights_control_command(
        &mut self,
        payload: &[u8],
    ) -> crate::leds::FloatOutBoyLedRuntimeStatus {
        if let [_, _, _, mask, value, ..] = payload
            && *mask != 0
        {
            self.set_led_runtime_overrides(
                (mask & 1 != 0).then_some(value & 1 != 0),
                (mask & 2 != 0).then_some(value & 2 != 0),
            );
        }
        self.led_runtime_status()
    }

    #[cfg(test)]
    pub(in crate::package) fn set_lcm_hardware_mode_for_test(&mut self, mode: FloatOutBoyLedMode) {
        let _ = self.serialized_config.editor().set(
            crate::config::FloatOutBoyConfigImage::HARDWARE_LED_MODE_FIELD,
            vescpkg_rs::WireByte::new(mode.id()),
        );
    }
}

#[cfg(test)]
mod tests;
