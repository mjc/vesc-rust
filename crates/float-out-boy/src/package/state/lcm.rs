//! External LCM protocol state and packet handling.
//!
//! The wire shapes mirror Float Out Boy v1.2.1 `src/lcm.c` and the lights
//! command in `src/main.c`. This module owns only the external protocol seam;
//! internal LED DMA rendering remains a separate runtime slice.

use super::FloatOutBoyPackageState;
use crate::leds::FloatOutBoyLedMode;
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand, FloatOutBoyFootpadState,
    FloatOutBoyMode, FloatOutBoyPacket, FloatOutBoyRideState, FloatOutBoyRunState, degrees,
};
use vescpkg_rs::{Angle, DutyCycle, MotorTelemetry, VescMessage};

use refloat_protocol::{MAX_LCM_NAME_LENGTH, MAX_LCM_PAYLOAD_LENGTH};
const POLL_RESPONSE_CAPACITY: usize = LcmPollHeader::WIRE_LEN + MAX_LCM_PAYLOAD_LENGTH;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) struct Brightness(u8);

impl Brightness {
    const ZERO: Self = Self(0);

    const fn from_percent_clamped(percent: u8) -> Self {
        Self(if percent > 100 { 100 } else { percent })
    }

    fn from_ratio_clamped(ratio: f32) -> Self {
        Self::from_percent_clamped(crate::protocol::saturating_trunc_f32_to_u8(
            (ratio * 100.0).clamp(0.0, 100.0),
        ))
    }

    const fn as_percent(self) -> u8 {
        self.0
    }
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

#[derive(VescMessage)]
#[vesc_message(prefix = [
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::LcmPoll.id()
])]
struct LcmPollHeader {
    state: u8,
    firmware_fault: u8,
    duty_or_pitch: u8,
    #[vesc_message(scale = 1.0, wire = i16)]
    electrical_speed_rpm: f32,
    #[vesc_message(scale = 1.0, wire = i16)]
    battery_current_amps: f32,
    #[vesc_message(scale = 10.0, wire = i16)]
    input_voltage_volts: f32,
    brightness: [u8; 3],
}

fn nul_terminated_prefix(bytes: &[u8]) -> &[u8] {
    bytes
        .split_inclusive(|byte| *byte == 0)
        .next()
        .unwrap_or_default()
}

fn copy_prefix(dst: &mut [u8], src: &[u8]) -> usize {
    let copied = dst.len().min(src.len());
    if let (Some(dst), Some(src)) = (dst.get_mut(..copied), src.get(..copied)) {
        dst.copy_from_slice(src);
    }
    copied
}

fn configured_brightness(
    config: &crate::config::FloatOutBoyConfigImage,
    status: crate::leds::FloatOutBoyLedRuntimeStatus,
) -> [Brightness; 3] {
    if !status.enabled {
        return [Brightness::ZERO; 3];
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
    [active, front, status].map(|ratio| Brightness::from_ratio_clamped(ratio.as_ratio()))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct LcmState {
    hardware_mode: FloatOutBoyLedMode,
    brightness: [Brightness; 3],
    lights_off_when_lifted: bool,
    name: [u8; MAX_LCM_NAME_LENGTH],
    payload: LcmPayload,
}

impl Default for LcmState {
    fn default() -> Self {
        Self::new(
            crate::config::FloatOutBoyConfigImage::default_hardware_led_mode(),
            crate::config::FloatOutBoyConfigImage::default_lights_off_when_lifted(),
        )
    }
}

impl LcmState {
    // Keep the buffer initialization in its own frame so the loader's direct
    // `package_lib_init` frame stays below the 1,024-byte stack budget.
    #[inline(never)]
    pub(super) fn new(hardware_mode: FloatOutBoyLedMode, lights_off_when_lifted: bool) -> Self {
        Self {
            hardware_mode,
            brightness: [Brightness::ZERO; 3],
            lights_off_when_lifted,
            name: [0; MAX_LCM_NAME_LENGTH],
            payload: LcmPayload::EMPTY,
        }
    }

    pub(super) const fn set_hardware_mode(&mut self, hardware_mode: FloatOutBoyLedMode) {
        self.hardware_mode = hardware_mode;
    }

    #[cfg(test)]
    pub(super) const fn hardware_mode(self) -> FloatOutBoyLedMode {
        self.hardware_mode
    }

    pub(super) fn configure(
        &mut self,
        config: &crate::config::FloatOutBoyConfigImage,
        status: crate::leds::FloatOutBoyLedRuntimeStatus,
    ) {
        if !self.enabled() {
            return;
        }

        self.brightness = configured_brightness(config, status);
        self.lights_off_when_lifted = config.lights_off_when_lifted();
    }

    const fn enabled(&self) -> bool {
        self.hardware_mode.uses_external_leds()
    }

    fn poll_request(&mut self, payload: &[u8]) {
        if !self.enabled() || payload.is_empty() {
            return;
        }

        self.name.fill(0);
        let payload = nul_terminated_prefix(payload);
        if let Some(dst) = self.name.get_mut(..MAX_LCM_NAME_LENGTH - 1) {
            let _ = copy_prefix(dst, payload);
        }
    }

    fn light_control(&mut self, payload: &[u8]) {
        let [b0, b1, b2, extra @ ..] = payload else {
            return;
        };
        if !self.enabled() {
            return;
        }

        self.brightness = [*b0, *b1, *b2].map(Brightness::from_percent_clamped);
        self.payload.replace(extra);
    }
}

#[derive(Clone, Copy)]
pub(in crate::package) enum LcmPollSnapshot {
    Disabled,
    Enabled {
        lights_off_when_lifted: bool,
        brightness: [Brightness; 3],
        payload: LcmPayload,
        ride_state: FloatOutBoyRideState,
        footpad_state: FloatOutBoyFootpadState,
        duty_cycle: DutyCycle,
        pitch: Angle,
    },
}

#[derive(Clone, Copy)]
pub(in crate::package) enum LcmLightInfoSnapshot {
    Disabled,
    Enabled { brightness: [Brightness; 3] },
}

#[derive(Clone, Copy)]
pub(in crate::package) enum LcmDeviceInfoSnapshot {
    Disabled,
    Enabled { name: [u8; MAX_LCM_NAME_LENGTH] },
}

impl LcmPollSnapshot {
    pub(in crate::package) fn encode(
        self,
        telemetry: &impl MotorTelemetry,
    ) -> FloatOutBoyPacket<POLL_RESPONSE_CAPACITY> {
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
            return lcm_packet(FloatOutBoyAppDataCommand::LcmPoll);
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

        let mut packet = FloatOutBoyPacket::new();
        packet.extend(
            &LcmPollHeader {
                state,
                firmware_fault: telemetry
                    .firmware_fault()
                    .active_and_wire_code()
                    .1
                    .wire_code(),
                duty_or_pitch,
                electrical_speed_rpm: telemetry
                    .electrical_speed()
                    .rpm()
                    .as_revolutions_per_minute(),
                battery_current_amps: telemetry.battery_current_unfiltered().current().as_amps(),
                input_voltage_volts: telemetry.input_voltage().voltage().as_volts(),
                brightness: brightness.map(Brightness::as_percent),
            }
            .to_wire_bytes(),
        );
        packet.extend(payload.as_slice());
        packet
    }
}

impl LcmLightInfoSnapshot {
    pub(in crate::package) fn encode(self) -> FloatOutBoyPacket<12> {
        let mut packet = lcm_packet(FloatOutBoyAppDataCommand::LcmLightInfo);
        // Refloat `lcm_light_info_response` always appends 3 when enabled or 0 when disabled.
        // Refloat's Float-specific LED fields are intentionally not sent through this LCM interface.
        match self {
            Self::Disabled => packet.push(0),
            Self::Enabled { brightness } => {
                packet.push(3);
                packet.extend(&brightness.map(Brightness::as_percent));
                packet.extend(&[0; 6]);
            }
        }
        packet
    }
}

impl LcmDeviceInfoSnapshot {
    pub(in crate::package) fn encode(self) -> FloatOutBoyPacket<22> {
        let mut packet = lcm_packet(FloatOutBoyAppDataCommand::LcmDeviceInfo);
        match self {
            Self::Disabled => {}
            Self::Enabled { name } => packet.extend(nul_terminated_prefix(&name)),
        }
        packet
    }
}

pub(in crate::package) fn encode_lcm_battery_response(
    battery_level: Option<vescpkg_rs::BatteryLevel>,
) -> FloatOutBoyPacket<6> {
    let mut packet = lcm_packet(FloatOutBoyAppDataCommand::LcmGetBattery);
    if let Some(level) = battery_level {
        packet.push_float32_auto(level.as_fraction());
    }
    packet
}

pub(in crate::package) fn encode_lights_control_response(
    enabled: bool,
    headlights_enabled: bool,
) -> [u8; 3] {
    [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::LightsControl.id(),
        u8::from(enabled) | (u8::from(headlights_enabled) << 1),
    ]
}

fn lcm_packet<const N: usize>(command: FloatOutBoyAppDataCommand) -> FloatOutBoyPacket<N> {
    let mut packet = FloatOutBoyPacket::new();
    packet.push(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID);
    packet.push(command.id());
    packet
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn take_lcm_poll_snapshot(&mut self, payload: &[u8]) -> LcmPollSnapshot {
        self.lcm.poll_request(payload);
        if !self.lcm.enabled() {
            return LcmPollSnapshot::Disabled;
        }
        let snapshot = LcmPollSnapshot::Enabled {
            lights_off_when_lifted: self.lcm.lights_off_when_lifted,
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

    pub(in crate::package) const fn lcm_light_info_snapshot(&self) -> LcmLightInfoSnapshot {
        if self.lcm.enabled() {
            LcmLightInfoSnapshot::Enabled {
                brightness: self.lcm.brightness,
            }
        } else {
            LcmLightInfoSnapshot::Disabled
        }
    }

    pub(in crate::package) fn apply_lcm_light_control(&mut self, payload: &[u8]) {
        self.lcm.light_control(payload);
    }

    pub(in crate::package) const fn lcm_device_info_snapshot(&self) -> LcmDeviceInfoSnapshot {
        if self.lcm.enabled() {
            LcmDeviceInfoSnapshot::Enabled {
                name: self.lcm.name,
            }
        } else {
            LcmDeviceInfoSnapshot::Disabled
        }
    }

    pub(in crate::package) const fn lcm_enabled(&self) -> bool {
        self.lcm.enabled()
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
        self.lcm.set_hardware_mode(mode);
    }
}

#[cfg(test)]
mod tests;
