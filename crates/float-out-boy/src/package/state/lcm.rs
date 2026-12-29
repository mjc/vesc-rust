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
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand, FloatOutBoyFootpadState,
    FloatOutBoyMode, FloatOutBoyPacket, FloatOutBoyRideState, FloatOutBoyRunState, degrees,
};
use vescpkg_rs::{Angle, AppDataReply, DutyCycle, MotorTelemetry};

use core::sync::atomic::{AtomicU32, Ordering};
use refloat_protocol::{
    LCM_POLL_APP_HEADER, LcmBrightness, LcmDeviceInfo, LcmGetBattery, LcmLightInfo,
    LcmPollTelemetry, LightsStatus, MAX_LCM_NAME_LENGTH, MAX_LCM_PAYLOAD_LENGTH, Percent,
    encode_lcm_get_battery_app_data,
};
use vesc_protocol::buffer::saturating_round_f32_to_i16;

const LCM_EXTERNAL_LEDS_FLAG: u8 = 1 << 0; // overall bit 24
const LCM_LIGHTS_OFF_LIFTED_FLAG: u8 = 1 << 1; // overall bit 25
const LCM_CONFIG_GEN_SHIFT: u32 = 2; // overall bits 26..32
const LCM_CONFIG_GEN_MASK: u8 = 0x3f;

/// Snapshot of the single-word LCM synchronization state published from `Main`
/// to `AppData`.
///
/// Bit layout inside the packed `u32`:
/// - bits `0..8`: `riding_brightness` (`u8`)
/// - bits `8..16`: `idle_brightness` (`u8`)
/// - bits `16..24`: `status_brightness` (`u8`)
/// - bit `24`: `external_leds_enabled`
/// - bit `25`: `lights_off_when_lifted`
/// - bits `26..32`: 6-bit wrapping `config_generation` (`0..=63`) so `AppData`
///   can distinguish fresh configured brightness pushes from live
///   `LcmLightCtrl` overrides.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) struct LcmSyncSnapshot {
    pub(in crate::package) riding_brightness: u8,
    pub(in crate::package) idle_brightness: u8,
    pub(in crate::package) status_brightness: u8,
    pub(in crate::package) external_leds_enabled: bool,
    pub(in crate::package) lights_off_when_lifted: bool,
    pub(in crate::package) config_generation: u8,
}

impl LcmSyncSnapshot {
    /// Pack all fields into a single `u32` (bits `26..32` hold `config_generation & 0x3f`).
    #[inline]
    #[must_use]
    pub(in crate::package) const fn pack(self) -> u32 {
        let mut flags = (self.config_generation & LCM_CONFIG_GEN_MASK) << LCM_CONFIG_GEN_SHIFT;
        if self.external_leds_enabled {
            flags |= LCM_EXTERNAL_LEDS_FLAG;
        }
        if self.lights_off_when_lifted {
            flags |= LCM_LIGHTS_OFF_LIFTED_FLAG;
        }
        u32::from_le_bytes([
            self.riding_brightness,
            self.idle_brightness,
            self.status_brightness,
            flags,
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
            config_generation: flags >> LCM_CONFIG_GEN_SHIFT,
        }
    }

    /// Advance the 6-bit brightness config generation with wraparound (`0..=63`).
    #[inline]
    #[must_use]
    pub(in crate::package) const fn next_config_generation(current: u8) -> u8 {
        current.wrapping_add(1) & LCM_CONFIG_GEN_MASK
    }
}

/// Wait-free atomic cell holding a packed [`LcmSyncSnapshot`].
#[derive(Default)]
#[repr(transparent)]
pub(in crate::package) struct LcmSyncWord(AtomicU32);

impl LcmSyncWord {
    /// Create a zero-initialized LCM sync word.
    #[inline]
    #[must_use]
    pub(in crate::package) const fn new() -> Self {
        Self(AtomicU32::new(0))
    }

    /// Create an LCM sync word initialized with `snapshot`.
    #[cfg(test)]
    #[inline]
    #[must_use]
    pub(in crate::package) const fn from_snapshot(snapshot: LcmSyncSnapshot) -> Self {
        Self(AtomicU32::new(snapshot.pack()))
    }

    /// Publish a new snapshot with release ordering.
    #[inline]
    pub(in crate::package) fn store(&self, snapshot: LcmSyncSnapshot) {
        self.0.store(snapshot.pack(), Ordering::Release);
    }

    /// Read the latest snapshot with acquire ordering.
    #[inline]
    #[must_use]
    pub(in crate::package) fn load(&self) -> LcmSyncSnapshot {
        LcmSyncSnapshot::unpack(self.0.load(Ordering::Acquire))
    }

    /// Read the raw packed `u32` with acquire ordering.
    #[cfg(test)]
    #[inline]
    #[must_use]
    pub(in crate::package) fn raw(&self) -> u32 {
        self.0.load(Ordering::Acquire)
    }
}

const POLL_RESPONSE_CAPACITY: usize =
    LcmPollTelemetry::WITH_BRIGHTNESS_LEN + MAX_LCM_PAYLOAD_LENGTH;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) struct Brightness(Percent);

impl Brightness {
    pub(super) const ZERO: Self = Self(Percent::MIN);

    pub(in crate::package) const fn from_percent_clamped(percent: u8) -> Self {
        match Percent::try_new(percent) {
            Some(value) => Self(value),
            None => Self(Percent::MAX),
        }
    }

    fn from_ratio_clamped(ratio: f32) -> Self {
        Self::from_percent_clamped(crate::protocol::saturating_trunc_f32_to_u8(
            (ratio * 100.0).clamp(0.0, 100.0),
        ))
    }

    pub(in crate::package) const fn as_percent(self) -> u8 {
        self.0.get()
    }

    const fn into_percent(self) -> Percent {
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

fn nul_terminated_prefix(bytes: &[u8]) -> &[u8] {
    bytes
        .split_inclusive(|byte| *byte == 0)
        .next()
        .unwrap_or_default()
}

fn copy_prefix(dst: &mut [u8], src: &[u8]) -> usize {
    // The ARM build retains a panic path for variable-length copy_from_slice.
    for (slot, &byte) in dst.iter_mut().zip(src) {
        *slot = byte;
    }
    dst.len().min(src.len())
}

pub(super) fn configured_brightness(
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
pub(in crate::package) struct LcmState {
    brightness: [Brightness; 3],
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
    pub(in crate::package) fn new() -> Self {
        Self {
            brightness: [Brightness::ZERO; 3],
            name: [0; MAX_LCM_NAME_LENGTH],
            payload: LcmPayload::EMPTY,
        }
    }

    pub(in crate::package) fn brightness(&self) -> [Brightness; 3] {
        self.brightness
    }

    pub(in crate::package) fn name(&self) -> [u8; MAX_LCM_NAME_LENGTH] {
        self.name
    }

    pub(in crate::package) fn set_configured_brightness(
        &mut self,
        external_leds_enabled: bool,
        brightness: [Brightness; 3],
    ) {
        if external_leds_enabled {
            self.brightness = brightness;
        }
    }

    fn poll_request(&mut self, payload: &[u8]) {
        if payload.is_empty() {
            return;
        }

        self.name.fill(0);
        let payload = nul_terminated_prefix(payload);
        if let Some(dst) = self.name.get_mut(..MAX_LCM_NAME_LENGTH - 1) {
            let _ = copy_prefix(dst, payload);
        }
    }

    pub(in crate::package) fn take_poll_snapshot(
        &mut self,
        external_leds_enabled: bool,
        lights_off_when_lifted: bool,
        ride: &crate::package::RideData,
        payload: &[u8],
    ) -> LcmPollSnapshot {
        if !external_leds_enabled {
            return LcmPollSnapshot::Disabled;
        }
        self.poll_request(payload);
        let snapshot = LcmPollSnapshot::Enabled {
            lights_off_when_lifted,
            brightness: self.brightness,
            payload: self.payload,
            ride_state: ride.ride_state(),
            footpad_state: ride.footpad().state(),
            duty_cycle: ride.duty_cycle(),
            pitch: ride.pitch(),
        };
        self.payload.clear();
        snapshot
    }

    pub(in crate::package) fn apply_light_control(
        &mut self,
        external_leds_enabled: bool,
        payload: &[u8],
    ) {
        if !external_leds_enabled {
            return;
        }
        let [b0, b1, b2, extra @ ..] = payload else {
            return;
        };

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
        packet.extend(&header.with_brightness(brightness.map(Brightness::as_percent)));
        packet.extend(payload.as_slice());
        packet
    }
}

// Keep response buffers off the common app-data dispatch frame.
#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn encode_light_info_reply(
    enabled: bool,
    brightness: [Brightness; 3],
    reply: &mut AppDataReply<'_>,
) -> bool {
    let info = if enabled {
        let [riding, idle, status] = brightness;
        LcmLightInfo::External {
            brightness: LcmBrightness::new(
                riding.into_percent(),
                idle.into_percent(),
                status.into_percent(),
            ),
        }
    } else {
        LcmLightInfo::Disabled
    };
    let mut bytes = [0u8; 12];
    let Ok(encoded_len) = info.encode_app_data_into(&mut bytes) else {
        return false;
    };
    let len = match info {
        LcmLightInfo::Disabled => encoded_len,
        LcmLightInfo::External { .. } => bytes.len(),
    };
    reply.write_bytes(bytes.get(..len).unwrap_or(&[])).is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn encode_device_info_reply(
    name: Option<[u8; MAX_LCM_NAME_LENGTH]>,
    reply: &mut AppDataReply<'_>,
) -> bool {
    let mut packet =
        lcm_packet::<{ MAX_LCM_NAME_LENGTH + 2 }>(FloatOutBoyAppDataCommand::LcmDeviceInfo);
    if let Some(name) = name {
        let info = LcmDeviceInfo::decode(&name);
        let name_len = info.name_bytes.len().min(MAX_LCM_NAME_LENGTH - 1);
        packet.extend(info.name_bytes.get(..name_len).unwrap_or(&[]));
        packet.push(0);
    }
    reply.write_bytes(packet.as_bytes()).is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn battery(
    shared: &FloatOutBoyShared,
    telemetry: &impl MotorTelemetry,
    reply: &mut AppDataReply<'_>,
) -> bool {
    let message = if shared.runtime_flags().external_leds_enabled() {
        LcmGetBattery::Active(telemetry.battery_level().as_fraction())
    } else {
        LcmGetBattery::Disabled
    };
    let mut bytes = [0u8; 6];
    let Ok(len) = encode_lcm_get_battery_app_data(message, &mut bytes) else {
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

fn lcm_packet<const N: usize>(command: FloatOutBoyAppDataCommand) -> FloatOutBoyPacket<N> {
    let mut packet = FloatOutBoyPacket::new();
    packet.push(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID);
    packet.push(command.id());
    packet
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn external_leds_enabled(&self) -> bool {
        self.serialized_config
            .hardware_led_mode()
            .uses_external_leds()
    }

    pub(in crate::package) fn lcm_sync_snapshot(&self) -> LcmSyncSnapshot {
        let [riding, idle, status] = self.lcm_external_brightness;
        LcmSyncSnapshot {
            riding_brightness: riding.as_percent(),
            idle_brightness: idle.as_percent(),
            status_brightness: status.as_percent(),
            external_leds_enabled: self.external_leds_enabled(),
            lights_off_when_lifted: self.serialized_config.lights_off_when_lifted(),
            config_generation: self.lcm_config_gen,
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
        let _ = self.serialized_config.editor().set(
            crate::config::FloatOutBoyConfigImage::HARDWARE_LED_MODE_FIELD,
            vescpkg_rs::WireByte::new(mode.id()),
        );
    }
}

#[cfg(test)]
mod tests;
