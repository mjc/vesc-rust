//! Compact Float Out Boy all-data response types and wire helpers.
//!
//! C map: `cmd_send_all_data` encodes these response variants at
//! `third_party/float-out-boy/src/main.c:1313-1399`.

use super::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand, FloatOutBoyMode,
    saturating_trunc_f32_to_i16, saturating_trunc_f32_to_u8, truncating_u64_to_u32,
};
use crate::package::RideData;
use vesc_protocol::buffer::CursorError;
use vescpkg_rs::{FirmwareFaultWireCode, FirmwareMotorTelemetry, VescMessage};

#[derive(VescMessage)]
#[vesc_message(prefix = [
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::GetAllData.id(),
    69
])]
struct AllDataFaultResponse {
    fault: u8,
}

#[derive(VescMessage)]
#[vesc_message(prefix = [
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::GetAllData.id()
])]
struct AllDataBaseResponse {
    mode: u8,
    #[vesc_message(scale = 10.0, wire = i16)]
    balance_current: f32,
    #[vesc_message(scale = 10.0, wire = i16)]
    balance_pitch: f32,
    #[vesc_message(scale = 10.0, wire = i16)]
    roll: f32,
    compat_state_and_switch: [u8; 2],
    left_footpad: u8,
    right_footpad: u8,
    setpoints: [u8; 6],
    #[vesc_message(scale = 10.0, wire = i16)]
    pitch: f32,
    booster_torque: u8,
    #[vesc_message(scale = 10.0, wire = i16)]
    motor_battery_voltage: f32,
    electrical_speed: i16,
    #[vesc_message(scale = 10.0, wire = i16)]
    vehicle_speed: f32,
    #[vesc_message(scale = 10.0, wire = i16)]
    motor_current: f32,
    #[vesc_message(scale = 10.0, wire = i16)]
    battery_current: f32,
    duty_cycle: u8,
    foc_id_current: u8,
}

#[derive(VescMessage)]
struct AllDataMode2Block {
    #[vesc_message(float32_auto)]
    distance_abs: f32,
    mosfet_temp: u8,
    motor_temp: u8,
    battery_temp: u8,
}

#[derive(VescMessage)]
struct AllDataMode3Block {
    odometer: u32,
    #[vesc_message(scale = 10.0, wire = i16)]
    discharged_charge: f32,
    #[vesc_message(scale = 10.0, wire = i16)]
    charged_charge: f32,
    #[vesc_message(scale = 1.0, wire = i16)]
    discharged_energy: f32,
    #[vesc_message(scale = 1.0, wire = i16)]
    charged_energy: f32,
    battery_level: u8,
}

#[derive(VescMessage)]
struct AllDataMode4Block {
    #[vesc_message(scale = 10.0, wire = i16)]
    charging_current: f32,
    #[vesc_message(scale = 10.0, wire = i16)]
    charging_voltage: f32,
}

/// Encode a Float Out Boy all-data fault response.
#[must_use]
pub fn encode_float_out_boy_all_data_fault_response(fault: FirmwareFaultWireCode) -> [u8; 4] {
    AllDataFaultResponse {
        fault: fault.wire_code(),
    }
    .to_wire_bytes()
}

#[cfg(test)]
#[path = "all_data/tests.rs"]
mod tests;

pub(super) fn compat_state_and_switch_bytes(payloads: &RideData) -> [u8; 2] {
    let ride_state = payloads.ride_state();
    let state =
        (ride_state.float_state_compat() & 0x0f) | (ride_state.setpoint_adjustment_compat() << 4);
    let handtest = ride_state.mode() == FloatOutBoyMode::Handtest;
    let switch_state = payloads.footpad().state().to_switch_compat() | u8::from(handtest) << 3;
    [
        state,
        (switch_state & 0x0f) | (payloads.beep_reason().id() << 4),
    ]
}

impl RideData {
    // The IMU readings are stored as radians. Convert to degrees here for
    // cmd_send_all_data's scale-10 fields (main.c:1328-1365).
    fn base_wire_frame(&self, mode: u8, live: FirmwareMotorTelemetry) -> AllDataBaseResponse {
        AllDataBaseResponse {
            mode,
            balance_current: self.balance_current().current().as_amps(),
            balance_pitch: self.balance_pitch().as_degrees(),
            roll: self.roll().as_degrees(),
            compat_state_and_switch: compat_state_and_switch_bytes(self),
            left_footpad: scaled_u8(self.footpad().left_voltage().as_volts(), 50.0),
            right_footpad: scaled_u8(self.footpad().right_voltage().as_volts(), 50.0),
            setpoints: [
                offset_scaled_u8(self.setpoints().board().as_degrees(), 5.0, 128.0),
                offset_scaled_u8(self.setpoints().atr().as_degrees(), 5.0, 128.0),
                offset_scaled_u8(self.setpoints().brake_tilt().as_degrees(), 5.0, 128.0),
                offset_scaled_u8(self.setpoints().torque_tilt().as_degrees(), 5.0, 128.0),
                offset_scaled_u8(self.setpoints().turn_tilt().as_degrees(), 5.0, 128.0),
                offset_scaled_u8(self.setpoints().remote().as_degrees(), 5.0, 128.0),
            ],
            pitch: self.pitch().as_degrees(),
            booster_torque: offset_scaled_u8(self.booster_torque().as_newton_meters(), 1.0, 128.0),
            motor_battery_voltage: live.input_voltage().voltage().as_volts(),
            electrical_speed: saturating_trunc_f32_to_i16(
                self.electrical_speed().rpm().as_revolutions_per_minute(),
            ),
            vehicle_speed: self.vehicle_speed().speed().as_meters_per_second(),
            motor_current: self.motor_current().current().as_amps(),
            battery_current: self.battery_current().current().as_amps(),
            duty_cycle: offset_scaled_u8(self.duty_cycle().ratio().as_ratio(), 100.0, 128.0),
            foc_id_current: live.d_axis_current().map_or(222, |current| {
                scaled_u8(current.current().as_amps().abs(), 3.0)
            }),
        }
    }

    fn mode2_wire_block(live: FirmwareMotorTelemetry) -> AllDataMode2Block {
        // C map: mode >= 2 appends distance, motor temperatures, and the zero
        // battery-temperature placeholder at `third_party/float-out-boy/src/main.c:1373-1379`.
        AllDataMode2Block {
            distance_abs: live.trip_distance().distance().as_meters(),
            mosfet_temp: nonnegative_scaled_u8(
                live.mosfet_temperature().temperature().as_degrees_celsius(),
                2.0,
            ),
            motor_temp: nonnegative_scaled_u8(
                live.motor_temperature().temperature().as_degrees_celsius(),
                2.0,
            ),
            battery_temp: 0,
        }
    }

    fn mode3_wire_block(live: FirmwareMotorTelemetry) -> AllDataMode3Block {
        // C map: mode >= 3 appends odometer, Ah/Wh totals, and battery level at
        // `third_party/float-out-boy/src/main.c:1381-1389`.
        AllDataMode3Block {
            odometer: truncating_u64_to_u32(live.odometer().as_meters()),
            discharged_charge: live.amp_hours_discharged().charge().as_amp_hours(),
            charged_charge: live.amp_hours_charged().charge().as_amp_hours(),
            discharged_energy: live.watt_hours_discharged().energy().as_watt_hours(),
            charged_energy: live.watt_hours_charged().energy().as_watt_hours(),
            battery_level: scaled_u8(live.battery_level().as_fraction().min(1.25), 200.0),
        }
    }

    fn mode4_wire_block(&self) -> AllDataMode4Block {
        // C map: mode >= 4 appends charging current and voltage at
        // `third_party/float-out-boy/src/main.c:1391-1395`.
        AllDataMode4Block {
            charging_current: self.charging_current().current().as_amps(),
            charging_voltage: self.charging_voltage().voltage().as_volts(),
        }
    }

    /// Encode the source-compatible response for an all-data mode directly into `out`.
    ///
    /// The byte order and mode gates mirror `cmd_send_all_data` in upstream
    /// `third_party/float-out-boy/src/main.c:1313-1399`.
    ///
    /// # Errors
    ///
    /// Returns [`CursorError`] when `out` cannot hold the encoded response.
    pub(crate) fn encode_response_into(
        &self,
        live: FirmwareMotorTelemetry,
        mode: u8,
        out: &mut [u8],
    ) -> Result<usize, CursorError> {
        let mut remaining = write_block(out, AllDataBaseResponse::WIRE_LEN, |dst| {
            self.base_wire_frame(mode, live).encode(dst)
        })?;
        if mode >= 2 {
            remaining = write_block(remaining, AllDataMode2Block::WIRE_LEN, |dst| {
                Self::mode2_wire_block(live).encode(dst)
            })?;
        }
        if mode >= 3 {
            remaining = write_block(remaining, AllDataMode3Block::WIRE_LEN, |dst| {
                Self::mode3_wire_block(live).encode(dst)
            })?;
        }
        if mode >= 4 {
            remaining = write_block(remaining, AllDataMode4Block::WIRE_LEN, |dst| {
                self.mode4_wire_block().encode(dst)
            })?;
        }
        let unused = remaining.len();
        Ok(out.len().wrapping_sub(unused))
    }
}

fn write_block(
    out: &mut [u8],
    len: usize,
    encode: impl FnOnce(&mut [u8]) -> Option<usize>,
) -> Result<&mut [u8], CursorError> {
    let error = CursorError::new(out.len(), len);
    let (block, tail) = out.split_at_mut_checked(len).ok_or(error)?;
    encode(block).ok_or(error)?;
    Ok(tail)
}

fn scaled_u8(value: f32, scale: f32) -> u8 {
    // C map: packet helpers use direct scale/cast encoding for compact
    // integer fields at `third_party/float-out-boy/src/main.c:1328-1399`.
    saturating_trunc_f32_to_u8(value * scale)
}

fn nonnegative_scaled_u8(value: f32, scale: f32) -> u8 {
    // C map: zero-clamp the temperature and battery placeholders before the
    // compact packet cast at `third_party/float-out-boy/src/main.c:1373-1395`.
    scaled_u8(value.max(0.0), scale)
}

fn offset_scaled_u8(value: f32, scale: f32, offset: f32) -> u8 {
    // C map: compact packet helpers add a fixed offset before the integer cast
    // at `third_party/float-out-boy/src/main.c:1241-1399`.
    saturating_trunc_f32_to_u8(value * scale + offset)
}
