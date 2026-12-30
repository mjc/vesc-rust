use super::all_data::compat_state_and_switch_bytes;
use super::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_DATA_ITEMS,
    FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS, FloatOutBoyAppDataCommand, FloatOutBoyChargingState,
    FloatOutBoyRealtimeDataHeader, FloatOutBoyRealtimeLiveValues, FloatOutBoyRealtimeTail,
    FloatOutBoyRunState, realtime_value,
};
use crate::package::RideData;
use vesc_protocol::buffer::{BeWriter, CursorError};
use vescpkg_rs::SignedRatio;
use vescpkg_rs::VescMessage;

#[derive(VescMessage)]
#[vesc_message(prefix = [
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::RealtimeDataInternal.id()
])]
struct RealtimeDataHeaderWire {
    data_mask: u8,
    extra_flags: u8,
    timestamp: u32,
    state_flags: u32,
}

#[derive(VescMessage)]
struct RealtimeDataTailWire {
    active_alert_mask: u32,
    reserved: u32,
    firmware_fault_code: u8,
}

/// Encode FOB's legacy 72-byte realtime response directly into `out`.
///
/// # Errors
///
/// Returns [`CursorError`] when `out` cannot hold the encoded response.
pub fn encode_float_out_boy_get_realtime_data_response_into(
    payloads: &RideData,
    remote_input: SignedRatio,
    atr_accel_diff: f32,
    out: &mut [u8],
) -> Result<usize, CursorError> {
    let mut writer = BeWriter::new(out);
    let ride_state = payloads.ride_state();
    let footpad = payloads.footpad();
    let setpoints = payloads.setpoints();

    // Upstream `on_command_received` dispatches `COMMAND_GET_RTDATA` to
    // `send_realtime_data` at `third_party/float-out-boy/src/main.c:2162-2164`; `send_realtime_data`
    // writes this legacy 72-byte payload at `third_party/float-out-boy/src/main.c:1267-1310`.
    // Its IMU fields are degree-valued because `imu_update` converts them at
    // `third_party/float-out-boy/src/imu.c:35-41`.
    writer.write_u8(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID)?;
    writer.write_u8(FloatOutBoyAppDataCommand::GetRtData.id())?;
    for value in [
        payloads.balance_current().current().as_amps(),
        payloads.balance_pitch().as_degrees(),
        payloads.roll().as_degrees(),
    ] {
        writer.write_float32_auto(value)?;
    }

    writer.write_bytes(&compat_state_and_switch_bytes(payloads))?;
    let (slot1, slot2) = match ride_state.charging() {
        FloatOutBoyChargingState::Charging => (
            payloads.charging_current().current().as_amps(),
            payloads.charging_voltage().voltage().as_volts(),
        ),
        FloatOutBoyChargingState::NotCharging => (
            payloads.booster_torque().as_newton_meters(),
            payloads.directional_motor_current().current().as_amps(),
        ),
    };
    for value in [
        footpad.left_voltage().as_volts(),
        footpad.right_voltage().as_volts(),
        setpoints.board().as_degrees(),
        setpoints.atr().as_degrees(),
        setpoints.brake_tilt().as_degrees(),
        setpoints.torque_tilt().as_degrees(),
        setpoints.turn_tilt().as_degrees(),
        setpoints.remote().as_degrees(),
        payloads.pitch().as_degrees(),
        payloads.filtered_motor_current().current().as_amps(),
        atr_accel_diff,
        slot1,
        slot2,
        remote_input.as_ratio(),
    ] {
        writer.write_float32_auto(value)?;
    }

    Ok(writer.written())
}

/// Encode FOB's command-31 realtime response directly into `out`.
///
/// # Errors
///
/// Returns [`CursorError`] when `out` cannot hold the encoded response.
#[cfg(test)]
#[inline]
pub fn encode_float_out_boy_realtime_data_response_into(
    payloads: &RideData,
    header: FloatOutBoyRealtimeDataHeader,
    tail: FloatOutBoyRealtimeTail,
    live: FloatOutBoyRealtimeLiveValues,
    out: &mut [u8],
) -> Result<usize, CursorError> {
    encode_float_out_boy_realtime_data_response_ref_into(payloads, header, tail, &live, out)
}

pub(crate) fn encode_float_out_boy_realtime_data_response_ref_into(
    payloads: &RideData,
    header: FloatOutBoyRealtimeDataHeader,
    tail: FloatOutBoyRealtimeTail,
    live: &FloatOutBoyRealtimeLiveValues,
    out: &mut [u8],
) -> Result<usize, CursorError> {
    let mut writer = BeWriter::new(out);
    let ride_state = payloads.ride_state();
    let running = ride_state.run_state() == FloatOutBoyRunState::Running;
    let charging = match ride_state.charging() {
        FloatOutBoyChargingState::Charging => true,
        FloatOutBoyChargingState::NotCharging => false,
    };

    // Upstream `cmd_realtime_data` writes the realtime packet in
    // `third_party/float-out-boy/src/main.c:1904-1960`; QML consumes it at `ui.qml.in:853-925`.
    // Upstream writes `d->time.now` at `third_party/float-out-boy/src/main.c:1931`; VESC timestamps are
    // represented as 100 us system ticks.
    writer.write_bytes(
        &RealtimeDataHeaderWire {
            data_mask: header.data_mask_compat(),
            extra_flags: header.extra_flags_compat(),
            timestamp: header.timestamp().as_ticks(),
            state_flags: header.state_flags_compat(),
        }
        .to_wire_bytes(),
    )?;

    for item in FLOAT_OUT_BOY_REALTIME_DATA_ITEMS {
        writer.write_float16_auto(realtime_value(payloads, item, *live))?;
    }
    if running {
        for item in FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS {
            writer.write_float16_auto(realtime_value(payloads, item, *live))?;
        }
    }
    if charging {
        writer.write_float16_auto(payloads.charging_current().current().as_amps())?;
        writer.write_float16_auto(payloads.charging_voltage().voltage().as_volts())?;
    }

    writer.write_bytes(
        &RealtimeDataTailWire {
            active_alert_mask: tail.active_alert_mask(),
            reserved: 0,
            firmware_fault_code: tail.firmware_fault_code().wire_code(),
        }
        .to_wire_bytes(),
    )?;

    Ok(writer.written())
}
