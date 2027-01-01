use super::all_data::compat_state_and_switch_bytes;
use super::realtime::INTERNAL_ITEMS;
use super::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_DATA_ITEMS,
    FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS, FloatOutBoyAppDataCommand, FloatOutBoyChargingState,
    FloatOutBoyRealtimeDataHeader, FloatOutBoyRealtimeLiveValues, FloatOutBoyRealtimeTail,
    realtime_value,
};
use crate::package::RideData;
use vesc_protocol::buffer::CursorError;
use vescpkg_rs::SignedRatio;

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
    let error = CursorError::new(out.len(), 72);
    let frame = out.first_chunk_mut::<72>().ok_or(error)?;
    let ride_state = payloads.ride_state();
    let footpad = payloads.footpad();
    let setpoints = payloads.setpoints();

    // Upstream `on_command_received` dispatches `COMMAND_GET_RTDATA` to
    // `send_realtime_data` at `third_party/float-out-boy/src/main.c:2162-2164`; `send_realtime_data`
    // writes this legacy 72-byte payload at `third_party/float-out-boy/src/main.c:1267-1310`.
    // Its IMU fields are degree-valued because `imu_update` converts them at
    // `third_party/float-out-boy/src/imu.c:35-41`.
    frame[0] = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
    frame[1] = FloatOutBoyAppDataCommand::GetRtData.id();
    let attitude: [f32; 3] = [
        payloads.balance_current().current().as_amps(),
        payloads.balance_pitch().as_degrees(),
        payloads.roll().as_degrees(),
    ];
    write_float32s(&mut frame[2..14], &attitude);
    [frame[14], frame[15]] = compat_state_and_switch_bytes(payloads);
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
    let values: [f32; 14] = [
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
    ];
    write_float32s(&mut frame[16..], &values);
    Ok(frame.len())
}

fn write_float32s(out: &mut [u8], values: &[f32]) {
    debug_assert_eq!(out.len(), core::mem::size_of_val(values));
    for (dst, &value) in out.as_chunks_mut::<4>().0.iter_mut().zip(values) {
        *dst = vesc_protocol::buffer::float32_auto_bits(value).to_be_bytes();
    }
}

/// Encode FOB's command-31 realtime response directly into `out`.
///
/// # Errors
///
/// Returns [`CursorError`] when `out` cannot hold the encoded response.
pub(crate) fn encode_float_out_boy_realtime_data_response_into(
    payloads: &RideData,
    header: FloatOutBoyRealtimeDataHeader,
    tail: FloatOutBoyRealtimeTail,
    live: &FloatOutBoyRealtimeLiveValues,
    telemetry: vescpkg_rs::FirmwareMotorTelemetry,
    out: &mut [u8],
) -> Result<usize, CursorError> {
    const PREFIX: usize = 12;
    const TAIL: usize = 9;
    const CHARGE: usize = 4;
    const ALWAYS: usize = FLOAT_OUT_BOY_REALTIME_DATA_ITEMS.len() * 2;
    const RUNNING: usize = ALWAYS + FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS.len() * 2;
    let charging = header.charging();
    let field_bytes = if header.running() { RUNNING } else { ALWAYS };
    let len = field_bytes.wrapping_add(if charging {
        PREFIX + CHARGE + TAIL
    } else {
        PREFIX + TAIL
    });
    let error = CursorError::new(out.len(), len);
    let frame = out.get_mut(..len).ok_or(error)?;
    let (prefix, body) = frame.split_first_chunk_mut::<PREFIX>().ok_or(error)?;
    let (fields, rest) = body.split_at_mut_checked(field_bytes).ok_or(error)?;

    // Command 31 emits the 100 us timestamp followed by the packed ride state.
    prefix[0] = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
    prefix[1] = FloatOutBoyAppDataCommand::RealtimeDataInternal.id();
    prefix[2] = header.data_mask_compat();
    prefix[3] = header.extra_flags_compat();
    prefix[4..8].copy_from_slice(&header.timestamp().as_ticks().to_be_bytes());
    prefix[8..].copy_from_slice(&header.state_flags_compat().to_be_bytes());
    let rest = if charging {
        let (charge, rest) = rest.split_first_chunk_mut::<CHARGE>().ok_or(error)?;
        [charge[0], charge[1]] = wire_float16(payloads.charging_current().current().as_amps());
        [charge[2], charge[3]] = wire_float16(payloads.charging_voltage().voltage().as_volts());
        rest
    } else {
        rest
    };
    let suffix = rest.first_chunk_mut::<TAIL>().ok_or(error)?;
    for (dst, &item) in fields.as_chunks_mut::<2>().0.iter_mut().zip(INTERNAL_ITEMS) {
        *dst = wire_float16(realtime_value(payloads, item, live, telemetry));
    }
    suffix[..4].copy_from_slice(&tail.active_alert_mask().to_be_bytes());
    suffix[4..8].fill(0);
    suffix[8] = tail.firmware_fault_code().wire_code();
    Ok(len)
}

pub(crate) fn wire_float16(value: f32) -> [u8; 2] {
    vesc_protocol::buffer::float16_auto_bits(value).to_be_bytes()
}
