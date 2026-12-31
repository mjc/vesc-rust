use super::FloatOutBoyShared;
use crate::package::RideData;
use crate::package::imu_callback::ImuToMainTelemetry;
use crate::protocol::{
    FloatOutBoyAllDataLiveValues, FloatOutBoyRealtimeDataHeader, FloatOutBoyRealtimeLiveValues,
    FloatOutBoyRealtimeSelectedRequest, FloatOutBoyRealtimeTail,
    encode_float_out_boy_all_data_fault_response,
    encode_float_out_boy_get_realtime_data_response_into, encode_float_out_boy_info_response_into,
    encode_float_out_boy_realtime_data_response_ref_into,
    encode_float_out_boy_realtime_selected_response_ref_into, parse_all_data_mode,
    write_float_out_boy_realtime_data_ids_response,
};
use core::mem::MaybeUninit;
use refloat_protocol::{RtMask1, RtMask2};
use vescpkg_rs::{
    AppDataReply, AppDataReplyError, BatteryVoltage, Firmware, FirmwareFault,
    FirmwareFaultWireCode, FirmwareMotorTelemetry, Ratio, SignedRatio, SystemInstant,
};

/// Wait-free snapshot published by Main/Config for `AppData` telemetry and data recorder draining.
pub(in crate::package) type RideTelemetrySnapshot = (RideData, RideTelemetryDetails);

#[derive(Debug, Clone, Copy, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct RideTelemetryDetails {
    pub(in crate::package) motor_duty_raw: Ratio,
    pub(in crate::package) remote_input: SignedRatio,
    pub(in crate::package) atr_accel_diff: f32,
    pub(in crate::package) atr_speed_boost: f32,
    pub(in crate::package) atr_transition_boost: f32,
    pub(in crate::package) firmware_fault_code: FirmwareFaultWireCode,
    pub(in crate::package) fatal_error: bool,
    pub(in crate::package) active_alert_mask: u32,
    pub(in crate::package) balance_reset_epoch: u32,
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn read_merged_snapshot<'a>(
    shared: &FloatOutBoyShared,
    ride: &'a mut MaybeUninit<RideTelemetrySnapshot>,
    imu: &'a mut MaybeUninit<ImuToMainTelemetry>,
) -> Option<(
    &'a mut RideData,
    &'a RideTelemetryDetails,
    &'a ImuToMainTelemetry,
)> {
    let (data, details) = shared.ride_telemetry.read_into_uninit(ride)?;
    let imu = shared.imu_to_main.read_into_uninit(imu)?;
    if imu.sample_seq != 0 {
        data.balance_pitch = imu.balance_pitch;
        data.roll = imu.roll;
        data.pitch = imu.pitch;
        if imu.applied_balance_reset_epoch == details.balance_reset_epoch {
            data.balance_current = imu.balance_current;
            data.booster_torque = imu.booster_torque;
        }
    }
    Some((data, details, imu))
}

fn realtime_live_values(
    ride: &RideTelemetryDetails,
    imu: &ImuToMainTelemetry,
    temperatures: crate::protocol::FloatOutBoyRealtimeMotorTemperatures,
) -> FloatOutBoyRealtimeLiveValues {
    FloatOutBoyRealtimeLiveValues::new(
        imu.imu_elapsed,
        imu.imu_frequency,
        imu.latency_excess_ms,
        ride.remote_input,
        ride.atr_accel_diff,
        ride.atr_speed_boost,
        ride.atr_transition_boost,
        temperatures,
    )
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn sample_fixed_telemetry(
    payloads: &mut RideData,
    telemetry: FirmwareMotorTelemetry,
) -> crate::protocol::FloatOutBoyRealtimeMotorTemperatures {
    payloads.motor_battery_voltage = BatteryVoltage::new(telemetry.input_voltage().voltage());
    crate::protocol::FloatOutBoyRealtimeMotorTemperatures::new(
        telemetry.mosfet_temperature(),
        telemetry.motor_temperature(),
    )
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn sample_telemetry_into(
    payloads: &mut RideData,
    telemetry: FirmwareMotorTelemetry,
    mask1: RtMask1,
    mask2: RtMask2,
    live: &mut FloatOutBoyAllDataLiveValues,
) {
    if mask1.contains(RtMask1::BATTERY_VOLTAGE) {
        payloads.motor_battery_voltage = BatteryVoltage::new(telemetry.input_voltage().voltage());
    }
    let mut temps = live.temperatures();
    let mut temps_changed = false;
    if mask1.contains(RtMask1::MOSFET_TEMP) {
        temps = temps.with_mosfet(telemetry.mosfet_temperature());
        temps_changed = true;
    }
    if mask1.contains(RtMask1::MOTOR_TEMP) {
        temps = temps.with_motor(telemetry.motor_temperature());
        temps_changed = true;
    }
    if temps_changed {
        live.set_temperatures(temps);
    }
    if mask2.contains(RtMask2::DISTANCE_ABS) {
        live.set_distance_abs(telemetry.trip_distance());
    }
    if mask2.contains(RtMask2::ODOMETER) {
        live.set_odometer(telemetry.odometer());
    }
    if mask2.contains(RtMask2::AMP_HOURS) {
        live.set_discharged_charge(telemetry.amp_hours_discharged());
    }
    if mask2.contains(RtMask2::AMP_HOURS_CHARGED) {
        live.set_charged_charge(telemetry.amp_hours_charged());
    }
    if mask2.contains(RtMask2::WATT_HOURS) {
        live.set_discharged_energy(telemetry.watt_hours_discharged());
    }
    if mask2.contains(RtMask2::WATT_HOURS_CHARGED) {
        live.set_charged_energy(telemetry.watt_hours_charged());
    }
    if mask1.contains(RtMask1::BATTERY_SOC) {
        live.set_battery_level(telemetry.battery_level());
    }
    if mask2.contains(RtMask2::MOTOR_ID) {
        live.set_foc_id_current(
            telemetry
                .d_axis_current()
                .map(|current| vescpkg_rs::MotorCurrent::new(current.current())),
        );
    }
}

// Read snapshots wait-free. Firmware reads, encoding and replies run lock-free.
#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn all_data(
    shared: &FloatOutBoyShared,
    telemetry: FirmwareMotorTelemetry,
    reply: &mut AppDataReply<'_>,
    payload: &[u8],
) -> bool {
    let Some(mode) = parse_all_data_mode(payload) else {
        return false;
    };
    match telemetry.firmware_fault() {
        FirmwareFault::Unknown => return false,
        FirmwareFault::Active(fault) => {
            return reply
                .write_bytes(&encode_float_out_boy_all_data_fault_response(
                    fault.wire_code(),
                ))
                .is_ok();
        }
        FirmwareFault::None => {}
    }
    let mut mask1 = RtMask1::BATTERY_VOLTAGE;
    let mut mask2 = RtMask2::MOTOR_ID;
    if mode >= 2 {
        mask1 |= RtMask1::MOSFET_TEMP | RtMask1::MOTOR_TEMP;
        mask2 |= RtMask2::DISTANCE_ABS;
    }
    if mode >= 3 {
        mask1 |= RtMask1::BATTERY_SOC;
        mask2 |= RtMask2::ODOMETER
            | RtMask2::AMP_HOURS
            | RtMask2::AMP_HOURS_CHARGED
            | RtMask2::WATT_HOURS
            | RtMask2::WATT_HOURS_CHARGED;
    }
    let mut ride = MaybeUninit::uninit();
    let mut imu = MaybeUninit::uninit();
    let Some((data, snapshot, _)) = read_merged_snapshot(shared, &mut ride, &mut imu) else {
        return false;
    };
    let duty = snapshot.motor_duty_raw;
    let mut live = FloatOutBoyAllDataLiveValues::default();
    sample_telemetry_into(data, telemetry, mask1, mask2, &mut live);
    // Command 10 reports raw duty and leaves the last beep reason intact.
    data.set_duty_cycle(vescpkg_rs::DutyCycle::new(SignedRatio::clamped(
        duty.as_ratio(),
    )));
    reply
        .write_with_scratch(|buf| {
            data.encode_response_ref_into(&live, mode, buf)
                .map_err(|_| AppDataReplyError::PayloadTooLarge)
        })
        .is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn info(
    shared: &FloatOutBoyShared,
    fw: Firmware,
    reply: &mut AppDataReply<'_>,
    payload: &[u8],
) -> bool {
    let gnss = fw
        .gnss()
        .snapshot()
        .is_ok_and(|sample| sample.sample_time() != vescpkg_rs::SampleTime::Unavailable);
    let recorder = shared.recorder_status.load() != super::RecorderStatus::Unavailable;
    let flags = shared.runtime_flags();
    let (mode, internal) = (flags.hardware_led_mode_id(), flags.internal_leds_capable());
    reply
        .write_with_scratch(|buf| {
            encode_float_out_boy_info_response_into(payload, mode, internal, recorder, gnss, buf)
                .map_err(|_| AppDataReplyError::PayloadTooLarge)
        })
        .is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn legacy_realtime(
    shared: &FloatOutBoyShared,
    reply: &mut AppDataReply<'_>,
) -> bool {
    let mut ride = MaybeUninit::uninit();
    let Some((data, snapshot)) = shared.ride_telemetry.read_into_uninit(&mut ride) else {
        return false;
    };
    reply
        .write_with_scratch(|buf| {
            encode_float_out_boy_get_realtime_data_response_into(
                data,
                snapshot.remote_input,
                snapshot.atr_accel_diff,
                buf,
            )
            .map_err(|_| AppDataReplyError::PayloadTooLarge)
        })
        .is_ok()
}

// Keep the ID table copy isolated to this command's frame.
pub(in crate::package) fn realtime_ids(reply: &mut AppDataReply<'_>) -> bool {
    reply
        .write_with_scratch(|buf| {
            write_float_out_boy_realtime_data_ids_response(buf)
                .map_err(|_| AppDataReplyError::PayloadTooLarge)
        })
        .is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn realtime_data(
    shared: &FloatOutBoyShared,
    telemetry: FirmwareMotorTelemetry,
    reply: &mut AppDataReply<'_>,
    now: &mut impl FnMut() -> SystemInstant,
) -> bool {
    let timestamp = now();
    let recorder_flags = shared.data_recorder_flags_lock_free();
    let mut ride = MaybeUninit::uninit();
    let mut imu = MaybeUninit::uninit();
    let Some((data, snapshot, imu)) = read_merged_snapshot(shared, &mut ride, &mut imu) else {
        return false;
    };
    let header =
        realtime_header_from_snapshot(timestamp, recorder_flags, data, snapshot.fatal_error);
    let tail =
        FloatOutBoyRealtimeTail::new(snapshot.active_alert_mask, snapshot.firmware_fault_code);
    let temperatures = sample_fixed_telemetry(data, telemetry);
    let live = realtime_live_values(snapshot, imu, temperatures);
    reply
        .write_with_scratch(|buf| {
            encode_float_out_boy_realtime_data_response_ref_into(data, header, tail, &live, buf)
                .map_err(|_| AppDataReplyError::PayloadTooLarge)
        })
        .is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn realtime_header_from_snapshot(
    timestamp: SystemInstant,
    recorder_flags: crate::protocol::FloatOutBoyDataRecorderFlags,
    data: &RideData,
    fatal_error: bool,
) -> FloatOutBoyRealtimeDataHeader {
    FloatOutBoyRealtimeDataHeader::new(
        timestamp,
        data.ride_state(),
        data.footpad().state(),
        data.beep_reason(),
    )
    .with_fatal_error(fatal_error)
    .with_data_recorder(recorder_flags)
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn realtime_selected(
    shared: &FloatOutBoyShared,
    fw: Firmware,
    telemetry: FirmwareMotorTelemetry,
    reply: &mut AppDataReply<'_>,
    payload: &[u8],
    now: &mut impl FnMut() -> SystemInstant,
) -> bool {
    let Some(request) = FloatOutBoyRealtimeSelectedRequest::parse(payload) else {
        return false;
    };
    let gnss = if request.selects_gnss() {
        let Ok(snapshot) = fw.gnss().snapshot() else {
            return false;
        };
        Some(snapshot)
    } else {
        None
    };
    let mask1 = RtMask1::from_bits_retain(request.mask1());
    let mask2 = RtMask2::from_bits_retain(request.mask2());
    let timestamp = now();
    let recorder_flags = shared.data_recorder_flags_lock_free();
    let mut ride = MaybeUninit::uninit();
    let mut imu = MaybeUninit::uninit();
    let Some((data, snapshot, imu)) = read_merged_snapshot(shared, &mut ride, &mut imu) else {
        return false;
    };
    let header =
        realtime_header_from_snapshot(timestamp, recorder_flags, data, snapshot.fatal_error);
    let mut live = FloatOutBoyRealtimeLiveValues::default();
    if mask1.contains(RtMask1::LOOP_FREQUENCY) {
        live = live.with_control_frequency(imu.imu_frequency);
    }
    if mask1.contains(RtMask1::REMOTE_INPUT) {
        live = live.with_remote_input(snapshot.remote_input);
    }
    let mut sampled = FloatOutBoyAllDataLiveValues::default();
    sample_telemetry_into(data, telemetry, mask1, mask2, &mut sampled);
    reply
        .write_with_scratch(|buf| {
            encode_float_out_boy_realtime_selected_response_ref_into(
                request,
                data,
                &sampled,
                &header,
                &live,
                gnss.as_ref(),
                buf,
            )
            .map_err(|_| AppDataReplyError::PayloadTooLarge)
        })
        .is_ok()
}

#[cfg(test)]
fn sample_telemetry(
    payloads: &mut RideData,
    telemetry: FirmwareMotorTelemetry,
    mask1: RtMask1,
    mask2: RtMask2,
) -> FloatOutBoyAllDataLiveValues {
    let mut live = FloatOutBoyAllDataLiveValues::default();
    sample_telemetry_into(payloads, telemetry, mask1, mask2, &mut live);
    live
}

#[cfg(test)]
mod tests;
