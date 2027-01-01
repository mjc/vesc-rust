use crate::package::RideData;
use crate::package::imu_callback::ImuToMainTelemetry;
use crate::package::{
    FloatOutBoyShared,
    state::{RecorderStatus, RideTelemetryDetails, RideTelemetrySnapshot},
};
use crate::protocol::{
    FloatOutBoyAllDataLiveValues, FloatOutBoyRealtimeDataHeader, FloatOutBoyRealtimeLiveValues,
    FloatOutBoyRealtimeSelectedRequest, FloatOutBoyRealtimeTail,
    encode_float_out_boy_all_data_fault_response,
    encode_float_out_boy_get_realtime_data_response_into, encode_float_out_boy_info_response_into,
    encode_float_out_boy_realtime_data_response_ref_into,
    encode_float_out_boy_realtime_selected_response_ref_into,
    write_float_out_boy_realtime_data_ids_response,
};
use core::mem::MaybeUninit;
use refloat_protocol::{RtMask1, RtMask2};
use vescpkg_rs::{
    AppDataReply, AppDataReplyError, BatteryVoltage, Firmware, FirmwareFault,
    FirmwareMotorTelemetry, SignedRatio, SystemInstant,
};

struct MergedSnapshot<'a> {
    data: &'a mut RideData,
    details: &'a RideTelemetryDetails,
    imu: &'a ImuToMainTelemetry,
}

struct ReplyScratch {
    ride: MaybeUninit<RideTelemetrySnapshot>,
    imu: MaybeUninit<ImuToMainTelemetry>,
}

impl ReplyScratch {
    const fn new() -> Self {
        Self {
            ride: MaybeUninit::uninit(),
            imu: MaybeUninit::uninit(),
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn read(&mut self, shared: &FloatOutBoyShared) -> Option<MergedSnapshot<'_>> {
        let (data, details) = shared.ride_telemetry.read_into_uninit(&mut self.ride)?;
        let imu = shared.imu_to_main.read_into_uninit(&mut self.imu)?;
        if let Some(sample) = imu.published() {
            sample.update_attitude(data);
            sample.update_balance(data, details.balance_reset_epoch);
        }
        Some(MergedSnapshot { data, details, imu })
    }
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
    payloads.set_motor_battery_voltage(BatteryVoltage::new(telemetry.input_voltage().voltage()));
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
        payloads
            .set_motor_battery_voltage(BatteryVoltage::new(telemetry.input_voltage().voltage()));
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
    mode: u8,
) -> bool {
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
    let mut scratch = ReplyScratch::new();
    let Some(MergedSnapshot { data, details, .. }) = scratch.read(shared) else {
        return false;
    };
    let duty = details.motor_duty_raw;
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
    let recorder = shared.recorder_status.load() != RecorderStatus::Unavailable;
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
    let mut scratch = ReplyScratch::new();
    let Some(MergedSnapshot { data, details, imu }) = scratch.read(shared) else {
        return false;
    };
    let header =
        realtime_header_from_snapshot(timestamp, recorder_flags, data, details.fatal_error);
    let tail = FloatOutBoyRealtimeTail::new(details.active_alert_mask, details.firmware_fault_code);
    let temperatures = sample_fixed_telemetry(data, telemetry);
    let live = realtime_live_values(details, imu, temperatures);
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
    let mask1 = request.mask1();
    let mask2 = request.mask2();
    let timestamp = now();
    let recorder_flags = shared.data_recorder_flags_lock_free();
    let mut scratch = ReplyScratch::new();
    let Some(MergedSnapshot { data, details, imu }) = scratch.read(shared) else {
        return false;
    };
    let header =
        realtime_header_from_snapshot(timestamp, recorder_flags, data, details.fatal_error);
    let live = selected_live_values(mask1, imu.imu_frequency, details.remote_input);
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

fn selected_live_values(
    mask1: RtMask1,
    frequency: vescpkg_rs::SampleRate,
    remote: SignedRatio,
) -> FloatOutBoyRealtimeLiveValues {
    let mut live = FloatOutBoyRealtimeLiveValues::default();
    if mask1.contains(RtMask1::LOOP_FREQUENCY) {
        live = live.with_control_frequency(frequency);
    }
    if mask1.contains(RtMask1::REMOTE_INPUT) {
        live = live.with_remote_input(remote);
    }
    live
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
