use crate::package::RideData;
use crate::package::imu_callback::ImuToMainTelemetry;
use crate::package::{
    FloatOutBoyShared,
    state::{RecorderStatus, RideTelemetryDetails, RideTelemetrySnapshot},
};
use crate::protocol::{
    FloatOutBoyRealtimeDataHeader, FloatOutBoyRealtimeLiveValues,
    FloatOutBoyRealtimeSelectedRequest, FloatOutBoyRealtimeTail, InfoRequest,
    encode_float_out_boy_all_data_fault_response,
    encode_float_out_boy_get_realtime_data_response_into,
    encode_float_out_boy_realtime_data_response_into,
    encode_float_out_boy_realtime_selected_response_into, encode_info_response,
    write_float_out_boy_realtime_data_ids_response,
};
use core::mem::MaybeUninit;
use vescpkg_rs::{
    AppDataReply, AppDataReplyError, Firmware, FirmwareFault, FirmwareMotorTelemetry, SignedRatio,
    SystemInstant,
};

struct MergedSnapshot<'a> {
    data: &'a mut RideData,
    details: &'a RideTelemetryDetails,
    imu: Option<&'a ImuToMainTelemetry>,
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
        let imu = shared
            .imu_to_main
            .read_into_uninit_checked(&mut self.imu)
            .ok()?;
        let imu = imu.map(|imu| {
            imu.update_ride(data, details.balance_reset_epoch);
            &*imu
        });
        Some(MergedSnapshot { data, details, imu })
    }
}

fn realtime_live_values(
    ride: &RideTelemetryDetails,
    imu: Option<&ImuToMainTelemetry>,
) -> FloatOutBoyRealtimeLiveValues {
    let (imu_elapsed, imu_frequency, latency_excess_ms) = match imu {
        Some(imu) => (imu.imu_elapsed, imu.imu_frequency, imu.latency_excess_ms),
        None => Default::default(),
    };
    FloatOutBoyRealtimeLiveValues::new(
        imu_elapsed,
        imu_frequency,
        latency_excess_ms,
        ride.remote_input,
        ride.atr_accel_diff,
        ride.atr_speed_boost,
        ride.atr_transition_boost,
    )
}

// Read snapshots wait-free. Firmware reads, encoding and replies run lock-free.
#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn all_data(
    shared: &FloatOutBoyShared,
    telemetry: FirmwareMotorTelemetry,
    reply: &mut AppDataReply<'_>,
    mode: u8,
) -> Option<()> {
    match telemetry.firmware_fault() {
        FirmwareFault::Unknown => return None,
        FirmwareFault::Active(fault) => {
            return reply
                .write_bytes(&encode_float_out_boy_all_data_fault_response(
                    fault.wire_code(),
                ))
                .ok();
        }
        FirmwareFault::None => {}
    }
    let mut scratch = ReplyScratch::new();
    let MergedSnapshot { data, details, .. } = scratch.read(shared)?;
    let duty = details.motor_duty_raw;
    // Command 10 reports raw duty and leaves the last beep reason intact.
    data.set_duty_cycle(vescpkg_rs::DutyCycle::new(SignedRatio::clamped(
        duty.as_ratio(),
    )));
    reply
        .write_with_scratch(|buf| {
            data.encode_response_into(telemetry, mode, buf)
                .map_err(|_| AppDataReplyError::PayloadTooLarge)
        })
        .ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn info(
    shared: &FloatOutBoyShared,
    fw: Firmware,
    reply: &mut AppDataReply<'_>,
    payload: &[u8],
) -> bool {
    let request = InfoRequest::parse(payload);
    let (recorder, gnss) = if matches!(request, InfoRequest::V2 { .. }) {
        (
            shared.recorder_status.load() != RecorderStatus::UNAVAILABLE,
            fw.gnss()
                .snapshot()
                .is_ok_and(|sample| sample.sample_time() != vescpkg_rs::SampleTime::Unavailable),
        )
    } else {
        (false, false)
    };
    let flags = shared.runtime_flags();
    let (mode, internal) = (flags.hardware_led_mode_id(), flags.internal_leds_capable());
    reply
        .write_with_scratch(|buf| {
            encode_info_response(request, mode, internal, recorder, gnss, buf)
                .map_err(|_| AppDataReplyError::PayloadTooLarge)
        })
        .is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn legacy_realtime(
    shared: &FloatOutBoyShared,
    reply: &mut AppDataReply<'_>,
) -> Option<()> {
    let mut ride = MaybeUninit::uninit();
    let (data, snapshot) = shared.ride_telemetry.read_into_uninit(&mut ride)?;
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
        .ok()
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
) -> Option<()> {
    let timestamp = now();
    let recorder_flags = shared.data_recorder_flags_lock_free();
    let mut scratch = ReplyScratch::new();
    let MergedSnapshot { data, details, imu } = scratch.read(shared)?;
    let header =
        realtime_header_from_snapshot(timestamp, recorder_flags, data, details.fatal_error);
    let tail = FloatOutBoyRealtimeTail::new(details.active_alert_mask, details.firmware_fault_code);
    let live = realtime_live_values(details, imu);
    reply
        .write_with_scratch(|buf| {
            encode_float_out_boy_realtime_data_response_into(
                data, header, tail, &live, telemetry, buf,
            )
            .map_err(|_| AppDataReplyError::PayloadTooLarge)
        })
        .ok()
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
) -> Option<()> {
    let request = FloatOutBoyRealtimeSelectedRequest::parse(payload)?;
    let selected = request.with_gnss(|| fw.gnss().snapshot().ok())?;
    let timestamp = now();
    let recorder_flags = if request
        .mask1()
        .contains(refloat_protocol::RtMask1::EXTRA_FLAGS)
    {
        shared.data_recorder_flags_lock_free()
    } else {
        crate::protocol::FloatOutBoyDataRecorderFlags::empty()
    };
    let mut scratch = ReplyScratch::new();
    let ride = if request.selects_ride() {
        Some(shared.ride_telemetry.read_into_uninit(&mut scratch.ride)?)
    } else {
        None
    };
    let imu = if request.selects_imu() {
        shared
            .imu_to_main
            .read_into_uninit_checked(&mut scratch.imu)
            .ok()?
    } else {
        None
    };
    let live = FloatOutBoyRealtimeLiveValues::new(
        vescpkg_rs::VescSeconds::ZERO,
        imu.as_ref()
            .map(|frame| frame.imu_frequency)
            .unwrap_or_default(),
        0.0,
        ride.as_ref()
            .map(|(_, details)| details.remote_input)
            .unwrap_or_default(),
        0.0,
        0.0,
        0.0,
    );
    let ride = ride.map(|(data, details)| {
        if let Some(frame) = imu {
            frame.update_ride(data, details.balance_reset_epoch);
        }
        let header =
            realtime_header_from_snapshot(timestamp, recorder_flags, data, details.fatal_error);
        (&*data, header)
    });
    reply
        .write_with_scratch(|buf| {
            encode_float_out_boy_realtime_selected_response_into(
                &selected,
                timestamp,
                recorder_flags,
                ride,
                telemetry,
                &live,
                buf,
            )
            .map_err(|_| AppDataReplyError::PayloadTooLarge)
        })
        .ok()
}

#[cfg(test)]
mod tests;
