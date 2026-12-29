#[cfg(test)]
use super::FloatOutBoyPackageState;
use super::FloatOutBoyShared;
use crate::package::RideData;
use crate::protocol::{
    FloatOutBoyAllDataLiveValues, FloatOutBoyAllDataRequest, FloatOutBoyRealtimeDataHeader,
    FloatOutBoyRealtimeLiveValues, FloatOutBoyRealtimeSelectedRequest, FloatOutBoyRealtimeTail,
    encode_float_out_boy_all_data_fault_response,
    encode_float_out_boy_get_realtime_data_response_with_remote,
    encode_float_out_boy_info_response, encode_float_out_boy_realtime_data_response_with_runtime,
    encode_float_out_boy_realtime_selected_response,
};
use refloat_protocol::{RtMask1, RtMask2};
use vescpkg_rs::{
    AppDataReply, BatteryVoltage, Firmware, FirmwareFault, FirmwareFaultWireCode, MotorTelemetry,
    Ratio, SignedRatio, SystemInstant,
};

/// Zero-sized capability tag for the `AppData` / Recorder ride telemetry seqlock.
pub(in crate::package) struct RideTelemetryTag;

/// Wait-free snapshot published by Main/Config for `AppData` telemetry and data recorder draining.
#[derive(Debug, Clone, Copy, Default, PartialEq, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct RideTelemetrySnapshot {
    pub(in crate::package) ride_data: RideData,
    pub(in crate::package) motor_duty_raw: Ratio,
    pub(in crate::package) remote_input: SignedRatio,
    pub(in crate::package) atr_accel_diff: f32,
    pub(in crate::package) atr_speed_boost: f32,
    pub(in crate::package) atr_transition_boost:
        crate::protocol::FloatOutBoyRealtimeAtrTransitionBoost,
    pub(in crate::package) firmware_fault_code: FirmwareFaultWireCode,
    pub(in crate::package) fatal_error: bool,
    pub(in crate::package) active_alert_mask: u32,
    pub(in crate::package) balance_reset_epoch: u32,
    pub(in crate::package) beeper_enabled: bool,
}

impl RideTelemetrySnapshot {
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn init_storage_default() -> impl vescpkg_rs::pin_init::Init<
        <Self as vescpkg_rs::SeqlockField>::Storage,
        core::convert::Infallible,
    > {
        vescpkg_rs::pin_init::init_from_closure(
            |slot: vescpkg_rs::pin_init::PinUninit<
                '_,
                <Self as vescpkg_rs::SeqlockField>::Storage,
            >| {
                Ok(
                    slot.init_with_value(<Self as vescpkg_rs::SeqlockField>::new_storage(
                        &Self::default(),
                    )),
                )
            },
        )
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn read_ride_snapshot_into(shared: &FloatOutBoyShared, dst: &mut RideTelemetrySnapshot) -> bool {
    shared.ride_telemetry.read_into(dst)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn read_imu_snapshot_into(
    shared: &FloatOutBoyShared,
    dst: &mut crate::package::imu_callback::ImuToMainTelemetry,
) -> bool {
    shared.imu_to_main.read_into(dst)
}

fn merge_imu_telemetry(
    ride: &mut RideTelemetrySnapshot,
    imu: &crate::package::imu_callback::ImuToMainTelemetry,
) {
    if imu.sample_seq == 0 {
        return;
    }
    ride.ride_data = ride
        .ride_data
        .with_balance_pitch(imu.balance_pitch)
        .with_roll(imu.roll)
        .with_pitch(imu.pitch);
    if imu.applied_balance_reset_epoch == ride.balance_reset_epoch {
        ride.ride_data = ride
            .ride_data
            .with_balance_current(imu.balance_current)
            .with_booster_torque(imu.booster_torque);
    }
}

fn realtime_live_values(
    ride: &RideTelemetrySnapshot,
    imu: &crate::package::imu_callback::ImuToMainTelemetry,
) -> FloatOutBoyRealtimeLiveValues {
    FloatOutBoyRealtimeLiveValues::new(
        imu.imu_elapsed,
        imu.imu_frequency,
        crate::protocol::FloatOutBoyRealtimeControlLatency::from_milliseconds(
            imu.latency_excess_ms,
        ),
        ride.remote_input,
        crate::protocol::FloatOutBoyRealtimeAtrAccelerationDiff::from_erpm_delta(
            ride.atr_accel_diff,
        ),
        crate::protocol::FloatOutBoyRealtimeAtrSpeedBoost::from_units(ride.atr_speed_boost),
        ride.atr_transition_boost,
        crate::protocol::FloatOutBoyRealtimeMotorTemperatures::default(),
    )
}

fn sample_telemetry(
    payloads: &mut RideData,
    telemetry: &impl MotorTelemetry,
    mask1: RtMask1,
    mask2: RtMask2,
) -> FloatOutBoyAllDataLiveValues {
    let mut live = FloatOutBoyAllDataLiveValues::default();
    if mask1.contains(RtMask1::BATTERY_VOLTAGE) {
        *payloads = payloads
            .with_motor_battery_voltage(BatteryVoltage::new(telemetry.input_voltage().voltage()));
    }
    if mask1.contains(RtMask1::MOSFET_TEMP) {
        live = live.with_temperatures(
            live.temperatures()
                .with_mosfet(telemetry.mosfet_temperature()),
        );
    }
    if mask1.contains(RtMask1::MOTOR_TEMP) {
        live = live.with_temperatures(
            live.temperatures()
                .with_motor(telemetry.motor_temperature()),
        );
    }
    if mask2.contains(RtMask2::DISTANCE_ABS) {
        live = live.with_distance_abs(telemetry.trip_distance());
    }
    if mask2.contains(RtMask2::ODOMETER) {
        live = live.with_odometer(telemetry.odometer());
    }
    if mask2.contains(RtMask2::AMP_HOURS) {
        live = live.with_discharged_charge(telemetry.amp_hours_discharged());
    }
    if mask2.contains(RtMask2::AMP_HOURS_CHARGED) {
        live = live.with_charged_charge(telemetry.amp_hours_charged());
    }
    if mask2.contains(RtMask2::WATT_HOURS) {
        live = live.with_discharged_energy(telemetry.watt_hours_discharged());
    }
    if mask2.contains(RtMask2::WATT_HOURS_CHARGED) {
        live = live.with_charged_energy(telemetry.watt_hours_charged());
    }
    if mask1.contains(RtMask1::BATTERY_SOC) {
        live = live.with_battery_level(telemetry.battery_level());
    }
    if mask2.contains(RtMask2::MOTOR_ID) {
        live = live.with_foc_id_current(
            telemetry
                .d_axis_current()
                .map(|current| vescpkg_rs::MotorCurrent::new(current.current())),
        );
    }
    live
}

// Read snapshots wait-free. Firmware reads, encoding and replies run lock-free.
#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn all_data(
    shared: &FloatOutBoyShared,
    telemetry: &impl MotorTelemetry,
    reply: &mut AppDataReply<'_>,
    payload: &[u8],
) -> bool {
    let Some(request) = FloatOutBoyAllDataRequest::parse_payload(payload) else {
        return false;
    };
    match telemetry.firmware_fault() {
        FirmwareFault::Unknown => return false,
        FirmwareFault::Active(fault) => {
            return reply
                .write_bytes(
                    encode_float_out_boy_all_data_fault_response(fault.wire_code()).as_bytes(),
                )
                .is_ok();
        }
        FirmwareFault::None => {}
    }
    let mode = request.mode();
    let mut mask1 = RtMask1::BATTERY_VOLTAGE;
    let mut mask2 = RtMask2::MOTOR_ID;
    if mode.includes_mode2() {
        mask1 |= RtMask1::MOSFET_TEMP | RtMask1::MOTOR_TEMP;
        mask2 |= RtMask2::DISTANCE_ABS;
    }
    if mode.includes_mode3() {
        mask1 |= RtMask1::BATTERY_SOC;
        mask2 |= RtMask2::ODOMETER
            | RtMask2::AMP_HOURS
            | RtMask2::AMP_HOURS_CHARGED
            | RtMask2::WATT_HOURS
            | RtMask2::WATT_HOURS_CHARGED;
    }
    let mut snapshot = RideTelemetrySnapshot::default();
    let mut imu = crate::package::imu_callback::ImuToMainTelemetry::default();
    if !read_ride_snapshot_into(shared, &mut snapshot) || !read_imu_snapshot_into(shared, &mut imu)
    {
        return false;
    }
    merge_imu_telemetry(&mut snapshot, &imu);
    let duty = snapshot.motor_duty_raw;
    let live = sample_telemetry(&mut snapshot.ride_data, telemetry, mask1, mask2);
    // Command 10 reports raw duty and leaves the last beep reason intact.
    snapshot
        .ride_data
        .set_duty_cycle(vescpkg_rs::DutyCycle::new(SignedRatio::clamped(
            duty.as_ratio(),
        )));
    reply
        .write_bytes(snapshot.ride_data.encode_response(live, request).as_bytes())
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
    let recorder = shared.recorder_capable.is_set();
    let flags = shared.runtime_flags();
    let (mode, internal) = (flags.hardware_led_mode_id(), flags.internal_leds_capable());
    let response = encode_float_out_boy_info_response(payload, mode, internal, recorder, gnss);
    reply.write_bytes(response.as_bytes()).is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn legacy_realtime(
    shared: &FloatOutBoyShared,
    reply: &mut AppDataReply<'_>,
) -> bool {
    let mut snapshot = RideTelemetrySnapshot::default();
    if !read_ride_snapshot_into(shared, &mut snapshot) {
        return false;
    }
    reply
        .write_bytes(
            &encode_float_out_boy_get_realtime_data_response_with_remote(
                &snapshot.ride_data,
                snapshot.remote_input,
                snapshot.atr_accel_diff,
            ),
        )
        .is_ok()
}

// Keep the ID table on this command's stack frame.
#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn realtime_ids(reply: &mut AppDataReply<'_>) -> bool {
    reply
        .write_bytes(&crate::protocol::encode_float_out_boy_realtime_data_ids_response())
        .is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn realtime_data(
    shared: &FloatOutBoyShared,
    telemetry: &impl MotorTelemetry,
    reply: &mut AppDataReply<'_>,
    now: &mut impl FnMut() -> SystemInstant,
) -> bool {
    let timestamp = now();
    let recorder_flags = shared.data_recorder_flags_lock_free();
    let mut snapshot = RideTelemetrySnapshot::default();
    let mut imu = crate::package::imu_callback::ImuToMainTelemetry::default();
    if !read_ride_snapshot_into(shared, &mut snapshot) || !read_imu_snapshot_into(shared, &mut imu)
    {
        return false;
    }
    merge_imu_telemetry(&mut snapshot, &imu);
    let header = realtime_header_from_snapshot(timestamp, recorder_flags, &snapshot);
    let tail =
        FloatOutBoyRealtimeTail::new(snapshot.active_alert_mask, snapshot.firmware_fault_code);
    let live = realtime_live_values(&snapshot, &imu);
    let sampled = sample_telemetry(
        &mut snapshot.ride_data,
        telemetry,
        RtMask1::BATTERY_VOLTAGE | RtMask1::MOSFET_TEMP | RtMask1::MOTOR_TEMP,
        RtMask2::empty(),
    );
    let packet = encode_float_out_boy_realtime_data_response_with_runtime(
        &snapshot.ride_data,
        header,
        tail,
        live.with_temperatures(sampled.temperatures()),
    );
    reply.write_bytes(packet.as_bytes()).is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn realtime_header_from_snapshot(
    timestamp: SystemInstant,
    recorder_flags: crate::protocol::FloatOutBoyDataRecorderFlags,
    snapshot: &RideTelemetrySnapshot,
) -> FloatOutBoyRealtimeDataHeader {
    FloatOutBoyRealtimeDataHeader::new(
        timestamp,
        snapshot.ride_data.ride_state(),
        snapshot.ride_data.footpad().state(),
        snapshot.ride_data.beep_reason(),
    )
    .with_fatal_error(snapshot.fatal_error)
    .with_data_recorder(recorder_flags)
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn realtime_selected(
    shared: &FloatOutBoyShared,
    fw: Firmware,
    telemetry: &impl MotorTelemetry,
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
    let mut snapshot = RideTelemetrySnapshot::default();
    let mut imu = crate::package::imu_callback::ImuToMainTelemetry::default();
    if !read_ride_snapshot_into(shared, &mut snapshot) || !read_imu_snapshot_into(shared, &mut imu)
    {
        return false;
    }
    merge_imu_telemetry(&mut snapshot, &imu);
    let header = realtime_header_from_snapshot(timestamp, recorder_flags, &snapshot);
    let mask = RtMask1::from_bits_retain(request.mask1());
    let mut live = FloatOutBoyRealtimeLiveValues::default();
    if mask.contains(RtMask1::LOOP_FREQUENCY) {
        live = live.with_control_frequency(imu.imu_frequency);
    }
    if mask.contains(RtMask1::REMOTE_INPUT) {
        live = live.with_remote_input(snapshot.remote_input);
    }
    let sampled = sample_telemetry(&mut snapshot.ride_data, telemetry, mask1, mask2);
    write_selected_realtime_reply(
        request,
        &snapshot.ride_data,
        sampled,
        header,
        live,
        gnss,
        reply,
    )
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn write_selected_realtime_reply(
    request: FloatOutBoyRealtimeSelectedRequest,
    payloads: &RideData,
    sampled: FloatOutBoyAllDataLiveValues,
    header: FloatOutBoyRealtimeDataHeader,
    live: FloatOutBoyRealtimeLiveValues,
    gnss: Option<vescpkg_rs::GnssSnapshot>,
    reply: &mut AppDataReply<'_>,
) -> bool {
    let packet = encode_float_out_boy_realtime_selected_response(
        request, payloads, sampled, header, live, gnss,
    );
    reply.write_bytes(packet.as_bytes()).is_ok()
}

#[cfg(test)]
impl FloatOutBoyPackageState {
    fn selected_live_values(
        &self,
        request: FloatOutBoyRealtimeSelectedRequest,
    ) -> FloatOutBoyRealtimeLiveValues {
        let mask = RtMask1::from_bits_retain(request.mask1());
        let mut live_values = FloatOutBoyRealtimeLiveValues::default();
        if mask.contains(RtMask1::LOOP_FREQUENCY) {
            live_values = live_values.with_control_frequency(self.imu_frequency);
        }
        if mask.contains(RtMask1::REMOTE_INPUT) {
            live_values = live_values.with_remote_input(self.remote_control.input());
        }
        live_values
    }
}

#[cfg(test)]
mod tests;
