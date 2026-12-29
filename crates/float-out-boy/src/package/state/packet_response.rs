use super::FloatOutBoyPackageState;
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
    AppDataReply, BatteryVoltage, FirmwareFault, MotorTelemetry, SignedRatio,
    StatefulCallbackContext, SystemInstant,
};

fn sample_telemetry(
    mut payloads: RideData,
    telemetry: &impl MotorTelemetry,
    mask1: RtMask1,
    mask2: RtMask2,
) -> (RideData, FloatOutBoyAllDataLiveValues) {
    let mut live = FloatOutBoyAllDataLiveValues::default();
    if mask1.contains(RtMask1::BATTERY_VOLTAGE) {
        payloads = payloads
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
    (payloads, live)
}

// Copy the shared state once. Firmware reads, encoding and replies run outside the lock.
#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn all_data(
    context: &mut StatefulCallbackContext<'_, FloatOutBoyPackageState>,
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
                .write(encode_float_out_boy_all_data_fault_response(fault.wire_code()).as_bytes())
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
    let (payloads, duty) =
        context.with_state(|state| (state.all_data_payloads, state.motor_duty_raw));
    let (mut payloads, live) = sample_telemetry(payloads, telemetry, mask1, mask2);
    // Command 10 reports raw duty and leaves the last beep reason intact.
    payloads.set_duty_cycle(vescpkg_rs::DutyCycle::new(SignedRatio::clamped(
        duty.as_ratio(),
    )));
    reply
        .write(payloads.encode_response(live, request).as_bytes())
        .is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn info(
    context: &mut StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    reply: &mut AppDataReply<'_>,
    payload: &[u8],
) -> bool {
    let gnss = context
        .firmware()
        .gnss()
        .snapshot()
        .is_ok_and(|sample| sample.sample_time() != vescpkg_rs::SampleTime::Unavailable);
    let recorder = context
        .with_shared_state(super::FloatOutBoySharedState::data_recorder_capable)
        .unwrap_or(false);
    let (mode, internal) = context.with_state(|state| {
        (
            state.serialized_config.hardware_led_mode().id(),
            state.internal_leds_capable(),
        )
    });
    let response = encode_float_out_boy_info_response(payload, mode, internal, recorder, gnss);
    reply.write(response.as_bytes()).is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn legacy_realtime(
    context: &mut StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    reply: &mut AppDataReply<'_>,
) -> bool {
    let (payloads, remote, accel_diff) = context.with_state(|state| {
        (
            state.all_data_payloads,
            state.remote_control.input(),
            state.ride_modifiers.atr_accel_diff(),
        )
    });
    reply
        .write(
            &encode_float_out_boy_get_realtime_data_response_with_remote(
                &payloads, remote, accel_diff,
            ),
        )
        .is_ok()
}

// Keep the ID table on this command's stack frame.
#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn realtime_ids(reply: &mut AppDataReply<'_>) -> bool {
    reply
        .write(&crate::protocol::encode_float_out_boy_realtime_data_ids_response())
        .is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn realtime_data(
    context: &mut StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    telemetry: &impl MotorTelemetry,
    reply: &mut AppDataReply<'_>,
    now: &mut impl FnMut() -> SystemInstant,
) -> bool {
    let timestamp = now();
    let recorder_flags = context
        .with_shared_state(super::FloatOutBoySharedState::data_recorder_flags)
        .unwrap_or_default();
    let (payloads, header, tail, live) = context.with_state(|state| {
        (
            state.all_data_payloads,
            state.realtime_header(timestamp, recorder_flags),
            FloatOutBoyRealtimeTail::new(
                state.alert_tracker.active_alert_mask(),
                state.alert_tracker.firmware_fault_code(),
            ),
            FloatOutBoyPackageState::realtime_live_values(
                &state.frequency_trackers.imu,
                state.latency_tracker,
                &state.remote_control,
                &state.ride_modifiers,
            ),
        )
    });
    let (payloads, sampled) = sample_telemetry(
        payloads,
        telemetry,
        RtMask1::BATTERY_VOLTAGE | RtMask1::MOSFET_TEMP | RtMask1::MOTOR_TEMP,
        RtMask2::empty(),
    );
    let packet = encode_float_out_boy_realtime_data_response_with_runtime(
        &payloads,
        header,
        tail,
        live.with_temperatures(sampled.temperatures()),
    );
    reply.write(packet.as_bytes()).is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(in crate::package) fn realtime_selected(
    context: &mut StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    telemetry: &impl MotorTelemetry,
    reply: &mut AppDataReply<'_>,
    payload: &[u8],
    now: &mut impl FnMut() -> SystemInstant,
) -> bool {
    let Some(request) = FloatOutBoyRealtimeSelectedRequest::parse(payload) else {
        return false;
    };
    let gnss = if request.selects_gnss() {
        let Ok(snapshot) = context.firmware().gnss().snapshot() else {
            return false;
        };
        Some(snapshot)
    } else {
        None
    };
    let mask1 = RtMask1::from_bits_retain(request.mask1());
    let mask2 = RtMask2::from_bits_retain(request.mask2());
    let timestamp = now();
    let recorder_flags = context
        .with_shared_state(super::FloatOutBoySharedState::data_recorder_flags)
        .unwrap_or_default();
    let (payloads, header, live) = context.with_state(|state| {
        (
            state.all_data_payloads,
            state.realtime_header(timestamp, recorder_flags),
            state.selected_live_values(request),
        )
    });
    let (payloads, sampled) = sample_telemetry(payloads, telemetry, mask1, mask2);
    let packet = encode_float_out_boy_realtime_selected_response(
        request, &payloads, sampled, header, live, gnss,
    );
    reply.write(packet.as_bytes()).is_ok()
}

impl FloatOutBoyPackageState {
    fn realtime_header(
        &self,
        timestamp: SystemInstant,
        recorder_flags: crate::protocol::FloatOutBoyDataRecorderFlags,
    ) -> FloatOutBoyRealtimeDataHeader {
        let payloads = &self.all_data_payloads;
        FloatOutBoyRealtimeDataHeader::new(
            timestamp,
            payloads.ride_state(),
            payloads.footpad().state(),
            payloads.beep_reason(),
        )
        .with_fatal_error(self.alert_tracker.fatal_error())
        .with_data_recorder(recorder_flags)
    }

    fn selected_live_values(
        &self,
        request: FloatOutBoyRealtimeSelectedRequest,
    ) -> FloatOutBoyRealtimeLiveValues {
        let mask = RtMask1::from_bits_retain(request.mask1());
        let mut live_values = FloatOutBoyRealtimeLiveValues::default();
        if mask.contains(RtMask1::LOOP_FREQUENCY) {
            live_values =
                live_values.with_control_frequency(self.frequency_trackers.imu.frequency());
        }
        if mask.contains(RtMask1::REMOTE_INPUT) {
            live_values = live_values.with_remote_input(self.remote_control.input());
        }
        live_values
    }
}

#[cfg(test)]
mod tests;
