use super::FloatOutBoyPackageState;
use crate::protocol::{
    FloatOutBoyAllDataPayloads, FloatOutBoyAllDataRequest, FloatOutBoyRealtimeDataHeader,
    FloatOutBoyRealtimeLiveValues, FloatOutBoyRealtimeMotorTemperatures,
    FloatOutBoyRealtimeSelectedRequest, FloatOutBoyRealtimeTail,
    encode_float_out_boy_all_data_fault_response,
    encode_float_out_boy_get_realtime_data_response_with_remote,
    encode_float_out_boy_info_response, encode_float_out_boy_realtime_data_response_with_runtime,
    encode_float_out_boy_realtime_selected_response,
};
use refloat_protocol::{RtMask1, RtMask2};
use vescpkg_rs::{
    AmpHoursCharged, AmpHoursDischarged, BatteryLevel, BatteryVoltage, FirmwareFault,
    OdometerMeters, SignedRatio, SystemInstant, TripDistance, WattHoursCharged,
    WattHoursDischarged,
};
use vescpkg_rs::{AppDataReply, MotorTelemetry, StatefulCallbackContext};

struct TelemetrySample {
    motor_battery_voltage: Option<BatteryVoltage>,
    distance_abs: Option<TripDistance>,
    mosfet_temperature: Option<vescpkg_rs::MosfetTemperature>,
    motor_temperature: Option<vescpkg_rs::MotorTemperature>,
    odometer: Option<OdometerMeters>,
    discharged_charge: Option<AmpHoursDischarged>,
    charged_charge: Option<AmpHoursCharged>,
    discharged_energy: Option<WattHoursDischarged>,
    charged_energy: Option<WattHoursCharged>,
    battery_level: Option<BatteryLevel>,
}

impl TelemetrySample {
    fn sample_realtime(telemetry: &impl MotorTelemetry) -> Self {
        Self::sample(
            telemetry,
            RtMask1::BATTERY_VOLTAGE | RtMask1::MOSFET_TEMP | RtMask1::MOTOR_TEMP,
            RtMask2::empty(),
        )
    }

    fn sample_selected(
        telemetry: &impl MotorTelemetry,
        request: FloatOutBoyRealtimeSelectedRequest,
    ) -> Self {
        Self::sample(
            telemetry,
            RtMask1::from_bits_retain(request.mask1()),
            RtMask2::from_bits_retain(request.mask2()),
        )
    }

    fn sample(telemetry: &impl MotorTelemetry, mask1: RtMask1, mask2: RtMask2) -> Self {
        Self {
            motor_battery_voltage: mask1
                .contains(RtMask1::BATTERY_VOLTAGE)
                .then(|| BatteryVoltage::new(telemetry.input_voltage().voltage())),
            distance_abs: mask2
                .contains(RtMask2::DISTANCE_ABS)
                .then(|| telemetry.trip_distance()),
            mosfet_temperature: mask1
                .contains(RtMask1::MOSFET_TEMP)
                .then(|| telemetry.mosfet_temperature()),
            motor_temperature: mask1
                .contains(RtMask1::MOTOR_TEMP)
                .then(|| telemetry.motor_temperature()),
            odometer: mask2
                .contains(RtMask2::ODOMETER)
                .then(|| telemetry.odometer()),
            discharged_charge: mask2
                .contains(RtMask2::AMP_HOURS)
                .then(|| telemetry.amp_hours_discharged()),
            charged_charge: mask2
                .contains(RtMask2::AMP_HOURS_CHARGED)
                .then(|| telemetry.amp_hours_charged()),
            discharged_energy: mask2
                .contains(RtMask2::WATT_HOURS)
                .then(|| telemetry.watt_hours_discharged()),
            charged_energy: mask2
                .contains(RtMask2::WATT_HOURS_CHARGED)
                .then(|| telemetry.watt_hours_charged()),
            battery_level: mask1
                .contains(RtMask1::BATTERY_SOC)
                .then(|| telemetry.battery_level()),
        }
    }

    fn apply_in_place(self, payloads: &mut FloatOutBoyAllDataPayloads) {
        if let Some(voltage) = self.motor_battery_voltage {
            payloads.set_motor_battery_voltage(voltage);
        }
        if self.mosfet_temperature.is_some() || self.motor_temperature.is_some() {
            // C map: mode >= 2 samples slower telemetry fields at
            // `third_party/float-out-boy/src/main.c:1373-1379`.
            let temperatures = payloads.temperatures();
            let temperatures = FloatOutBoyRealtimeMotorTemperatures::new(
                self.mosfet_temperature.unwrap_or(temperatures.mosfet()),
                self.motor_temperature.unwrap_or(temperatures.motor()),
            );
            payloads.set_mode2_telemetry(
                self.distance_abs.unwrap_or_else(|| payloads.distance_abs()),
                temperatures,
            );
        } else if let Some(distance_abs) = self.distance_abs {
            payloads.set_mode2_telemetry(distance_abs, payloads.temperatures());
        }
        if self.odometer.is_some()
            || self.discharged_charge.is_some()
            || self.charged_charge.is_some()
            || self.discharged_energy.is_some()
            || self.charged_energy.is_some()
            || self.battery_level.is_some()
        {
            // C map: mode >= 3 appends ride totals at
            // `third_party/float-out-boy/src/main.c:1381-1389`.
            payloads.set_mode3_telemetry(
                self.odometer.unwrap_or(payloads.odometer()),
                self.discharged_charge
                    .unwrap_or(payloads.discharged_charge()),
                self.charged_charge.unwrap_or(payloads.charged_charge()),
                self.discharged_energy
                    .unwrap_or(payloads.discharged_energy()),
                self.charged_energy.unwrap_or(payloads.charged_energy()),
                self.battery_level.unwrap_or(payloads.battery_level()),
            );
        }
    }
}

// Sample firmware before taking the state lock. Each query copies its inputs
// in one read and does the encoding and reply after releasing the lock.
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
    let mut mask2 = RtMask2::empty();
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
    let sampled = TelemetrySample::sample(telemetry, mask1, mask2);
    let (mut payloads, duty) =
        context.with_state(|state| (state.all_data_payloads, state.motor_duty_raw));
    sampled.apply_in_place(&mut payloads);
    // Command 7 reports raw duty and leaves the last beep reason intact.
    payloads.set_duty_cycle(vescpkg_rs::DutyCycle::new(SignedRatio::clamped(
        duty.as_ratio(),
    )));
    reply
        .write(payloads.encode_response(request).as_bytes())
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
    let (mode, internal, recorder) = context.with_state(|state| {
        (
            state.serialized_config.hardware_led_mode().id(),
            state.internal_leds_capable(),
            state.data_recorder.has_capability(),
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
    let sampled = TelemetrySample::sample_realtime(telemetry);
    let timestamp = now();
    let (mut payloads, header, tail, live) = context.with_state(|state| {
        (
            state.all_data_payloads,
            state.realtime_header(timestamp),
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
    sampled.apply_in_place(&mut payloads);
    let packet =
        encode_float_out_boy_realtime_data_response_with_runtime(&payloads, header, tail, live);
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
    let sampled = TelemetrySample::sample_selected(telemetry, request);
    let timestamp = now();
    let (mut payloads, header, live) = context.with_state(|state| {
        (
            state.all_data_payloads,
            state.realtime_header(timestamp),
            state.selected_live_values(request),
        )
    });
    sampled.apply_in_place(&mut payloads);
    let packet =
        encode_float_out_boy_realtime_selected_response(request, &payloads, header, live, gnss);
    reply.write(packet.as_bytes()).is_ok()
}

impl FloatOutBoyPackageState {
    fn realtime_header(&self, timestamp: SystemInstant) -> FloatOutBoyRealtimeDataHeader {
        let payloads = &self.all_data_payloads;
        FloatOutBoyRealtimeDataHeader::new(
            timestamp,
            payloads.ride_state(),
            payloads.footpad().state(),
            payloads.beep_reason(),
        )
        .with_fatal_error(self.alert_tracker.fatal_error())
        .with_data_recorder(self.data_recorder.available_flags())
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
