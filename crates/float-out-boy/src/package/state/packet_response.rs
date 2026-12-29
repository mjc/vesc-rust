use super::FloatOutBoyPackageState;
use crate::protocol::{
    FloatOutBoyAllDataPayloads, FloatOutBoyAllDataRequest, FloatOutBoyRealtimeDataHeader,
    FloatOutBoyRealtimeLiveValues, FloatOutBoyRealtimeMotorTemperatures,
    FloatOutBoyRealtimeSelectedRequest, FloatOutBoyRealtimeTail,
    encode_float_out_boy_get_realtime_data_response_with_remote,
    encode_float_out_boy_info_response, encode_float_out_boy_realtime_data_ids_response,
    encode_float_out_boy_realtime_data_response_with_runtime,
    encode_float_out_boy_realtime_selected_response,
};
use refloat_protocol::{RtMask1, RtMask2};
use vescpkg_rs::{
    AmpHoursCharged, AmpHoursDischarged, BatteryLevel, BatteryVoltage, FirmwareFault,
    FirmwareFaultWireCode, OdometerMeters, SignedRatio, SystemInstant, TripDistance,
    WattHoursCharged, WattHoursDischarged,
};
use vescpkg_rs::{DataRecorderFlags, MotorTelemetry};

#[derive(Clone, Copy)]
pub(in crate::package) struct InfoSnapshot {
    hardware_led_mode_id: u8,
    internal_leds_capable: bool,
    data_recorder_capable: bool,
}

#[derive(Clone, Copy)]
pub(in crate::package) struct LegacyRealtimeSnapshot {
    all_data_payloads: FloatOutBoyAllDataPayloads,
    remote_input: SignedRatio,
    atr_accel_diff: f32,
}

#[derive(Clone, Copy)]
pub(in crate::package) struct RealtimeHeaderSnapshot {
    fatal_error: bool,
    data_recorder: DataRecorderFlags,
}

impl RealtimeHeaderSnapshot {
    fn into_header(
        self,
        payloads: &FloatOutBoyAllDataPayloads,
        timestamp: SystemInstant,
    ) -> FloatOutBoyRealtimeDataHeader {
        FloatOutBoyRealtimeDataHeader::new(
            timestamp,
            payloads.ride_state(),
            payloads.footpad().state(),
            payloads.beep_reason(),
        )
        .with_fatal_error(self.fatal_error)
        .with_data_recorder(self.data_recorder)
    }
}

#[derive(Clone, Copy)]
pub(in crate::package) struct RealtimeDataSnapshot {
    all_data_payloads: FloatOutBoyAllDataPayloads,
    header: RealtimeHeaderSnapshot,
    tail: FloatOutBoyRealtimeTail,
    live_values: FloatOutBoyRealtimeLiveValues,
}

#[derive(Clone, Copy)]
pub(in crate::package) struct RealtimeSelectedSnapshot {
    all_data_payloads: FloatOutBoyAllDataPayloads,
    header: RealtimeHeaderSnapshot,
    live_values: FloatOutBoyRealtimeLiveValues,
}

#[derive(Clone, Copy)]
pub(in crate::package) struct RuntimeAllDataTelemetrySnapshot {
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

impl RuntimeAllDataTelemetrySnapshot {
    pub(in crate::package) fn sample_realtime(telemetry: &impl MotorTelemetry) -> Self {
        Self::sample(
            telemetry,
            RtMask1::BATTERY_VOLTAGE | RtMask1::MOSFET_TEMP | RtMask1::MOTOR_TEMP,
            RtMask2::empty(),
        )
    }

    pub(in crate::package) fn sample_selected(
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

pub(in crate::package) enum AllDataQueryPlan {
    Invalid,
    Fault(FirmwareFaultWireCode),
    State(FloatOutBoyAllDataRequest, RuntimeAllDataTelemetrySnapshot),
}

pub(in crate::package) fn prepare_all_data_query(
    telemetry: &impl MotorTelemetry,
    payload: &[u8],
) -> AllDataQueryPlan {
    // C map: `on_command_received` only calls `cmd_send_all_data` for
    // three-byte COMMAND_GET_ALLDATA packets at `third_party/float-out-boy/src/main.c:2212-2218`.
    let request = FloatOutBoyAllDataRequest::parse_payload(payload);
    match (request, telemetry.firmware_fault()) {
        (None, _) | (Some(_), FirmwareFault::Unknown) => AllDataQueryPlan::Invalid,
        (Some(_), FirmwareFault::Active(fault)) => AllDataQueryPlan::Fault(fault.wire_code()),
        // Preserve the fail-closed behavior for an ABI value this SDK
        // cannot safely represent in Float Out Boy's wire format.
        (Some(request), _) => {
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
            AllDataQueryPlan::State(
                request,
                RuntimeAllDataTelemetrySnapshot::sample(telemetry, mask1, mask2),
            )
        }
    }
}

pub(in crate::package) fn reply_info_snapshot(
    snapshot: InfoSnapshot,
    gnss_capable: bool,
    payload: &[u8],
    reply: &mut impl FnMut(&[u8]) -> bool,
) -> bool {
    // C map: `on_command_received` dispatches COMMAND_INFO at
    // `third_party/float-out-boy/src/main.c:2158-2160`; `cmd_info` writes
    // the requested v1 or v2 metadata shape at
    // `third_party/float-out-boy/src/main.c:2070-2139`.
    let response = encode_float_out_boy_info_response(
        payload,
        snapshot.hardware_led_mode_id,
        snapshot.internal_leds_capable,
        snapshot.data_recorder_capable,
        gnss_capable,
    );
    reply(response.as_bytes())
}

pub(in crate::package) fn reply_realtime_data_ids(reply: &mut impl FnMut(&[u8]) -> bool) -> bool {
    // C map: `on_command_received` dispatches realtime-data IDs at
    // `third_party/float-out-boy/src/main.c:2275-2277`; `cmd_realtime_data_ids`
    // sends the counted ID table at `third_party/float-out-boy/src/main.c:1876-1901`.
    // Keep the response as callback-local bytes like upstream's stack buffer.
    reply(&encode_float_out_boy_realtime_data_ids_response())
}

pub(in crate::package) fn reply_legacy_realtime_data(
    snapshot: LegacyRealtimeSnapshot,
    reply: &mut impl FnMut(&[u8]) -> bool,
) -> bool {
    // C map: `on_command_received` dispatches legacy `COMMAND_GET_RTDATA` at
    // `third_party/float-out-boy/src/main.c:2162-2164`.
    reply(
        &encode_float_out_boy_get_realtime_data_response_with_remote(
            &snapshot.all_data_payloads,
            snapshot.remote_input,
            snapshot.atr_accel_diff,
        ),
    )
}

pub(in crate::package) fn reply_realtime_data(
    mut snapshot: RealtimeDataSnapshot,
    telemetry: RuntimeAllDataTelemetrySnapshot,
    timestamp: SystemInstant,
    reply: &mut impl FnMut(&[u8]) -> bool,
) -> bool {
    telemetry.apply_in_place(&mut snapshot.all_data_payloads);
    // Float Out Boy's main loop updates `d->time.now` before app-data reads it
    // in `cmd_realtime_data` at `third_party/float-out-boy/src/main.c:1931`.
    let header = snapshot
        .header
        .into_header(&snapshot.all_data_payloads, timestamp);
    reply(
        encode_float_out_boy_realtime_data_response_with_runtime(
            &snapshot.all_data_payloads,
            header,
            snapshot.tail,
            snapshot.live_values,
        )
        .as_bytes(),
    )
}

pub(in crate::package) fn reply_realtime_selected(
    request: FloatOutBoyRealtimeSelectedRequest,
    mut snapshot: RealtimeSelectedSnapshot,
    telemetry: RuntimeAllDataTelemetrySnapshot,
    gnss: Option<vescpkg_rs::GnssSnapshot>,
    timestamp: SystemInstant,
    reply: &mut impl FnMut(&[u8]) -> bool,
) -> bool {
    telemetry.apply_in_place(&mut snapshot.all_data_payloads);
    let header = snapshot
        .header
        .into_header(&snapshot.all_data_payloads, timestamp);
    reply(
        encode_float_out_boy_realtime_selected_response(
            request,
            &snapshot.all_data_payloads,
            header,
            snapshot.live_values,
            gnss,
        )
        .as_bytes(),
    )
}

pub(in crate::package) fn reply_all_data(
    request: FloatOutBoyAllDataRequest,
    mut all_data_payloads: FloatOutBoyAllDataPayloads,
    motor_duty_raw: vescpkg_rs::Ratio,
    telemetry: RuntimeAllDataTelemetrySnapshot,
    reply: &mut impl FnMut(&[u8]) -> bool,
) -> bool {
    telemetry.apply_in_place(&mut all_data_payloads);
    // Refloat `cmd_send_all_data` encodes unfiltered `d->motor.duty_raw * 100 + 128`.
    all_data_payloads.set_duty_cycle(vescpkg_rs::DutyCycle::new(SignedRatio::clamped(
        motor_duty_raw.as_ratio(),
    )));
    // Refloat commit 98bfe765 keeps the last reason available to
    // later command-7 readers after its active condition ends.
    reply(all_data_payloads.encode_response(request).as_bytes())
}

impl FloatOutBoyPackageState {
    fn realtime_header_snapshot(&self) -> RealtimeHeaderSnapshot {
        RealtimeHeaderSnapshot {
            fatal_error: self.alert_tracker.fatal_error(),
            data_recorder: self.data_recorder.available_flags(),
        }
    }

    pub(in crate::package) fn info_snapshot(&self) -> InfoSnapshot {
        InfoSnapshot {
            hardware_led_mode_id: self.serialized_config.hardware_led_mode().id(),
            internal_leds_capable: self.internal_leds_capable(),
            data_recorder_capable: self.data_recorder.has_capability(),
        }
    }

    pub(in crate::package) fn legacy_realtime_snapshot(&self) -> LegacyRealtimeSnapshot {
        LegacyRealtimeSnapshot {
            all_data_payloads: self.all_data_payloads,
            remote_input: self.remote_control.input(),
            atr_accel_diff: self.ride_modifiers.atr_accel_diff(),
        }
    }

    pub(in crate::package) fn realtime_data_snapshot(&self) -> RealtimeDataSnapshot {
        RealtimeDataSnapshot {
            all_data_payloads: self.all_data_payloads,
            header: self.realtime_header_snapshot(),
            tail: FloatOutBoyRealtimeTail::new(
                self.alert_tracker.active_alert_mask(),
                self.alert_tracker.firmware_fault_code(),
            ),
            live_values: Self::realtime_live_values(
                &self.frequency_trackers.imu,
                self.latency_tracker,
                &self.remote_control,
                &self.ride_modifiers,
            ),
        }
    }

    pub(in crate::package) fn realtime_selected_snapshot(
        &self,
        request: FloatOutBoyRealtimeSelectedRequest,
    ) -> RealtimeSelectedSnapshot {
        let mask = RtMask1::from_bits_retain(request.mask1());
        let mut live_values = FloatOutBoyRealtimeLiveValues::default();
        if mask.contains(RtMask1::LOOP_FREQUENCY) {
            live_values =
                live_values.with_control_frequency(self.frequency_trackers.imu.frequency());
        }
        if mask.contains(RtMask1::REMOTE_INPUT) {
            live_values = live_values.with_remote_input(self.remote_control.input());
        }
        RealtimeSelectedSnapshot {
            all_data_payloads: self.all_data_payloads,
            header: self.realtime_header_snapshot(),
            live_values,
        }
    }
}

#[cfg(test)]
mod tests;
