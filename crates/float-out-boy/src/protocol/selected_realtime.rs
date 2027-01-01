//! Float Out Boy cutoff command 33 mask-selected realtime encoding.

use super::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand, FloatOutBoyRealtimeDataHeader,
    FloatOutBoyRealtimeDataItem, FloatOutBoyRealtimeLiveValues, FloatOutBoyRealtimePrecision,
    FloatOutBoyRealtimeSelectedData, realtime_value,
};
use crate::package::RideData;
use refloat_protocol::{RtMask1, RtMask2};
use vesc_protocol::buffer::{BeWriter, CursorError};
use vescpkg_rs::{FirmwareMotorTelemetry, GnssSnapshot, VescMessage};

/// Exact maximum size of the cutoff's currently selectable response fields.
#[cfg(test)]
pub const FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY: usize = 188;

// Command 33 packs the numeric fields from mask 1 bit 6, then mask 2 bit 0.
// Read firmware-backed values only when their bit is selected.
enum SelectedValue {
    Realtime(FloatOutBoyRealtimeDataItem),
    Voltage,
    BatterySoc,
    MosfetTemp,
    MotorTemp,
    Odometer,
    Distance,
    ChargeVoltage,
    ChargeCurrent,
    AmpHours,
    AmpHoursCharged,
    WattHours,
    WattHoursCharged,
    MotorId,
}

const MASK1_VALUES: [SelectedValue; 25] = {
    use FloatOutBoyRealtimeDataItem as Item;
    use SelectedValue::{BatterySoc, MosfetTemp, MotorTemp, Realtime, Voltage};
    [
        Realtime(Item::MotorSpeed),
        Realtime(Item::MotorErpm),
        Realtime(Item::MotorCurrent),
        Realtime(Item::MotorDirectionalCurrent),
        Realtime(Item::MotorFilteredCurrent),
        Realtime(Item::MotorDutyCycle),
        Voltage,
        Realtime(Item::MotorBatteryCurrent),
        BatterySoc,
        MosfetTemp,
        MotorTemp,
        Realtime(Item::ImuPitch),
        Realtime(Item::ImuBalancePitch),
        Realtime(Item::ImuRoll),
        Realtime(Item::FootpadAdc1),
        Realtime(Item::FootpadAdc2),
        Realtime(Item::RemoteInput),
        Realtime(Item::Setpoint),
        Realtime(Item::AtrSetpoint),
        Realtime(Item::BrakeTiltSetpoint),
        Realtime(Item::TorqueTiltSetpoint),
        Realtime(Item::TurnTiltSetpoint),
        Realtime(Item::RemoteSetpoint),
        Realtime(Item::BalanceCurrent),
        Realtime(Item::ControlFrequency),
    ]
};

const MASK2_VALUES: [SelectedValue; 9] = [
    SelectedValue::Odometer,
    SelectedValue::Distance,
    SelectedValue::ChargeVoltage,
    SelectedValue::ChargeCurrent,
    SelectedValue::AmpHours,
    SelectedValue::AmpHoursCharged,
    SelectedValue::WattHours,
    SelectedValue::WattHoursCharged,
    SelectedValue::MotorId,
];

#[derive(VescMessage)]
#[vesc_message(prefix = [FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand::RealtimeData.id()])]
struct SelectedHeader {
    control_flags: u8,
    mask1: u32,
    mask2: u32,
    timestamp: u32,
}

/// Encode one cutoff command 33 response directly into `out`.
///
/// # Errors
///
/// Returns [`CursorError`] when `out` cannot hold the encoded response.
pub(crate) fn encode_float_out_boy_realtime_selected_response_into(
    selected: &FloatOutBoyRealtimeSelectedData,
    payloads: &RideData,
    telemetry: FirmwareMotorTelemetry,
    header: &FloatOutBoyRealtimeDataHeader,
    live: &FloatOutBoyRealtimeLiveValues,
    out: &mut [u8],
) -> Result<usize, CursorError> {
    let request = selected.request();
    let error = CursorError::new(out.len(), SelectedHeader::WIRE_LEN);
    let (prefix, body) = out
        .split_first_chunk_mut::<{ SelectedHeader::WIRE_LEN }>()
        .ok_or(error)?;
    SelectedHeader {
        control_flags: request.control_flags(),
        mask1: request.mask1().bits(),
        mask2: request.mask2().bits(),
        timestamp: header.timestamp().as_ticks(),
    }
    .encode(prefix)
    .ok_or(error)?;
    let mut writer = BeWriter::new(body);
    let mask = request.mask1();
    let precision = request.precision();
    if mask.contains(RtMask1::EXTRA_FLAGS) {
        writer.write_u8(header.extra_flags_compat())?;
    }
    if mask.contains(RtMask1::STATE_FLAGS) {
        writer.write_u32(header.state_flags_compat())?;
    }
    let first = selected_values(
        mask.bits() >> RtMask1::SPEED.bits().trailing_zeros(),
        &MASK1_VALUES,
    );
    let second = selected_values(request.mask2().bits(), &MASK2_VALUES);
    for field in first.chain(second) {
        let value = match field {
            SelectedValue::Realtime(item) => realtime_value(payloads, *item, live),
            SelectedValue::Voltage => telemetry.input_voltage().voltage().as_volts(),
            SelectedValue::MosfetTemp => telemetry
                .mosfet_temperature()
                .temperature()
                .as_degrees_celsius(),
            SelectedValue::MotorTemp => telemetry
                .motor_temperature()
                .temperature()
                .as_degrees_celsius(),
            SelectedValue::BatterySoc => telemetry.battery_level().as_fraction(),
            SelectedValue::Odometer => {
                writer.write_u32(super::truncating_u64_to_u32(
                    telemetry.odometer().as_meters(),
                ))?;
                continue;
            }
            SelectedValue::Distance => telemetry.trip_distance().distance().as_meters(),
            SelectedValue::ChargeVoltage => payloads.charging_voltage().voltage().as_volts(),
            SelectedValue::ChargeCurrent => payloads.charging_current().current().as_amps(),
            SelectedValue::AmpHours => telemetry.amp_hours_discharged().charge().as_amp_hours(),
            SelectedValue::AmpHoursCharged => telemetry.amp_hours_charged().charge().as_amp_hours(),
            SelectedValue::WattHours => telemetry.watt_hours_discharged().energy().as_watt_hours(),
            SelectedValue::WattHoursCharged => {
                telemetry.watt_hours_charged().energy().as_watt_hours()
            }
            SelectedValue::MotorId => telemetry
                .d_axis_current()
                .map_or(0.0, |current| current.current().as_amps()),
        };
        precision.write(&mut writer, value)?;
    }
    if let Some(gnss) = selected.gnss() {
        append_gnss(&mut writer, request.mask2(), precision, gnss)?;
    }
    Ok(SelectedHeader::WIRE_LEN.wrapping_add(writer.written()))
}

fn append_gnss(
    writer: &mut BeWriter<'_>,
    mask: RtMask2,
    precision: FloatOutBoyRealtimePrecision,
    gnss: &GnssSnapshot,
) -> Result<(), CursorError> {
    enum GnssField {
        Latitude,
        Longitude,
        Altitude,
        Speed,
        Accuracy,
        LastUpdate,
    }
    use GnssField::{Accuracy, Altitude, LastUpdate, Latitude, Longitude, Speed};
    const FIELDS: [GnssField; 6] = [Latitude, Longitude, Altitude, Speed, Accuracy, LastUpdate];
    for field in selected_values(
        mask.bits() >> RtMask2::GNSS_LAT.bits().trailing_zeros(),
        &FIELDS,
    ) {
        match field {
            Latitude => writer.write_u64(gnss.latitude().as_degrees().to_bits()),
            Longitude => writer.write_u64(gnss.longitude().as_degrees().to_bits()),
            Altitude => precision.write(writer, gnss.altitude().as_meters()),
            Speed => precision.write(writer, gnss.speed().as_meters_per_second() * 3.6),
            Accuracy => precision.write(writer, gnss.hdop().as_unitless()),
            LastUpdate => writer.write_u32(gnss.last_update().as_ticks()),
        }?;
    }
    Ok(())
}

// Each group starts at its first wire bit. Pop the lowest set bit to
// preserve wire order. Zero and bits beyond the group end the walk.
fn selected_values<T, const N: usize>(mut bits: u32, fields: &[T; N]) -> impl Iterator<Item = &T> {
    const { assert!(N <= 32) }
    core::iter::from_fn(move || {
        let index = usize::from(bits.trailing_zeros().to_le_bytes()[0]);
        let field = fields.get(index)?;
        bits &= bits.wrapping_sub(1);
        Some(field)
    })
}
