//! Float Out Boy cutoff command 33 mask-selected realtime encoding.

use super::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand, FloatOutBoyRealtimeDataHeader,
    FloatOutBoyRealtimeDataItem, FloatOutBoyRealtimeLiveValues, FloatOutBoyRealtimePrecision,
    FloatOutBoyRealtimeSelectedData, realtime_value,
};
use super::{FloatOutBoyDataRecorderFlags, FloatOutBoyRealtimeSelectedRequest};
use crate::package::RideData;
use refloat_protocol::{RtMask1, RtMask2};
use vesc_protocol::buffer::{BeWriter, CursorError};
use vescpkg_rs::SystemInstant;
use vescpkg_rs::{FirmwareMotorTelemetry, GnssSnapshot, VescMessage};

/// Exact maximum size of the cutoff's currently selectable response fields.
#[cfg(test)]
pub const FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY: usize = 188;

// Command 33 packs the numeric fields from mask 1 bit 6, then mask 2 bit 0.
// Read firmware-backed values only when their bit is selected.
enum SelectedValue {
    Ride(FloatOutBoyRealtimeDataItem),
    Merged(FloatOutBoyRealtimeDataItem),
    BatteryVoltage,
    MosfetTemperature,
    MotorTemperature,
    ControlFrequency,
    BatterySoc,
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
    use SelectedValue::{BatterySoc, Merged, Ride};
    [
        Ride(Item::MotorSpeed),
        Ride(Item::MotorErpm),
        Ride(Item::MotorCurrent),
        Ride(Item::MotorDirectionalCurrent),
        Ride(Item::MotorFilteredCurrent),
        Ride(Item::MotorDutyCycle),
        SelectedValue::BatteryVoltage,
        Ride(Item::MotorBatteryCurrent),
        BatterySoc,
        SelectedValue::MosfetTemperature,
        SelectedValue::MotorTemperature,
        Merged(Item::ImuPitch),
        Merged(Item::ImuBalancePitch),
        Merged(Item::ImuRoll),
        Ride(Item::FootpadAdc1),
        Ride(Item::FootpadAdc2),
        Ride(Item::RemoteInput),
        Ride(Item::Setpoint),
        Ride(Item::AtrSetpoint),
        Ride(Item::BrakeTiltSetpoint),
        Ride(Item::TorqueTiltSetpoint),
        Ride(Item::TurnTiltSetpoint),
        Ride(Item::RemoteSetpoint),
        Merged(Item::BalanceCurrent),
        SelectedValue::ControlFrequency,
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

// Derive the read masks from the same table that determines wire order.
struct SnapshotMasks {
    ride: u32,
    imu: u32,
}

const fn snapshot_masks(mut fields: &[SelectedValue], mut bit: u32) -> SnapshotMasks {
    let (mut ride, mut imu) = (0, 0);
    while let [field, rest @ ..] = fields {
        match field {
            SelectedValue::Merged(_) => {
                ride |= bit;
                imu |= bit;
            }
            SelectedValue::Ride(_)
            | SelectedValue::ChargeVoltage
            | SelectedValue::ChargeCurrent => ride |= bit,
            SelectedValue::ControlFrequency => imu |= bit,
            _ => {}
        }
        fields = rest;
        bit <<= 1;
    }
    SnapshotMasks { ride, imu }
}

impl FloatOutBoyRealtimeSelectedRequest {
    const FIRST: SnapshotMasks = snapshot_masks(&MASK1_VALUES, RtMask1::SPEED.bits());
    const SECOND: SnapshotMasks = snapshot_masks(&MASK2_VALUES, RtMask2::ODOMETER.bits());

    pub(crate) const fn selects_ride(self) -> bool {
        self.mask1().bits() & (Self::FIRST.ride | RtMask1::STATE_FLAGS.bits()) != 0
            || self.mask2().bits() & Self::SECOND.ride != 0
    }

    pub(crate) const fn selects_imu(self) -> bool {
        const { assert!(Self::SECOND.imu == 0) }
        self.mask1().bits() & Self::FIRST.imu != 0
    }
}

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
    timestamp: SystemInstant,
    recorder: FloatOutBoyDataRecorderFlags,
    ride: Option<(&RideData, FloatOutBoyRealtimeDataHeader)>,
    telemetry: FirmwareMotorTelemetry,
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
        timestamp: timestamp.as_ticks(),
    }
    .encode(prefix)
    .ok_or(error)?;
    let mut writer = BeWriter::new(body);
    let mask = request.mask1();
    let precision = request.precision();
    if mask.contains(RtMask1::EXTRA_FLAGS) {
        writer.write_u8(FloatOutBoyRealtimeDataHeader::extra_flags_for(recorder))?;
    }
    if mask.contains(RtMask1::STATE_FLAGS) {
        writer.write_u32(ride.ok_or(error)?.1.state_flags_compat())?;
    }
    let first = selected_values(
        mask.bits() >> RtMask1::SPEED.bits().trailing_zeros(),
        &MASK1_VALUES,
    );
    let second = selected_values(request.mask2().bits(), &MASK2_VALUES);
    for field in first.chain(second) {
        let value = match field {
            SelectedValue::Ride(item) | SelectedValue::Merged(item) => {
                realtime_value(ride.ok_or(error)?.0, *item, live, telemetry)
            }
            SelectedValue::BatteryVoltage => telemetry.input_voltage().voltage().as_volts(),
            SelectedValue::MosfetTemperature => telemetry
                .mosfet_temperature()
                .temperature()
                .as_degrees_celsius(),
            SelectedValue::MotorTemperature => telemetry
                .motor_temperature()
                .temperature()
                .as_degrees_celsius(),
            SelectedValue::ControlFrequency => live.control_frequency().as_hertz(),
            SelectedValue::BatterySoc => telemetry.battery_level().as_fraction(),
            SelectedValue::Odometer => {
                writer.write_u32(super::truncating_u64_to_u32(
                    telemetry.odometer().as_meters(),
                ))?;
                continue;
            }
            SelectedValue::Distance => telemetry.trip_distance().distance().as_meters(),
            SelectedValue::ChargeVoltage => {
                ride.ok_or(error)?.0.charging_voltage().voltage().as_volts()
            }
            SelectedValue::ChargeCurrent => {
                ride.ok_or(error)?.0.charging_current().current().as_amps()
            }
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
