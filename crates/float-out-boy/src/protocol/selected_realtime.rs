//! Float Out Boy cutoff command 33 mask-selected realtime encoding.

use super::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAllDataLiveValues, FloatOutBoyAppDataCommand,
    FloatOutBoyRealtimeDataHeader, FloatOutBoyRealtimeDataItem, FloatOutBoyRealtimeLiveValues,
    FloatOutBoyRealtimePrecision, FloatOutBoyRealtimeSelectedData, realtime_value,
};
use crate::package::RideData;
use refloat_protocol::{RtMask1, RtMask2};
use vesc_protocol::buffer::{BeWriter, CursorError};
use vescpkg_rs::GnssSnapshot;

/// Exact maximum size of the cutoff's currently selectable response fields.
#[cfg(test)]
pub const FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY: usize = 188;

// Command 33 packs numeric fields consecutively from mask 1 bit 6.
// State of charge comes from live firmware telemetry, outside the ID list.
enum SelectedValue {
    Realtime(FloatOutBoyRealtimeDataItem),
    BatterySoc,
}

const MASK1_VALUES: [SelectedValue; 25] = {
    use FloatOutBoyRealtimeDataItem as Item;
    use SelectedValue::{BatterySoc, Realtime};
    [
        Realtime(Item::MotorSpeed),
        Realtime(Item::MotorErpm),
        Realtime(Item::MotorCurrent),
        Realtime(Item::MotorDirectionalCurrent),
        Realtime(Item::MotorFilteredCurrent),
        Realtime(Item::MotorDutyCycle),
        Realtime(Item::MotorBatteryVoltage),
        Realtime(Item::MotorBatteryCurrent),
        BatterySoc,
        Realtime(Item::MotorMosfetTemperature),
        Realtime(Item::MotorTemperature),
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

/// Encode one cutoff command 33 response directly into `out`.
///
/// # Errors
///
/// Returns [`CursorError`] when `out` cannot hold the encoded response.
#[cfg(test)]
#[inline]
pub fn encode_float_out_boy_realtime_selected_response_into(
    selected: FloatOutBoyRealtimeSelectedData,
    payloads: &RideData,
    telemetry: FloatOutBoyAllDataLiveValues,
    header: FloatOutBoyRealtimeDataHeader,
    live: FloatOutBoyRealtimeLiveValues,
    out: &mut [u8],
) -> Result<usize, CursorError> {
    encode_float_out_boy_realtime_selected_response_ref_into(
        &selected, payloads, &telemetry, &header, &live, out,
    )
}

pub(crate) fn encode_float_out_boy_realtime_selected_response_ref_into(
    selected: &FloatOutBoyRealtimeSelectedData,
    payloads: &RideData,
    telemetry: &FloatOutBoyAllDataLiveValues,
    header: &FloatOutBoyRealtimeDataHeader,
    live: &FloatOutBoyRealtimeLiveValues,
    out: &mut [u8],
) -> Result<usize, CursorError> {
    let request = selected.request();
    let mut writer = BeWriter::new(out);
    writer.write_u8(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID)?;
    writer.write_u8(FloatOutBoyAppDataCommand::RealtimeData.id())?;
    writer.write_u8(request.control_flags())?;
    writer.write_u32(request.mask1().bits())?;
    writer.write_u32(request.mask2().bits())?;
    writer.write_u32(header.timestamp().as_ticks())?;
    append_mask1(
        &mut writer,
        request.mask1(),
        request.precision(),
        payloads,
        telemetry,
        header,
        &live.with_temperatures(telemetry.temperatures()),
    )?;
    if !request.mask2().is_empty() {
        append_mask2(
            &mut writer,
            request.mask2(),
            request.precision(),
            payloads,
            telemetry,
            selected.gnss(),
        )?;
    }
    Ok(writer.written())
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

fn append_mask1(
    writer: &mut BeWriter<'_>,
    mask: RtMask1,
    precision: FloatOutBoyRealtimePrecision,
    payloads: &RideData,
    telemetry: &FloatOutBoyAllDataLiveValues,
    header: &FloatOutBoyRealtimeDataHeader,
    live: &FloatOutBoyRealtimeLiveValues,
) -> Result<(), CursorError> {
    if mask.contains(RtMask1::EXTRA_FLAGS) {
        writer.write_u8(header.extra_flags_compat())?;
    }
    if mask.contains(RtMask1::STATE_FLAGS) {
        writer.write_u32(header.state_flags_compat())?;
    }
    for field in selected_values(
        mask.bits() >> RtMask1::SPEED.bits().trailing_zeros(),
        &MASK1_VALUES,
    ) {
        let value = match field {
            SelectedValue::Realtime(item) => realtime_value(payloads, *item, live),
            SelectedValue::BatterySoc => telemetry.battery_level().as_fraction(),
        };
        precision.write(writer, value)?;
    }
    Ok(())
}

fn append_mask2(
    writer: &mut BeWriter<'_>,
    mask: RtMask2,
    precision: FloatOutBoyRealtimePrecision,
    payloads: &RideData,
    telemetry: &FloatOutBoyAllDataLiveValues,
    gnss: Option<&GnssSnapshot>,
) -> Result<(), CursorError> {
    if mask.contains(RtMask2::ODOMETER) {
        writer.write_u32(super::truncating_u64_to_u32(
            telemetry.odometer().as_meters(),
        ))?;
    }
    let values = [
        telemetry.distance_abs().distance().as_meters(),
        payloads.charging_voltage().voltage().as_volts(),
        payloads.charging_current().current().as_amps(),
        telemetry.discharged_charge().charge().as_amp_hours(),
        telemetry.charged_charge().charge().as_amp_hours(),
        telemetry.discharged_energy().energy().as_watt_hours(),
        telemetry.charged_energy().energy().as_watt_hours(),
        telemetry
            .foc_id_current()
            .map_or(0.0, |current| current.current().as_amps()),
    ];
    for &value in selected_values(
        mask.bits() >> RtMask2::DISTANCE_ABS.bits().trailing_zeros(),
        &values,
    ) {
        precision.write(writer, value)?;
    }
    if let Some(gnss) = gnss {
        if mask.contains(RtMask2::GNSS_LAT) {
            writer.write_bytes(&gnss.latitude().as_degrees().to_be_bytes())?;
        }
        if mask.contains(RtMask2::GNSS_LON) {
            writer.write_bytes(&gnss.longitude().as_degrees().to_be_bytes())?;
        }
        let values = [
            gnss.altitude().as_meters(),
            gnss.speed().as_meters_per_second() * 3.6,
            gnss.hdop().as_unitless(),
        ];
        for &value in selected_values(
            mask.bits() >> RtMask2::GNSS_ALTITUDE.bits().trailing_zeros(),
            &values,
        ) {
            precision.write(writer, value)?;
        }
        if mask.contains(RtMask2::GNSS_LAST_UPDATE) {
            writer.write_u32(gnss.last_update().as_ticks())?;
        }
    }
    Ok(())
}
