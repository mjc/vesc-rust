//! Float Out Boy cutoff command 33 mask-selected realtime encoding.

use super::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_DATA_ITEMS,
    FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS, FloatOutBoyAllDataLiveValues, FloatOutBoyAppDataCommand,
    FloatOutBoyRealtimeDataHeader, FloatOutBoyRealtimeDataItem, FloatOutBoyRealtimeLiveValues,
    FloatOutBoyRealtimePrecision, FloatOutBoyRealtimeSelectedRequest, realtime_value,
};
use crate::package::RideData;
use refloat_protocol::{RtMask1, RtMask2};
use vesc_protocol::buffer::{BeWriter, CursorError};
use vescpkg_rs::GnssSnapshot;

/// Exact maximum size of the cutoff's currently selectable response fields.
#[cfg(test)]
pub const FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY: usize = 188;

fn append_masked_items(
    writer: &mut BeWriter<'_>,
    mask: u32,
    start_shift: u32,
    items: &[FloatOutBoyRealtimeDataItem],
    precision: FloatOutBoyRealtimePrecision,
    payloads: &RideData,
    live: &FloatOutBoyRealtimeLiveValues,
) -> Result<(), CursorError> {
    let mut selected = mask.wrapping_shr(start_shift);
    for &item in items {
        if selected == 0 {
            break;
        }
        if selected & 1 != 0 {
            precision.write(writer, realtime_value(payloads, item, *live))?;
        }
        selected >>= 1;
    }
    Ok(())
}

/// Encode one cutoff command 33 response directly into `out`.
///
/// # Errors
///
/// Returns [`CursorError`] when `out` cannot hold the encoded response.
#[cfg(test)]
#[inline]
pub fn encode_float_out_boy_realtime_selected_response_into(
    request: FloatOutBoyRealtimeSelectedRequest,
    payloads: &RideData,
    telemetry: FloatOutBoyAllDataLiveValues,
    header: FloatOutBoyRealtimeDataHeader,
    live: FloatOutBoyRealtimeLiveValues,
    gnss: Option<GnssSnapshot>,
    out: &mut [u8],
) -> Result<usize, CursorError> {
    encode_float_out_boy_realtime_selected_response_ref_into(
        request,
        payloads,
        &telemetry,
        &header,
        &live,
        gnss.as_ref(),
        out,
    )
}

pub(crate) fn encode_float_out_boy_realtime_selected_response_ref_into(
    request: FloatOutBoyRealtimeSelectedRequest,
    payloads: &RideData,
    telemetry: &FloatOutBoyAllDataLiveValues,
    header: &FloatOutBoyRealtimeDataHeader,
    live: &FloatOutBoyRealtimeLiveValues,
    gnss: Option<&GnssSnapshot>,
    out: &mut [u8],
) -> Result<usize, CursorError> {
    let mut writer = BeWriter::new(out);
    writer.write_u8(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID)?;
    writer.write_u8(FloatOutBoyAppDataCommand::RealtimeData.id())?;
    writer.write_u8(request.control_flags())?;
    writer.write_u32(request.mask1())?;
    writer.write_u32(request.mask2())?;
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
    append_mask2(
        &mut writer,
        request.mask2(),
        request.precision(),
        payloads,
        telemetry,
        gnss,
    )?;
    Ok(writer.written())
}

fn append_mask1(
    writer: &mut BeWriter<'_>,
    mask: u32,
    precision: FloatOutBoyRealtimePrecision,
    payloads: &RideData,
    telemetry: &FloatOutBoyAllDataLiveValues,
    header: &FloatOutBoyRealtimeDataHeader,
    live: &FloatOutBoyRealtimeLiveValues,
) -> Result<(), CursorError> {
    let flags = RtMask1::from_bits_retain(mask);
    if flags.contains(RtMask1::EXTRA_FLAGS) {
        writer.write_u8(header.extra_flags_compat())?;
    }
    if flags.contains(RtMask1::STATE_FLAGS) {
        writer.write_u32(header.state_flags_compat())?;
    }
    append_masked_items(
        writer,
        mask,
        6,
        &FLOAT_OUT_BOY_REALTIME_DATA_ITEMS[3..11],
        precision,
        payloads,
        live,
    )?;
    if flags.contains(RtMask1::BATTERY_SOC) {
        precision.write(writer, telemetry.battery_level().as_fraction())?;
    }
    append_masked_items(
        writer,
        mask,
        15,
        &FLOAT_OUT_BOY_REALTIME_DATA_ITEMS[11..],
        precision,
        payloads,
        live,
    )?;
    append_masked_items(
        writer,
        mask,
        23,
        &FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS[..7],
        precision,
        payloads,
        live,
    )?;
    if flags.contains(RtMask1::LOOP_FREQUENCY) {
        precision.write(
            writer,
            realtime_value(
                payloads,
                FloatOutBoyRealtimeDataItem::ControlFrequency,
                *live,
            ),
        )?;
    }
    Ok(())
}

fn append_mask2(
    writer: &mut BeWriter<'_>,
    mask: u32,
    precision: FloatOutBoyRealtimePrecision,
    payloads: &RideData,
    telemetry: &FloatOutBoyAllDataLiveValues,
    gnss: Option<&GnssSnapshot>,
) -> Result<(), CursorError> {
    let mask = RtMask2::from_bits_retain(mask);
    if mask.is_empty() {
        return Ok(());
    }
    if mask.contains(RtMask2::ODOMETER) {
        writer.write_u32(super::truncating_u64_to_u32(
            telemetry.odometer().as_meters(),
        ))?;
    }
    for (flag, value) in [
        (
            RtMask2::DISTANCE_ABS,
            telemetry.distance_abs().distance().as_meters(),
        ),
        (
            RtMask2::CHARGING_VOLTAGE,
            payloads.charging_voltage().voltage().as_volts(),
        ),
        (
            RtMask2::CHARGING_CURRENT,
            payloads.charging_current().current().as_amps(),
        ),
        (
            RtMask2::AMP_HOURS,
            telemetry.discharged_charge().charge().as_amp_hours(),
        ),
        (
            RtMask2::AMP_HOURS_CHARGED,
            telemetry.charged_charge().charge().as_amp_hours(),
        ),
        (
            RtMask2::WATT_HOURS,
            telemetry.discharged_energy().energy().as_watt_hours(),
        ),
        (
            RtMask2::WATT_HOURS_CHARGED,
            telemetry.charged_energy().energy().as_watt_hours(),
        ),
    ] {
        if mask.contains(flag) {
            precision.write(writer, value)?;
        }
    }
    if mask.contains(RtMask2::MOTOR_ID) {
        precision.write(
            writer,
            telemetry
                .foc_id_current()
                .map_or(0.0, |current| current.current().as_amps()),
        )?;
    }
    let Some(gnss) = gnss else {
        return Ok(());
    };
    if mask.contains(RtMask2::GNSS_LAT) {
        writer.write_bytes(&gnss.latitude().as_degrees().to_be_bytes())?;
    }
    if mask.contains(RtMask2::GNSS_LON) {
        writer.write_bytes(&gnss.longitude().as_degrees().to_be_bytes())?;
    }
    for (flag, value) in [
        (RtMask2::GNSS_ALTITUDE, gnss.altitude().as_meters()),
        (
            RtMask2::GNSS_SPEED,
            gnss.speed().as_meters_per_second() * 3.6,
        ),
        (RtMask2::GNSS_ACCURACY, gnss.hdop().as_unitless()),
    ] {
        if mask.contains(flag) {
            precision.write(writer, value)?;
        }
    }
    if mask.contains(RtMask2::GNSS_LAST_UPDATE) {
        writer.write_u32(gnss.last_update().as_ticks())?;
    }
    Ok(())
}
