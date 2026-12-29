//! Float Out Boy cutoff command 33 mask-selected realtime encoding.

use super::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_DATA_ITEMS,
    FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS, FloatOutBoyAllDataLiveValues, FloatOutBoyAllDataPayloads,
    FloatOutBoyAppDataCommand, FloatOutBoyPacket, FloatOutBoyRealtimeDataHeader,
    FloatOutBoyRealtimeDataItem, FloatOutBoyRealtimeLiveValues, FloatOutBoyRealtimePrecision,
    FloatOutBoyRealtimeSelectedRequest, realtime_value,
};
use refloat_protocol::{RtMask1, RtMask2};
use vescpkg_rs::GnssSnapshot;

/// Exact maximum size of the cutoff's currently selectable response fields.
pub const FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY: usize = 188;

/// Fixed-capacity command 33 response.
pub type FloatOutBoyRealtimeSelectedResponse =
    FloatOutBoyPacket<FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY>;

const MASK1_EXTRA_FLAGS: u32 = RtMask1::EXTRA_FLAGS.bits();
const MASK1_STATE_FLAGS: u32 = RtMask1::STATE_FLAGS.bits();
const MASK1_BATTERY_SOC: u32 = RtMask1::BATTERY_SOC.bits();
const MASK1_CONTROL_FREQUENCY: u32 = RtMask1::LOOP_FREQUENCY.bits();
const fn has_bit(mask: u32, bit: u32) -> bool {
    mask & bit != 0
}

fn append_masked_items(
    packet: &mut FloatOutBoyRealtimeSelectedResponse,
    mask: u32,
    start_shift: u32,
    items: &[FloatOutBoyRealtimeDataItem],
    precision: FloatOutBoyRealtimePrecision,
    payloads: &FloatOutBoyAllDataPayloads,
    live: FloatOutBoyRealtimeLiveValues,
) {
    let mut selected = mask.wrapping_shr(start_shift);
    for &item in items {
        if selected == 0 {
            break;
        }
        if selected & 1 != 0 {
            precision.push(packet, realtime_value(payloads, item, live));
        }
        selected >>= 1;
    }
}

/// Encode one cutoff command 33 response.
#[must_use]
pub fn encode_float_out_boy_realtime_selected_response(
    request: FloatOutBoyRealtimeSelectedRequest,
    payloads: &FloatOutBoyAllDataPayloads,
    telemetry: FloatOutBoyAllDataLiveValues,
    header: FloatOutBoyRealtimeDataHeader,
    live: FloatOutBoyRealtimeLiveValues,
    gnss: Option<GnssSnapshot>,
) -> FloatOutBoyRealtimeSelectedResponse {
    let mut packet = FloatOutBoyPacket::new();
    packet.push(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID);
    packet.push(FloatOutBoyAppDataCommand::RealtimeData.id());
    packet.push(request.control_flags());
    packet.push_u32(request.mask1());
    packet.push_u32(request.mask2());
    packet.push_u32(header.timestamp().as_ticks());
    append_mask1(
        &mut packet,
        request.mask1(),
        request.precision(),
        payloads,
        telemetry,
        header,
        live.with_temperatures(telemetry.temperatures()),
    );
    append_mask2(
        &mut packet,
        request.mask2(),
        request.precision(),
        payloads,
        telemetry,
        gnss,
    );
    packet
}

fn append_mask1(
    packet: &mut FloatOutBoyRealtimeSelectedResponse,
    mask: u32,
    precision: FloatOutBoyRealtimePrecision,
    payloads: &FloatOutBoyAllDataPayloads,
    telemetry: FloatOutBoyAllDataLiveValues,
    header: FloatOutBoyRealtimeDataHeader,
    live: FloatOutBoyRealtimeLiveValues,
) {
    if has_bit(mask, MASK1_EXTRA_FLAGS) {
        packet.push(header.extra_flags_compat());
    }
    if has_bit(mask, MASK1_STATE_FLAGS) {
        packet.push_u32(header.state_flags_compat());
    }
    append_masked_items(
        packet,
        mask,
        6,
        &FLOAT_OUT_BOY_REALTIME_DATA_ITEMS[3..11],
        precision,
        payloads,
        live,
    );
    if has_bit(mask, MASK1_BATTERY_SOC) {
        precision.push(packet, telemetry.battery_level().as_fraction());
    }
    append_masked_items(
        packet,
        mask,
        15,
        &FLOAT_OUT_BOY_REALTIME_DATA_ITEMS[11..],
        precision,
        payloads,
        live,
    );
    append_masked_items(
        packet,
        mask,
        23,
        &FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS[..7],
        precision,
        payloads,
        live,
    );
    if has_bit(mask, MASK1_CONTROL_FREQUENCY) {
        precision.push(
            packet,
            realtime_value(
                payloads,
                FloatOutBoyRealtimeDataItem::ControlFrequency,
                live,
            ),
        );
    }
}

fn append_mask2(
    packet: &mut FloatOutBoyRealtimeSelectedResponse,
    mask: u32,
    precision: FloatOutBoyRealtimePrecision,
    payloads: &FloatOutBoyAllDataPayloads,
    telemetry: FloatOutBoyAllDataLiveValues,
    gnss: Option<GnssSnapshot>,
) {
    let mask = RtMask2::from_bits_retain(mask);
    if mask.is_empty() {
        return;
    }
    if mask.contains(RtMask2::ODOMETER) {
        packet.push_u32(super::truncating_u64_to_u32(
            telemetry.odometer().as_meters(),
        ));
    }
    if mask.contains(RtMask2::DISTANCE_ABS) {
        precision.push(packet, telemetry.distance_abs().distance().as_meters());
    }
    if mask.contains(RtMask2::CHARGING_VOLTAGE) {
        precision.push(packet, payloads.charging_voltage().voltage().as_volts());
    }
    if mask.contains(RtMask2::CHARGING_CURRENT) {
        precision.push(packet, payloads.charging_current().current().as_amps());
    }
    if mask.contains(RtMask2::AMP_HOURS) {
        precision.push(
            packet,
            telemetry.discharged_charge().charge().as_amp_hours(),
        );
    }
    if mask.contains(RtMask2::AMP_HOURS_CHARGED) {
        precision.push(packet, telemetry.charged_charge().charge().as_amp_hours());
    }
    if mask.contains(RtMask2::WATT_HOURS) {
        precision.push(
            packet,
            telemetry.discharged_energy().energy().as_watt_hours(),
        );
    }
    if mask.contains(RtMask2::WATT_HOURS_CHARGED) {
        precision.push(packet, telemetry.charged_energy().energy().as_watt_hours());
    }
    if mask.contains(RtMask2::MOTOR_ID) {
        precision.push(
            packet,
            telemetry
                .foc_id_current()
                .map_or(0.0, |current| current.current().as_amps()),
        );
    }
    let Some(gnss) = gnss else { return };
    if mask.contains(RtMask2::GNSS_LAT) {
        packet.extend(&gnss.latitude().as_degrees().to_be_bytes());
    }
    if mask.contains(RtMask2::GNSS_LON) {
        packet.extend(&gnss.longitude().as_degrees().to_be_bytes());
    }
    if mask.contains(RtMask2::GNSS_ALTITUDE) {
        precision.push(packet, gnss.altitude().as_meters());
    }
    if mask.contains(RtMask2::GNSS_SPEED) {
        precision.push(packet, gnss.speed().as_meters_per_second() * 3.6);
    }
    if mask.contains(RtMask2::GNSS_ACCURACY) {
        precision.push(packet, gnss.hdop().as_unitless());
    }
    if mask.contains(RtMask2::GNSS_LAST_UPDATE) {
        packet.push_u32(gnss.last_update().as_ticks());
    }
}
