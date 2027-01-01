use super::realtime::{
    FLOAT_OUT_BOY_REALTIME_DATA_ITEMS, FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS, counted_item_ids_len,
    write_counted_item_ids,
};
use super::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use crate::leds::FloatOutBoyLedMode;
use refloat_protocol::{Capabilities, INFO_V2_BODY_LEN};
use vesc_protocol::buffer::CursorError;
use vescpkg_rs::{SYSTEM_TICK_RATE_HZ, VescMessage};

// Float Out Boy v1.2.1 `cmd_info` writes this version-2 response shape at
// `third_party/float-out-boy/src/main.c:2070-2139`.
/// Length of the FOB version-2 package-info response.
pub const FLOAT_OUT_BOY_INFO_RESPONSE_V2_LEN: usize = 2 + INFO_V2_BODY_LEN;
// The pinned cutoff writes this counted realtime-data ID-list packet.
/// Length of the FOB realtime-data ID-list response.
pub const FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN: usize = 2
    + counted_item_ids_len(&FLOAT_OUT_BOY_REALTIME_DATA_ITEMS)
    + counted_item_ids_len(&FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS);

const FLOAT_OUT_BOY_PACKAGE_NAME: [u8; 20] = *b"Float Out Boy\0\0\0\0\0\0\0";
const FLOAT_OUT_BOY_VERSION_SUFFIX: [u8; 20] = [0; 20];
const FLOAT_OUT_BOY_MAJOR_VERSION: u8 = 0;
const FLOAT_OUT_BOY_MINOR_VERSION: u8 = 1;
const FLOAT_OUT_BOY_PATCH_VERSION: u8 = 0;
const FLOAT_OUT_BOY_BUILD_NUMBER: u8 = 0;
const FLOAT_OUT_BOY_GIT_HASH: u32 =
    u32::from_be_bytes(*include_bytes!(concat!(env!("OUT_DIR"), "/revision.bin")));

#[derive(VescMessage)]
#[vesc_message(prefix = [FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand::Info.id(), 2])]
struct InfoV2 {
    flags: u8,
    name: [u8; 20],
    version: [u8; 3],
    suffix: [u8; 20],
    git_hash: u32,
    tick_rate: u32,
    capabilities: u32,
    extra_flags: u8,
}

const _: () = assert!(InfoV2::WIRE_LEN == FLOAT_OUT_BOY_INFO_RESPONSE_V2_LEN);

/// Whether the request selects the known version-2 or fallback metadata reply.
/// Version 1 is the only request that uses the legacy five-byte response.
#[derive(Clone, Copy)]
pub(crate) enum InfoRequest {
    Legacy,
    V2 { flags: u8 },
}

impl InfoRequest {
    pub(crate) fn parse(payload: &[u8]) -> Self {
        match payload {
            [] | [1, ..] => Self::Legacy,
            [2, flags, ..] => Self::V2 { flags: *flags },
            _ => Self::V2 { flags: 0 },
        }
    }
}

#[cfg(test)]
pub(crate) fn info_request_uses_v2_response(request_payload: &[u8]) -> bool {
    matches!(InfoRequest::parse(request_payload), InfoRequest::V2 { .. })
}

const fn build_realtime_data_ids_response() -> [u8; FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN] {
    let mut bytes = [0; FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN];
    bytes[0] = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
    bytes[1] = FloatOutBoyAppDataCommand::RealtimeDataInternalIds.id();
    let (bytes, cursor) = write_counted_item_ids(bytes, 2, &FLOAT_OUT_BOY_REALTIME_DATA_ITEMS);
    let (bytes, _) = write_counted_item_ids(bytes, cursor, &FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS);
    bytes
}

// Float Out Boy C builds this exact packet in `third_party/float-out-boy/src/main.c:1876-1901`, using the ID
// order from `third_party/float-out-boy/src/rt_data.h:38-66` and counted-string framing from
// `third_party/float-out-boy/src/conf/buffer.c:147-155`. QML reads the same two string lists in
// `ui.qml.in:926-934`.
// Keep the materialized bytes in the loaded extension image so hardware never
// has to dereference string-literal storage.
vescpkg_rs::firmware_section_static!(
    ".text.float_out_boy_realtime_data_ids",
    static FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_BYTES:
        [u8; FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN] = build_realtime_data_ids_response()
);

/// Encode FOB's legacy or version-2 package-info response directly into `out`.
///
/// # Errors
///
/// Returns [`CursorError`] when `out` cannot hold the encoded response.
#[cfg(test)]
pub fn encode_float_out_boy_info_response_into(
    request_payload: &[u8],
    hardware_led_mode: u8,
    internal_leds_capable: bool,
    data_recorder_capable: bool,
    gnss_capable: bool,
    out: &mut [u8],
) -> Result<usize, CursorError> {
    encode_info_response(
        InfoRequest::parse(request_payload),
        hardware_led_mode,
        internal_leds_capable,
        data_recorder_capable,
        gnss_capable,
        out,
    )
}

pub(crate) fn encode_info_response(
    request: InfoRequest,
    hardware_led_mode: u8,
    internal_leds_capable: bool,
    data_recorder_capable: bool,
    gnss_capable: bool,
    out: &mut [u8],
) -> Result<usize, CursorError> {
    let hardware_led_mode =
        FloatOutBoyLedMode::try_from(hardware_led_mode).unwrap_or(FloatOutBoyLedMode::Off);
    let flags = match request {
        InfoRequest::Legacy => {
            let legacy_led_type = if hardware_led_mode.id() & 0x2 == 0 {
                hardware_led_mode.id()
            } else {
                3
            };
            let error = CursorError::new(out.len(), 5);
            let frame = out.first_chunk_mut::<5>().ok_or(error)?;
            *frame = [
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::Info.id(),
                FLOAT_OUT_BOY_MAJOR_VERSION * 10 + FLOAT_OUT_BOY_MINOR_VERSION,
                FLOAT_OUT_BOY_BUILD_NUMBER,
                legacy_led_type,
            ];
            return Ok(frame.len());
        }
        InfoRequest::V2 { flags } => flags,
    };

    // Unknown versions use the highest known response with flags cleared,
    // matching upstream's `default` arm.
    // Upstream derives capabilities from data-recorder, LED config, and GNSS at
    // `third_party/float-out-boy/src/main.c:2462-2478`. Bit 0 is the LED
    // surface, bit 1 is the external LCM surface, and bit 2 is GNSS availability.
    let external_leds_operational = hardware_led_mode.id() & 0x2 != 0;
    let mut capabilities = Capabilities::empty();
    if internal_leds_capable || external_leds_operational {
        capabilities |= Capabilities::LEDS;
    }
    if external_leds_operational {
        capabilities |= Capabilities::EXTERNAL_LEDS;
    }
    if gnss_capable {
        capabilities |= Capabilities::GNSS;
    }
    if data_recorder_capable {
        capabilities |= Capabilities::DATA_RECORDER;
    }
    InfoV2 {
        flags,
        name: FLOAT_OUT_BOY_PACKAGE_NAME,
        version: [
            FLOAT_OUT_BOY_MAJOR_VERSION,
            FLOAT_OUT_BOY_MINOR_VERSION,
            FLOAT_OUT_BOY_PATCH_VERSION,
        ],
        suffix: FLOAT_OUT_BOY_VERSION_SUFFIX,
        git_hash: FLOAT_OUT_BOY_GIT_HASH,
        tick_rate: SYSTEM_TICK_RATE_HZ,
        capabilities: capabilities.bits(),
        extra_flags: 0,
    }
    .encode(out)
    .ok_or(CursorError::new(out.len(), InfoV2::WIRE_LEN))
}

/// Write FOB's counted realtime-data identifier lists directly into `out`.
///
/// # Errors
///
/// Returns [`CursorError`] when `out` cannot hold the ID-list response.
pub fn write_float_out_boy_realtime_data_ids_response(
    out: &mut [u8],
) -> Result<usize, CursorError> {
    // C map: `cmd_realtime_data_ids` builds a local `uint8_t buffer[bufsize]`
    // and sends it with `SEND_APP_DATA` at `third_party/float-out-boy/src/main.c:1876-1901`.
    // Copy straight into the caller's reply buffer so firmware never reads the
    // package static directly and the callback stack avoids a 386 B staging copy.
    let error = CursorError::new(out.len(), FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN);
    let frame = out
        .first_chunk_mut::<FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN>()
        .ok_or(error)?;
    *frame = FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_BYTES;
    Ok(frame.len())
}

#[cfg(test)]
mod tests;
