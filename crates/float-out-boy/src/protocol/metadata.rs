use super::realtime::{
    FLOAT_OUT_BOY_REALTIME_DATA_ITEMS, FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS, counted_item_ids_len,
    write_counted_item_ids,
};
use super::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use crate::leds::FloatOutBoyLedMode;
#[cfg(test)]
use refloat_protocol::INFO_V2_BODY_LEN;
use refloat_protocol::{Capabilities, info::INFO_STRING_LEN};
use vescpkg_rs::SYSTEM_TICK_RATE_HZ;
use vescpkg_rs::VescMessage;
use vescpkg_rs::protocol_buffer::{BeWriter, CursorError};

#[derive(VescMessage)]
#[vesc_message(prefix = [FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand::Info.id()])]
struct InfoV1Response {
    version: u8,
    build: u8,
    led_type: u8,
}

#[derive(VescMessage)]
#[vesc_message(prefix = [FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand::Info.id(), 2])]
struct InfoV2Response {
    flags: u8,
    name: [u8; INFO_STRING_LEN],
    major_version: u8,
    minor_version: u8,
    patch_version: u8,
    version_suffix: [u8; INFO_STRING_LEN],
    git_hash: u32,
    system_tick_rate_hz: u32,
    capabilities: u32,
    extra_flags: u8,
}

// Float Out Boy v1.2.1 `cmd_info` writes this version-2 response shape at
// `third_party/float-out-boy/src/main.c:2070-2139`.
/// Length of the FOB version-2 package-info response.
#[cfg(test)]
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
pub fn encode_float_out_boy_info_response_into(
    request_payload: &[u8],
    hardware_led_mode: u8,
    internal_leds_capable: bool,
    data_recorder_capable: bool,
    gnss_capable: bool,
    out: &mut [u8],
) -> Result<usize, CursorError> {
    let version = request_payload.first().copied().unwrap_or(1);
    let hardware_led_mode =
        FloatOutBoyLedMode::try_from(hardware_led_mode).unwrap_or(FloatOutBoyLedMode::Off);
    let mut writer = BeWriter::new(out);
    if version == 1 {
        let legacy_led_type = if hardware_led_mode.id() & 0x2 == 0 {
            hardware_led_mode.id()
        } else {
            3
        };
        writer.write_bytes(
            &InfoV1Response {
                version: FLOAT_OUT_BOY_MAJOR_VERSION * 10 + FLOAT_OUT_BOY_MINOR_VERSION,
                build: FLOAT_OUT_BOY_BUILD_NUMBER,
                led_type: legacy_led_type,
            }
            .to_wire_bytes(),
        )?;
        return Ok(writer.written());
    }

    // Unknown versions use the highest known response with flags cleared,
    // matching upstream's `default` arm.
    let flags = match request_payload {
        [2, flags, ..] => *flags,
        _ => 0,
    };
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
    let capabilities = capabilities.bits();
    // Upstream currently sends zero `extra_flags` at `third_party/float-out-boy/src/main.c:2134-2135`.
    writer.write_bytes(
        &InfoV2Response {
            flags,
            name: FLOAT_OUT_BOY_PACKAGE_NAME,
            major_version: FLOAT_OUT_BOY_MAJOR_VERSION,
            minor_version: FLOAT_OUT_BOY_MINOR_VERSION,
            patch_version: FLOAT_OUT_BOY_PATCH_VERSION,
            version_suffix: FLOAT_OUT_BOY_VERSION_SUFFIX,
            git_hash: FLOAT_OUT_BOY_GIT_HASH,
            system_tick_rate_hz: SYSTEM_TICK_RATE_HZ,
            capabilities,
            extra_flags: 0,
        }
        .to_wire_bytes(),
    )?;
    Ok(writer.written())
}

#[inline(never)]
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
    let mut writer = BeWriter::new(out);
    writer.write_bytes(&FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_BYTES)?;
    Ok(writer.written())
}

#[cfg(test)]
mod tests;
