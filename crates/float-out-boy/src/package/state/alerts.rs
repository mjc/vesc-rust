use super::FloatOutBoyPackageState;
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use vesc_protocol::BeWriter;
use vescpkg_rs::{FirmwareFaultWireCode, FirmwareMotorTelemetry, SystemInstant};

pub(super) const IMU_TIMEOUT_ALERT_ID: u8 = 2;
/// Retained alert transition record capacity matching `FirmwareFaultHistory<20>`.
#[cfg(test)]
pub(in crate::package) const ALERTS_HISTORY_CAPACITY: usize = 20;
const FAULT_NAME_MAX_BYTES: usize = 50;
const FAULT_NAME_PREFIX_BYTES: usize = 11;

impl FloatOutBoyPackageState {
    pub(in crate::package) fn clear_fatal_alert(&mut self) {
        self.alert_tracker.clear_fatal();
        self.alerts_dirty = true;
    }
}

pub(in crate::package) fn encode_alerts_list<const N: usize>(
    history: &vescpkg_rs::FirmwareFaultHistory<N>,
    telemetry: FirmwareMotorTelemetry,
    payload: &[u8],
    buf: &mut [u8],
) -> usize {
    let since = match payload {
        [a, b, c, d, ..] => SystemInstant::from_ticks(u32::from_be_bytes([*a, *b, *c, *d])),
        _ => SystemInstant::from_ticks(0),
    };
    let mut response = BeWriter::new(buf);
    if response
        .write_u8(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID)
        .is_err()
        || response
            .write_u8(FloatOutBoyAppDataCommand::AlertsList.id())
            .is_err()
        || response.write_u32(history.active_alert_mask()).is_err()
        || response.write_u32(0).is_err()
    {
        return response.written();
    }
    let fault = history.firmware_fault_code();
    if response.write_u8(fault.wire_code()).is_err()
        || !push_fault_name(&mut response, telemetry, fault)
    {
        return response.written();
    }
    let count_index = response.written();
    let _ = response.write_u8(0);
    let mut count = 0_u8;
    let mut append_record = |record: vescpkg_rs::FirmwareFaultRecord| {
        const RECORD_WIRE_BOUND: usize = 7 + 1 + FAULT_NAME_MAX_BYTES;
        if response.remaining() < RECORD_WIRE_BOUND {
            return false;
        }
        if response.write_u32(record.timestamp.as_ticks()).is_err()
            || response.write_u8(record.id).is_err()
            || response.write_u8(u8::from(record.active)).is_err()
            || response.write_u8(record.code.wire_code()).is_err()
            || !push_fault_name(&mut response, telemetry, record.code)
        {
            return false;
        }
        count = count.saturating_add(1);
        true
    };
    if since == SystemInstant::from_ticks(0) {
        // Refloat treats `since == 0` as "all alerts" (`alert.time > 0`). Using
        // `for_each_record` avoids signed wraparound hiding alerts after 2.485 days.
        history.for_each_record(|record| {
            if record.timestamp.as_ticks() == 0 {
                return true;
            }
            append_record(record)
        });
    } else {
        history.for_each_record_since(since, append_record);
    }
    let written = response.written();
    if let Some(slot) = buf.get_mut(count_index) {
        *slot = count;
    }
    written
}

fn push_fault_name(
    packet: &mut BeWriter<'_>,
    telemetry: FirmwareMotorTelemetry,
    code: FirmwareFaultWireCode,
) -> bool {
    if code.wire_code() == 0 {
        return true;
    }

    let name = bounded_fault_name(
        telemetry
            .firmware_fault_description_for(code)
            .unwrap_or_default()
            .as_bytes(),
    );
    packet
        .write_u8(u8::try_from(name.len()).unwrap_or(u8::MAX))
        .is_ok()
        && packet.write_bytes(name).is_ok()
}

fn bounded_fault_name(name: &[u8]) -> &[u8] {
    let name = if name.len() > FAULT_NAME_PREFIX_BYTES && name.first() == Some(&b'F') {
        name.get(FAULT_NAME_PREFIX_BYTES..).unwrap_or(name)
    } else {
        name
    };
    name.get(..FAULT_NAME_MAX_BYTES).unwrap_or(name)
}

#[cfg(test)]
mod tests;
