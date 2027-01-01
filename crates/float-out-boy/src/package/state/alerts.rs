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
    let (mut written, count_index) = {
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
        (response.written(), count_index)
    };
    let mut count = 0_u8;
    let mut append_record = |record: vescpkg_rs::FirmwareFaultRecord| {
        const RECORD_WIRE_BOUND: usize = 7 + 1 + FAULT_NAME_MAX_BYTES;
        let Some(region) = buf
            .get_mut(written..)
            .and_then(<[u8]>::first_chunk_mut::<RECORD_WIRE_BOUND>)
        else {
            return false;
        };
        region[..4].copy_from_slice(&record.timestamp.as_ticks().to_be_bytes());
        region[4] = record.id;
        region[5] = u8::from(record.active);
        region[6] = record.code.wire_code();
        written = written.wrapping_add(7);
        if record.code.wire_code() != 0 {
            let name = fault_name(&telemetry, record.code);
            region[7] = u8::try_from(name.len()).unwrap_or(u8::MAX);
            for (dst, src) in region[8..].iter_mut().zip(name) {
                *dst = *src;
            }
            written = written.wrapping_add(1).wrapping_add(name.len());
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

    let name = fault_name(&telemetry, code);
    packet
        .write_u8(u8::try_from(name.len()).unwrap_or(u8::MAX))
        .is_ok()
        && packet.write_bytes(name).is_ok()
}

fn fault_name(telemetry: &FirmwareMotorTelemetry, code: FirmwareFaultWireCode) -> &[u8] {
    // Keep the description borrowed until it is copied into the output slice.
    bounded_fault_name(
        telemetry
            .firmware_fault_description_for(code)
            .unwrap_or_default()
            .as_bytes(),
    )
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
