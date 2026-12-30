use super::FloatOutBoyPackageState;
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use vesc_protocol::BeWriter;
use vescpkg_rs::FirmwareMotorTelemetry;
use vescpkg_rs::{FirmwareFaultWireCode, SystemInstant};

pub(in crate::package) const ALERTS_RESPONSE_CAPACITY: usize = 511;
pub(super) const IMU_TIMEOUT_ALERT_ID: u8 = 2;
const FAULT_NAME_MAX_BYTES: usize = 50;
const FAULT_NAME_PREFIX_BYTES: usize = 11;

impl FloatOutBoyPackageState {
    pub(in crate::package) const fn alert_tracker_snapshot(
        &self,
    ) -> vescpkg_rs::FirmwareFaultHistory<20> {
        self.alert_tracker
    }

    pub(in crate::package) fn handle_alerts_control(&mut self, payload: &[u8]) {
        if payload.first() == Some(&1) {
            self.alert_tracker.clear_fatal();
        }
    }
}

pub(in crate::package) fn encode_alerts_list<const N: usize>(
    history: &vescpkg_rs::FirmwareFaultHistory<N>,
    telemetry: FirmwareMotorTelemetry,
    payload: &[u8],
    buf: &mut [u8; ALERTS_RESPONSE_CAPACITY],
) -> usize {
    let since = match payload {
        [a, b, c, d, ..] => SystemInstant::from_ticks(u32::from_be_bytes([*a, *b, *c, *d])),
        _ => SystemInstant::from_ticks(0),
    };
    let mut response = BeWriter::new(buf);
    let _ = response.write_u8(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID);
    let _ = response.write_u8(FloatOutBoyAppDataCommand::AlertsList.id());
    let _ = response.write_u32(history.active_alert_mask());
    let _ = response.write_u32(0);
    let fault = history.firmware_fault_code();
    let _ = response.write_u8(fault.wire_code());
    push_fault_name(&mut response, telemetry, fault);
    let count_index = response.written();
    let _ = response.write_u8(0);
    let mut count = 0_u8;
    let mut append_record = |record: vescpkg_rs::FirmwareFaultRecord| {
        if response.remaining() < 58 {
            return false;
        }
        let _ = response.write_u32(record.timestamp.as_ticks());
        let _ = response.write_u8(record.id);
        let _ = response.write_u8(u8::from(record.active));
        let _ = response.write_u8(record.code.wire_code());
        push_fault_name(&mut response, telemetry, record.code);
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
) {
    if code.wire_code() == 0 {
        return;
    }

    let name = bounded_fault_name(
        telemetry
            .firmware_fault_description_for(code)
            .unwrap_or_default()
            .as_bytes(),
    );
    let _ = packet.write_u8(u8::try_from(name.len()).unwrap_or(u8::MAX));
    let _ = packet.write_bytes(name);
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
