use super::FloatOutBoyPackageState;
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use vescpkg_rs::MotorTelemetry;
use vescpkg_rs::{FirmwareFaultWireCode, SystemInstant};

pub(super) const IMU_TIMEOUT_ALERT_ID: u8 = 2;
/// Retained alert transition record capacity matching `FirmwareFaultHistory<20>`.
pub(in crate::package) const ALERTS_HISTORY_CAPACITY: usize = 20;
const FAULT_NAME_MAX_BYTES: usize = 50;
const FAULT_NAME_PREFIX_BYTES: usize = 11;

/// Zero-sized capability tag for the `Main` -> `AppData` alerts history seqlock.
pub(in crate::package) struct AlertsHistoryTag;

const EMPTY_FAULT_RECORD: vescpkg_rs::FirmwareFaultRecord = vescpkg_rs::FirmwareFaultRecord {
    timestamp: SystemInstant::from_ticks(0),
    id: 0,
    active: false,
    code: FirmwareFaultWireCode::from_wire_code(0),
};

#[cfg(test)]
const fn alert_bit_mask(id: u8) -> u32 {
    match id.checked_sub(1) {
        Some(shift) if shift < 32 => 1_u32.wrapping_shl(u32::from_le_bytes([shift, 0, 0, 0])),
        _ => 0,
    }
}

/// Lossless snapshot of `FirmwareFaultHistory<20>` for `AppData` alert queries.
///
/// Mirrors `FirmwareFaultHistory<20>`'s public read API without requiring
/// reconstruction mutators in `vescpkg-rs`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, vescpkg_rs::SeqlockField)]
#[seqlock(default_init)]
pub(in crate::package) struct AlertsHistorySnapshot {
    pub(in crate::package) active_alert_mask: u32,
    pub(in crate::package) firmware_fault_code: FirmwareFaultWireCode,
    pub(in crate::package) fatal_error: bool,
    pub(in crate::package) record_count: u8,
    pub(in crate::package) records: [vescpkg_rs::FirmwareFaultRecord; ALERTS_HISTORY_CAPACITY],
}

impl Default for AlertsHistorySnapshot {
    fn default() -> Self {
        Self {
            active_alert_mask: 0,
            firmware_fault_code: FirmwareFaultWireCode::from_wire_code(0),
            fatal_error: false,
            record_count: 0,
            records: [EMPTY_FAULT_RECORD; ALERTS_HISTORY_CAPACITY],
        }
    }
}

impl AlertsHistorySnapshot {
    /// Copy `history` into a flat snapshot using only `FirmwareFaultHistory`'s public read API.
    #[must_use]
    pub(in crate::package) fn from_history(
        history: &vescpkg_rs::FirmwareFaultHistory<ALERTS_HISTORY_CAPACITY>,
    ) -> Self {
        let mut records = [EMPTY_FAULT_RECORD; ALERTS_HISTORY_CAPACITY];
        let mut count = 0_usize;
        history.for_each_record(|record| {
            let Some(slot) = records.get_mut(count) else {
                return false;
            };
            *slot = record;
            count = count.saturating_add(1);
            true
        });
        Self {
            active_alert_mask: history.active_alert_mask(),
            firmware_fault_code: history.firmware_fault_code(),
            fatal_error: history.fatal_error(),
            record_count: u8::try_from(count).unwrap_or(20),
            records,
        }
    }

    /// Return the bitmask of currently active alert identifiers.
    #[must_use]
    pub(in crate::package) const fn active_alert_mask(&self) -> u32 {
        self.active_alert_mask
    }

    /// Return whether alert identifier `id` (`1..=32`) is currently active.
    #[cfg(test)]
    #[must_use]
    pub(in crate::package) const fn is_alert_active(&self, id: u8) -> bool {
        self.active_alert_mask & alert_bit_mask(id) != 0
    }

    /// Return whether a firmware fault (`id == 1`) is currently active.
    #[cfg(test)]
    #[must_use]
    pub(in crate::package) const fn firmware_fault_active(&self) -> bool {
        self.is_alert_active(vescpkg_rs::FIRMWARE_FAULT_ALERT_ID)
    }

    /// Return the active firmware wire code, or zero when clear.
    #[must_use]
    pub(in crate::package) const fn firmware_fault_code(&self) -> FirmwareFaultWireCode {
        self.firmware_fault_code
    }

    /// Return whether the fatal latch is set.
    #[cfg(test)]
    #[must_use]
    pub(in crate::package) const fn fatal_error(&self) -> bool {
        self.fatal_error
    }

    /// Return the number of retained records (`0..=20`).
    #[cfg(test)]
    #[must_use]
    pub(in crate::package) fn record_count(&self) -> usize {
        usize::from(self.record_count).min(ALERTS_HISTORY_CAPACITY)
    }

    /// Visit all retained records, oldest first.
    pub(in crate::package) fn for_each_record(
        &self,
        mut visit: impl FnMut(vescpkg_rs::FirmwareFaultRecord) -> bool,
    ) {
        let len = usize::from(self.record_count).min(ALERTS_HISTORY_CAPACITY);
        for &record in self.records.iter().take(len) {
            if !visit(record) {
                break;
            }
        }
    }

    /// Visit retained records newer than `since`, oldest first.
    pub(in crate::package) fn for_each_record_since(
        &self,
        since: SystemInstant,
        mut visit: impl FnMut(vescpkg_rs::FirmwareFaultRecord) -> bool,
    ) {
        self.for_each_record(|record| !record.timestamp.is_after(since) || visit(record));
    }
}

struct AlertsScratch<'a> {
    bytes: &'a mut [u8],
    len: usize,
}

impl<'a> AlertsScratch<'a> {
    fn new(bytes: &'a mut [u8]) -> Self {
        Self { bytes, len: 0 }
    }

    fn push(&mut self, value: u8) {
        if let Some(slot) = self.bytes.get_mut(self.len) {
            *slot = value;
        }
        self.len = self.len.saturating_add(1);
    }

    fn extend(&mut self, values: &[u8]) {
        for &value in values {
            self.push(value);
        }
    }

    fn push_u32(&mut self, value: u32) {
        self.extend(&value.to_be_bytes());
    }

    fn set(&mut self, index: usize, value: u8) {
        if let Some(slot) = self.bytes.get_mut(index) {
            *slot = value;
        }
    }

    fn remaining(&self) -> usize {
        self.bytes.len().saturating_sub(self.len)
    }

    fn written_len(&self) -> usize {
        self.len.min(self.bytes.len())
    }
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn handle_alerts_control(&mut self, payload: &[u8]) {
        if payload.first() == Some(&1) {
            self.alert_tracker.clear_fatal();
        }
    }
}

/// Read-only view over retained firmware fault and alert history used by
/// [`encode_alerts_list_view`].
pub(in crate::package) trait AlertHistoryView {
    fn active_alert_mask(&self) -> u32;
    fn firmware_fault_code(&self) -> FirmwareFaultWireCode;
    fn for_each_record(&self, visit: impl FnMut(vescpkg_rs::FirmwareFaultRecord) -> bool);
    fn for_each_record_since(
        &self,
        since: SystemInstant,
        visit: impl FnMut(vescpkg_rs::FirmwareFaultRecord) -> bool,
    );
}

impl<const N: usize> AlertHistoryView for vescpkg_rs::FirmwareFaultHistory<N> {
    fn active_alert_mask(&self) -> u32 {
        Self::active_alert_mask(self)
    }

    fn firmware_fault_code(&self) -> FirmwareFaultWireCode {
        Self::firmware_fault_code(self)
    }

    fn for_each_record(&self, visit: impl FnMut(vescpkg_rs::FirmwareFaultRecord) -> bool) {
        Self::for_each_record(self, visit);
    }

    fn for_each_record_since(
        &self,
        since: SystemInstant,
        visit: impl FnMut(vescpkg_rs::FirmwareFaultRecord) -> bool,
    ) {
        Self::for_each_record_since(self, since, visit);
    }
}

impl AlertHistoryView for AlertsHistorySnapshot {
    fn active_alert_mask(&self) -> u32 {
        Self::active_alert_mask(self)
    }

    fn firmware_fault_code(&self) -> FirmwareFaultWireCode {
        Self::firmware_fault_code(self)
    }

    fn for_each_record(&self, visit: impl FnMut(vescpkg_rs::FirmwareFaultRecord) -> bool) {
        Self::for_each_record(self, visit);
    }

    fn for_each_record_since(
        &self,
        since: SystemInstant,
        visit: impl FnMut(vescpkg_rs::FirmwareFaultRecord) -> bool,
    ) {
        Self::for_each_record_since(self, since, visit);
    }
}

pub(in crate::package) fn encode_alerts_list_view(
    history: &impl AlertHistoryView,
    telemetry: &impl MotorTelemetry,
    payload: &[u8],
    buf: &mut [u8],
) -> usize {
    let since = match payload {
        [a, b, c, d, ..] => SystemInstant::from_ticks(u32::from_be_bytes([*a, *b, *c, *d])),
        _ => SystemInstant::from_ticks(0),
    };
    let mut response = AlertsScratch::new(buf);
    response.push(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID);
    response.push(FloatOutBoyAppDataCommand::AlertsList.id());
    response.push_u32(history.active_alert_mask());
    response.push_u32(0);
    let fault = history.firmware_fault_code();
    response.push(fault.wire_code());
    push_fault_name(&mut response, telemetry, fault);
    let count_index = response.len;
    response.push(0);
    let mut count = 0_u8;
    let mut append_record = |record: vescpkg_rs::FirmwareFaultRecord| {
        if response.remaining() < 58 {
            return false;
        }
        response.push_u32(record.timestamp.as_ticks());
        response.push(record.id);
        response.push(u8::from(record.active));
        response.push(record.code.wire_code());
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
    response.set(count_index, count);
    response.written_len()
}

fn push_fault_name(
    packet: &mut AlertsScratch<'_>,
    telemetry: &impl MotorTelemetry,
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
    packet.push(u8::try_from(name.len()).unwrap_or(u8::MAX));
    packet.extend(name);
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
