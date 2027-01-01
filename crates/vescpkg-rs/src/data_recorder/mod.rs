//! Generic storage-agnostic fixed-record rings and VESC package data-recorder protocol.

use core::num::{NonZeroU8, NonZeroU16};
use core::{error::Error, fmt};

use crate::{SampleRate, SystemInstant, TickDuration, VescSeconds};

mod byte_buffer;
mod ccm_buffer;

pub use byte_buffer::FirmwareByteBuffer;
pub use ccm_buffer::{
    FirmwareDataRecorderBuffer, FirmwareDataRecorderDescriptor,
    FirmwareDataRecorderDescriptorError, FirmwareDataRecorderVersion,
};
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) use ccm_buffer::{reset_host_buffer, set_host_buffer_len};

/// Invalid duration or derived limit in a recorder window configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RecordingWindowError {
    /// Duration must be finite and positive.
    InvalidDuration,
    /// Duration does not fit the recorder's tick or status representation.
    DurationOutOfRange,
    /// Sample rate must be finite, positive, and representable as whole Hz.
    InvalidSampleRate,
    /// Storage capacity or derived decimation exceeds the supported limits.
    DecimationOutOfRange,
}

impl fmt::Display for RecordingWindowError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidDuration => {
                formatter.write_str("recording duration must be finite and positive")
            }
            Self::DurationOutOfRange => {
                formatter.write_str("recording duration exceeds recorder limits")
            }
            Self::InvalidSampleRate => {
                formatter.write_str("sample rate must be finite, positive, and fit whole Hz")
            }
            Self::DecimationOutOfRange => {
                formatter.write_str("recording window decimation exceeds supported limits")
            }
        }
    }
}

impl Error for RecordingWindowError {}

/// Validated target duration for automatic recorder decimation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RecordingWindow {
    duration_seconds: VescSeconds,
    duration_ticks: TickDuration,
}

fn parse_sample_rate_hz(sample_rate: SampleRate) -> Result<NonZeroU16, RecordingWindowError> {
    let rate = sample_rate.as_hertz();
    if !rate.is_finite() || rate < 1.0 || rate > f32::from(u16::MAX) {
        return Err(RecordingWindowError::InvalidSampleRate);
    }
    let rate = vesc_protocol::buffer::saturating_trunc_f32_to_u32(rate);
    NonZeroU16::new(u16::try_from(rate).map_err(|_| RecordingWindowError::InvalidSampleRate)?)
        .ok_or(RecordingWindowError::InvalidSampleRate)
}

impl RecordingWindow {
    /// Validate a duration against recorder ticks and the status duration field.
    ///
    /// # Errors
    ///
    /// Returns [`RecordingWindowError`] when the duration is invalid or out of range.
    pub const fn try_new(duration: VescSeconds) -> Result<Self, RecordingWindowError> {
        let seconds = duration.as_seconds();
        if !seconds.is_finite() || seconds <= 0.0 {
            return Err(RecordingWindowError::InvalidDuration);
        }
        let duration_ticks = duration.saturating_to_ticks();
        if seconds * 100.0 > u16::MAX as f32 || duration_ticks.as_ticks() == 0 {
            return Err(RecordingWindowError::DurationOutOfRange);
        }
        Ok(Self {
            duration_seconds: duration,
            duration_ticks,
        })
    }

    /// Return the configured duration.
    #[must_use]
    pub const fn duration(self) -> VescSeconds {
        self.duration_seconds
    }

    fn decimation_for(
        self,
        sample_rate: SampleRate,
        capacity: usize,
    ) -> Result<NonZeroU8, RecordingWindowError> {
        let rate = parse_sample_rate_hz(sample_rate)?;
        let sample_count = u32::try_from(capacity)
            .map_err(|_| RecordingWindowError::DecimationOutOfRange)?
            .max(1);
        let numerator = u64::from(rate.get())
            .checked_mul(u64::from(self.duration_ticks.as_ticks()))
            .ok_or(RecordingWindowError::DecimationOutOfRange)?;
        let denominator = u64::from(crate::SYSTEM_TICK_RATE_HZ)
            .checked_mul(u64::from(sample_count))
            .ok_or(RecordingWindowError::DecimationOutOfRange)?;
        if denominator
            .checked_mul(u64::from(u8::MAX).saturating_add(1))
            .is_some_and(|limit| numerator >= limit)
        {
            return Err(RecordingWindowError::DecimationOutOfRange);
        }
        // Compute the bounded 8-bit floor quotient without 64-bit integer
        // division, which pulls forbidden libgcc helpers on thumbv7em.
        let mut factor = 0_u8;
        let mut bit = 128_u8;
        while bit > 0 {
            let candidate = factor | bit;
            if denominator
                .checked_mul(u64::from(candidate))
                .is_some_and(|product| product <= numerator)
            {
                factor = candidate;
            }
            bit >>= 1;
        }
        NonZeroU8::new(factor.max(1)).ok_or(RecordingWindowError::DecimationOutOfRange)
    }
}

/// Storage-agnostic cursor for a fixed-capacity circular buffer.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct RingCursor {
    next: usize,
    len: usize,
}

fn advance_ring_index(index: usize, capacity: usize) -> usize {
    index
        .checked_add(1)
        .filter(|next| *next < capacity)
        .unwrap_or(0)
}

impl RingCursor {
    /// Forget all committed slots.
    pub fn clear(&mut self) {
        *self = Self::default();
    }

    /// Return the next write slot if it fits in the current capacity.
    #[must_use]
    pub fn write_slot(self, capacity: usize) -> Option<usize> {
        (self.next < capacity).then_some(self.next)
    }

    /// Commit a successful write and advance the cursor.
    pub fn commit_write(&mut self, capacity: usize) {
        self.next = advance_ring_index(self.next, capacity);
        self.len = self.len.saturating_add(1).min(capacity);
    }

    /// Return the number of committed slots available at this capacity.
    #[must_use]
    pub fn len(self, capacity: usize) -> usize {
        self.len.min(capacity)
    }

    /// Return whether no committed slots are available at this capacity.
    #[must_use]
    pub fn is_empty(self, capacity: usize) -> bool {
        self.len(capacity) == 0
    }

    /// Resolve an oldest-first logical index to a physical storage slot.
    #[must_use]
    pub fn slot_at(self, index: usize, capacity: usize) -> Option<usize> {
        let len = self.len(capacity);
        if index >= len || capacity == 0 {
            return None;
        }
        let oldest = self
            .next
            .checked_add(capacity)?
            .checked_sub(len)?
            .checked_rem(capacity)?;
        oldest.checked_add(index)?.checked_rem(capacity)
    }
}

/// Checked byte storage for a fixed-size record ring.
pub trait FixedRecordStorage {
    /// Return the available byte length.
    fn len(&self) -> usize;

    /// Return whether the storage contains no bytes.
    fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Copy a complete checked range into storage.
    #[must_use]
    fn write(&mut self, offset: usize, bytes: &[u8]) -> bool;

    /// Encode one zero-initialized record at a checked offset. Storage that
    /// can lend a slot may override this to avoid the temporary copy.
    #[must_use]
    fn write_record<const N: usize>(
        &mut self,
        offset: usize,
        encode: impl FnOnce(&mut [u8; N]),
    ) -> bool
    where
        Self: Sized,
    {
        let mut record = [0; N];
        encode(&mut record);
        self.write(offset, &record)
    }

    /// Copy a complete checked range out of storage.
    #[must_use]
    fn read(&self, offset: usize, bytes: &mut [u8]) -> bool;
}

impl<const N: usize> FixedRecordStorage for [u8; N] {
    fn len(&self) -> usize {
        N
    }

    fn write(&mut self, offset: usize, bytes: &[u8]) -> bool {
        let Some(target) = offset
            .checked_add(bytes.len())
            .and_then(|end| self.get_mut(offset..end))
        else {
            return false;
        };
        target.copy_from_slice(bytes);
        true
    }

    fn read(&self, offset: usize, bytes: &mut [u8]) -> bool {
        let Some(source) = offset
            .checked_add(bytes.len())
            .and_then(|end| self.get(offset..end))
        else {
            return false;
        };
        bytes.copy_from_slice(source);
        true
    }
}

impl<T: FixedRecordStorage> FixedRecordStorage for Option<T> {
    fn len(&self) -> usize {
        self.as_ref().map_or(0, FixedRecordStorage::len)
    }

    fn write(&mut self, offset: usize, bytes: &[u8]) -> bool {
        self.as_mut()
            .is_some_and(|storage| storage.write(offset, bytes))
    }

    fn write_record<const N: usize>(
        &mut self,
        offset: usize,
        encode: impl FnOnce(&mut [u8; N]),
    ) -> bool {
        self.as_mut()
            .is_some_and(|storage| storage.write_record(offset, encode))
    }

    fn read(&self, offset: usize, bytes: &mut [u8]) -> bool {
        self.as_ref()
            .is_some_and(|storage| storage.read(offset, bytes))
    }
}

/// A checked oldest-first ring over fixed-size records in caller-owned storage.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FixedRecordRing<S, const RECORD_SIZE: usize> {
    cursor: RingCursor,
    storage: S,
}

impl<S: FixedRecordStorage, const RECORD_SIZE: usize> FixedRecordRing<S, RECORD_SIZE> {
    /// Build an empty record ring over `storage`.
    pub const fn new(storage: S) -> Self {
        Self {
            cursor: RingCursor { next: 0, len: 0 },
            storage,
        }
    }

    /// Replace the backing storage and forget all prior records.
    pub fn replace_storage(&mut self, storage: S) {
        self.storage = storage;
        self.clear();
    }

    /// Forget all committed records and replace storage, returning the prior storage.
    #[must_use]
    pub fn swap_storage(&mut self, storage: S) -> S {
        self.clear();
        core::mem::replace(&mut self.storage, storage)
    }

    /// Forget all committed records and take the storage, leaving [`Default::default()`].
    #[must_use]
    pub fn take_storage(&mut self) -> S
    where
        S: Default,
    {
        self.clear();
        core::mem::take(&mut self.storage)
    }

    /// Forget all committed records without modifying storage bytes.
    pub fn clear(&mut self) {
        self.cursor.clear();
    }

    /// Return the underlying backing storage length in bytes.
    #[must_use]
    pub fn storage_byte_len(&self) -> usize {
        self.storage.len()
    }

    /// Return the number of complete records the storage can retain.
    #[must_use]
    pub fn capacity(&self) -> usize {
        self.storage.len().checked_div(RECORD_SIZE).unwrap_or(0)
    }

    /// Return the number of committed records.
    #[must_use]
    pub fn len(&self) -> usize {
        self.cursor.len(self.capacity())
    }

    /// Return whether no records are committed.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Append one record, overwriting the oldest record when full.
    #[must_use]
    pub fn push(&mut self, record: &[u8; RECORD_SIZE]) -> bool {
        self.push_using(|storage, offset| storage.write(offset, record))
    }

    fn push_using(&mut self, write: impl FnOnce(&mut S, usize) -> bool) -> bool {
        let capacity = self.capacity();
        let Some(slot) = self.cursor.write_slot(capacity) else {
            return false;
        };
        // The slot is below storage.len() / RECORD_SIZE, so its byte offset fits.
        if !write(&mut self.storage, slot * RECORD_SIZE) {
            return false;
        }
        self.cursor.commit_write(capacity);
        true
    }

    /// Copy one oldest-first logical record from storage.
    #[must_use]
    pub fn get(&self, index: usize) -> Option<[u8; RECORD_SIZE]> {
        let mut record = [0; RECORD_SIZE];
        self.read_into(index, &mut record).then_some(record)
    }

    /// Copy one oldest-first logical record directly into caller-owned storage.
    #[must_use]
    pub fn read_into(&self, index: usize, dst: &mut [u8; RECORD_SIZE]) -> bool {
        let capacity = self.capacity();
        let Some(offset) = self
            .cursor
            .slot_at(index, capacity)
            .and_then(|slot| slot.checked_mul(RECORD_SIZE))
        else {
            return false;
        };
        self.storage.read(offset, dst)
    }
}

/// Fixed-record storage with sample-rate bookkeeping and every-N decimation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DecimationMode {
    Auto(NonZeroU8),
    Manual(NonZeroU8),
}

impl DecimationMode {
    const fn factor(self) -> NonZeroU8 {
        match self {
            Self::Auto(factor) | Self::Manual(factor) => factor,
        }
    }

    const fn is_auto(self) -> bool {
        match self {
            Self::Auto(_) => true,
            Self::Manual(_) => false,
        }
    }

    const fn with_factor(self, factor: NonZeroU8) -> Self {
        match self {
            Self::Auto(_) => Self::Auto(factor),
            Self::Manual(_) => Self::Manual(factor),
        }
    }
}

/// Every-N phase owned by the sample producer. Reset on recording start,
/// retaining the phase when the interval changes within a recording.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct SampleDecimator(u8);

/// Timestamp selected by a producer for recording without a second decimation.
#[derive(Debug, PartialEq, Eq)]
pub struct DueSample([u8; 4]);

impl SampleDecimator {
    fn advance(&mut self, every: NonZeroU8) -> bool {
        self.0 = self.0.wrapping_add(1);
        if self.0 < every.get() {
            return false;
        }
        self.0 = 0;
        true
    }

    /// Select the Nth input before constructing its payload. Pass the result
    /// to [`DataRecorder::record_due_with`] on the consumer side.
    #[must_use]
    pub fn select(&mut self, every: NonZeroU8, captured: SystemInstant) -> Option<DueSample> {
        self.advance(every)
            .then_some(DueSample(captured.as_ticks().to_ne_bytes()))
    }
}

/// Fixed-record storage with sample-rate bookkeeping and every-N decimation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DecimatedRecordRing<S, const RECORD_SIZE: usize> {
    records: FixedRecordRing<S, RECORD_SIZE>,
    decimation: DecimationMode,
    decimator: SampleDecimator,
    sample_rate_hz: NonZeroU16,
}

impl<S: FixedRecordStorage, const RECORD_SIZE: usize> DecimatedRecordRing<S, RECORD_SIZE> {
    /// Build an empty recorder at the given whole-Hz sample rate.
    pub const fn new(storage: S, sample_rate_hz: NonZeroU16) -> Self {
        Self {
            records: FixedRecordRing::new(storage),
            decimation: DecimationMode::Auto(NonZeroU8::MIN),
            decimator: SampleDecimator(0),
            sample_rate_hz,
        }
    }

    /// Forget prior records, restart decimation, and replace the backing storage.
    pub fn replace_storage(&mut self, storage: S) {
        self.decimator = SampleDecimator::default();
        self.records.replace_storage(storage);
    }

    /// Forget prior records, restart decimation, and swap storage, returning the prior storage.
    #[must_use]
    pub fn swap_storage(&mut self, storage: S) -> S {
        self.decimator = SampleDecimator::default();
        self.records.swap_storage(storage)
    }

    /// Forget prior records, restart decimation, and take storage, leaving [`Default::default()`].
    #[must_use]
    pub fn take_storage(&mut self) -> S
    where
        S: Default,
    {
        self.decimator = SampleDecimator::default();
        self.records.take_storage()
    }

    /// Forget prior records and restart the every-N sample counter.
    pub fn reset(&mut self) {
        self.records.clear();
        self.decimator = SampleDecimator::default();
    }

    /// Return whether the current input sample should be recorded.
    pub fn sample_due(&mut self) -> bool {
        self.decimator.advance(self.decimation.factor())
    }

    /// Return the underlying backing storage length in bytes.
    #[must_use]
    pub fn storage_byte_len(&self) -> usize {
        self.records.storage_byte_len()
    }

    /// Set the every-N sample factor.
    pub const fn set_decimation(&mut self, decimation: NonZeroU8) {
        self.decimation = DecimationMode::Manual(decimation);
    }

    /// Return the every-N sample factor.
    #[must_use]
    pub const fn decimation(&self) -> NonZeroU8 {
        self.decimation.factor()
    }

    /// Update the live sample rate and optionally derive decimation for a target window.
    ///
    /// # Errors
    ///
    /// Returns [`RecordingWindowError`] if the sample rate or derived window is unsupported.
    pub fn configure_sample_rate(
        &mut self,
        sample_rate: SampleRate,
        window: Option<RecordingWindow>,
    ) -> Result<(), RecordingWindowError> {
        let sample_rate_hz = parse_sample_rate_hz(sample_rate)?;
        let effective_sample_rate = SampleRate::from_hertz(f32::from(sample_rate_hz.get()));
        let next_decimation = if self.decimation.is_auto() {
            window
                .map(|window| window.decimation_for(effective_sample_rate, self.capacity()))
                .transpose()?
        } else {
            None
        };
        self.sample_rate_hz = sample_rate_hz;
        if let Some(decimation) = next_decimation {
            self.decimation = DecimationMode::Auto(decimation);
        }
        Ok(())
    }

    /// Derive every-N decimation for a validated full-buffer target duration.
    ///
    /// # Errors
    ///
    /// Returns [`RecordingWindowError`] if the derived decimation exceeds its supported range.
    pub fn recalculate_decimation(
        &mut self,
        window: RecordingWindow,
    ) -> Result<(), RecordingWindowError> {
        let sample_rate = SampleRate::from_hertz(f32::from(self.sample_rate_hz.get()));
        let decimation = window.decimation_for(sample_rate, self.capacity())?;
        self.decimation = self.decimation.with_factor(decimation);
        Ok(())
    }

    /// Return the full-capacity recording duration in centiseconds.
    #[must_use]
    pub fn recording_duration_centiseconds(&self) -> u16 {
        self.recording_duration_centiseconds_at_capacity(self.capacity())
    }

    /// Return the recording duration for an explicit logical record capacity.
    #[must_use]
    pub fn recording_duration_centiseconds_at_capacity(&self, capacity: usize) -> u16 {
        let capacity = u32::try_from(capacity).unwrap_or(u32::MAX);
        let duration = capacity
            .saturating_mul(100)
            .checked_div(u32::from(self.sample_rate_hz.get()))
            .unwrap_or(0);
        u16::try_from(duration).unwrap_or(u16::MAX)
    }

    /// Return the number of complete records the storage can retain.
    #[must_use]
    pub fn capacity(&self) -> usize {
        self.records.capacity()
    }

    /// Return the number of committed records.
    #[must_use]
    pub fn len(&self) -> usize {
        self.records.len()
    }

    /// Return whether no records are committed.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.records.is_empty()
    }

    /// Append one record, overwriting the oldest record when full.
    #[must_use]
    pub fn push(&mut self, record: &[u8; RECORD_SIZE]) -> bool {
        self.records.push(record)
    }

    /// Copy one oldest-first logical record from storage.
    #[must_use]
    pub fn get(&self, index: usize) -> Option<[u8; RECORD_SIZE]> {
        self.records.get(index)
    }

    /// Copy one oldest-first logical record directly into caller-owned storage.
    #[must_use]
    pub fn read_into(&self, index: usize, dst: &mut [u8; RECORD_SIZE]) -> bool {
        self.records.read_into(index, dst)
    }
}

bitflags::bitflags! {
    /// Standard VESC package data-recorder state flags.
    #[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
    pub struct DataRecorderFlags: u8 {
        /// Data recording is active.
        const RECORDING = 1 << 0;
        /// Recording starts automatically when the package engages.
        const AUTOSTART = 1 << 1;
        /// Recording stops automatically when the package disengages.
        const AUTOSTOP = 1 << 2;
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RecordingState {
    Stopped,
    Recording { last_timestamp: SystemInstant },
}

impl RecordingState {
    const fn is_recording(self) -> bool {
        match self {
            Self::Stopped => false,
            Self::Recording { .. } => true,
        }
    }
}

/// A complete recorder operation, ready to apply under the recorder lock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DataRecorderRequest {
    /// Read the current status without changing policy.
    Status,
    /// Start or stop capture.
    Record(bool),
    /// Set automatic start on engagement.
    AutoStart(bool),
    /// Set automatic stop on disengagement.
    AutoStop(bool),
    /// Choose a manual sample interval.
    Decimation(NonZeroU8),
    /// Stop capture and retrieve the field header.
    Header,
    /// Read records starting at a logical sample offset.
    Data(u32),
}

/// Reason a recorder packet cannot be dispatched.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RequestError {
    /// Missing operation or subcommand.
    MissingData,
    /// Missing control value.
    MissingValue,
    /// Truncated record offset.
    MissingOffset,
    /// Unrecognized operation.
    Unknown,
}

impl TryFrom<&[u8]> for DataRecorderRequest {
    type Error = RequestError;

    fn try_from(payload: &[u8]) -> Result<Self, Self::Error> {
        match payload {
            [] | [_] => Err(RequestError::MissingData),
            [1, 0, ..] => Ok(Self::Status),
            [1, _] => Err(RequestError::MissingValue),
            [1, command, value, ..] => Ok(match command {
                1 => Self::Record(*value != 0),
                2 => Self::AutoStart(*value != 0),
                3 => Self::AutoStop(*value != 0),
                4 => Self::Decimation(NonZeroU8::new(*value).unwrap_or(NonZeroU8::MIN)),
                _ => Self::Status,
            }),
            [2, 1, ..] => Ok(Self::Header),
            [2, 2, a, b, c, d, ..] => Ok(Self::Data(u32::from_be_bytes([*a, *b, *c, *d]))),
            [2, 2, ..] => Err(RequestError::MissingOffset),
            _ => Err(RequestError::Unknown),
        }
    }
}

/// Reply action selected by the standard VESC package recorder request protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DataRecorderReply {
    /// The request is malformed, unknown, or unavailable and needs no reply.
    None,
    /// Return the current recorder status.
    Status,
    /// Stop recording and return the package-specific field header.
    Header,
    /// Return recorded data beginning at the given logical sample offset.
    Data(u32),
}

/// Package-specific command IDs and header bytes for the standard recorder wire protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DataRecorderProtocol<const HEADER_SIZE: usize, const DATA_RESPONSE_CAPACITY: usize> {
    package_id: u8,
    status_command: u8,
    header_command: u8,
    data_command: u8,
    header: [u8; HEADER_SIZE],
}

impl<const HEADER_SIZE: usize, const DATA_RESPONSE_CAPACITY: usize>
    DataRecorderProtocol<HEADER_SIZE, DATA_RESPONSE_CAPACITY>
{
    /// Describe one package's recorder response commands and field header.
    #[must_use]
    pub const fn new(
        package_id: u8,
        status_command: u8,
        header_command: u8,
        data_command: u8,
        header: [u8; HEADER_SIZE],
    ) -> Self {
        Self {
            package_id,
            status_command,
            header_command,
            data_command,
            header,
        }
    }
}

/// Fixed-storage state for the standard VESC package data-recorder protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DataRecorder<S, const RECORD_SIZE: usize> {
    policy_flags: DataRecorderFlags,
    session: u16,
    state: RecordingState,
    records: DecimatedRecordRing<S, RECORD_SIZE>,
}

impl<S: FixedRecordStorage, const RECORD_SIZE: usize> DataRecorder<S, RECORD_SIZE> {
    /// Build an empty recorder with the standard autostart and autostop policy.
    pub const fn new(storage: S, sample_rate_hz: NonZeroU16) -> Self {
        Self {
            policy_flags: DataRecorderFlags::AUTOSTART.union(DataRecorderFlags::AUTOSTOP),
            session: 0,
            state: RecordingState::Stopped,
            records: DecimatedRecordRing::new(storage, sample_rate_hz),
        }
    }

    /// Replace storage, stop recording, and configure a validated target window.
    ///
    /// # Errors
    ///
    /// Returns [`RecordingWindowError`] if the new storage and window imply unsupported decimation.
    pub fn initialize(
        &mut self,
        storage: S,
        window: RecordingWindow,
    ) -> Result<(), RecordingWindowError> {
        let capacity = storage.len().checked_div(RECORD_SIZE).unwrap_or(0);
        let sample_rate = SampleRate::from_hertz(f32::from(self.records.sample_rate_hz.get()));
        let decimation = window.decimation_for(sample_rate, capacity)?;
        self.records.replace_storage(storage);
        self.stop();
        self.records.decimation = DecimationMode::Auto(decimation);
        Ok(())
    }

    /// Replace storage, clear prior records, and stop recording.
    pub fn replace_storage(&mut self, storage: S) {
        let _ = self.swap_storage(storage);
    }

    /// Stop recording, clear prior records, and swap storage, returning the prior storage.
    #[must_use]
    pub fn swap_storage(&mut self, storage: S) -> S {
        self.stop();
        self.records.swap_storage(storage)
    }

    /// Stop recording, clear prior records, and take storage, leaving [`Default::default()`].
    #[must_use]
    pub fn take_storage(&mut self) -> S
    where
        S: Default,
    {
        self.stop();
        self.records.take_storage()
    }

    /// Return whether at least one complete record fits in storage.
    #[must_use]
    pub fn has_capability(&self) -> bool {
        self.records.capacity() > 0
    }

    /// Return the underlying backing storage length in bytes.
    #[must_use]
    pub fn storage_byte_len(&self) -> usize {
        self.records.storage_byte_len()
    }

    /// Return the configured recorder state flags.
    #[must_use]
    pub const fn flags(&self) -> DataRecorderFlags {
        if self.state.is_recording() {
            self.policy_flags.union(DataRecorderFlags::RECORDING)
        } else {
            self.policy_flags
        }
    }

    /// Return live flags only when recorder storage is available.
    #[must_use]
    pub fn available_flags(&self) -> DataRecorderFlags {
        if self.has_capability() {
            self.flags()
        } else {
            DataRecorderFlags::empty()
        }
    }

    /// Start or stop recording when the corresponding automatic policy is enabled.
    #[inline]
    pub fn trigger(&mut self, engage: bool) {
        if self.policy_flags.contains(DataRecorderFlags::AUTOSTART) && engage {
            self.start();
        } else if self.policy_flags.contains(DataRecorderFlags::AUTOSTOP) && !engage {
            self.stop();
        }
    }

    /// Active recording generation and every-N interval for a separate producer.
    /// The wrapping generation changes on every start, including a restart
    /// between producer calls. A rate update alone keeps the same generation.
    #[must_use]
    pub const fn sampling_schedule(&self) -> Option<(u16, NonZeroU8)> {
        if self.state.is_recording() {
            Some((self.session, self.records.decimation()))
        } else {
            None
        }
    }

    /// Clear prior samples and start recording when storage is available.
    pub fn start(&mut self) {
        self.records.reset();
        self.state = if self.has_capability() {
            self.session = self.session.wrapping_add(1);
            RecordingState::Recording {
                last_timestamp: SystemInstant::from_ticks(0),
            }
        } else {
            RecordingState::Stopped
        };
    }

    /// Stop recording without clearing samples.
    pub fn stop(&mut self) {
        self.state = RecordingState::Stopped;
    }

    /// Record one sample when active and due, making its leading timestamp monotonic.
    #[must_use]
    pub fn sample(&mut self, sample: [u8; RECORD_SIZE]) -> bool {
        let Some(timestamp_bytes) = sample.get(..4).and_then(|bytes| bytes.try_into().ok()) else {
            return false;
        };
        self.sample_with(
            SystemInstant::from_ticks(u32::from_be_bytes(timestamp_bytes)),
            |target| target[4..].copy_from_slice(&sample[4..]),
        )
    }

    /// Encode and record one sample only when recording is active and decimation is due.
    ///
    /// The encoder is called after eligibility and decimation checks. The leading four bytes of
    /// the provided record are initialized with the recorder's monotonic timestamp before the
    /// encoder runs, matching [`Self::sample`]. The encoder should fill the remaining bytes and
    /// preserve the timestamp prefix.
    #[must_use]
    pub fn sample_with(
        &mut self,
        captured: SystemInstant,
        encode: impl FnOnce(&mut [u8; RECORD_SIZE]),
    ) -> bool {
        let RecordingState::Recording { last_timestamp } = self.state else {
            return false;
        };
        if RECORD_SIZE < 4 || !self.records.sample_due() {
            return false;
        }
        self.record_selected(captured, last_timestamp, encode)
    }

    /// Store a sample selected upstream. This preserves the timestamp and
    /// active-recording checks without advancing the ring's local phase.
    /// Use only one decimation owner per recording.
    #[must_use]
    pub fn record_due_with(
        &mut self,
        DueSample(captured): DueSample,
        encode: impl FnOnce(&mut [u8; RECORD_SIZE]),
    ) -> bool {
        let captured = SystemInstant::from_ticks(u32::from_ne_bytes(captured));
        let RecordingState::Recording { last_timestamp } = self.state else {
            return false;
        };
        if RECORD_SIZE < 4 {
            return false;
        }
        self.record_selected(captured, last_timestamp, encode)
    }

    fn record_selected(
        &mut self,
        captured: SystemInstant,
        last_timestamp: SystemInstant,
        encode: impl FnOnce(&mut [u8; RECORD_SIZE]),
    ) -> bool {
        let timestamp = if self.records.is_empty() {
            SystemInstant::from_ticks(captured.as_ticks().max(1))
        } else if captured.is_after(last_timestamp) {
            captured
        } else {
            last_timestamp.wrapping_add(TickDuration::from_ticks(1))
        };
        let write = |slot: &mut [u8; RECORD_SIZE]| {
            if let Some(prefix) = slot.first_chunk_mut::<4>() {
                *prefix = timestamp.as_ticks().to_be_bytes();
                encode(slot);
            }
        };
        let ring = &mut self.records.records;
        // An unwinding encoder must not damage the oldest committed record.
        // Firmware aborts on panic and can always write directly.
        let stored = if cfg!(panic = "unwind") && ring.len() == ring.capacity() {
            let mut sample = [0; RECORD_SIZE];
            write(&mut sample);
            ring.push(&sample)
        } else {
            ring.push_using(|storage, offset| storage.write_record(offset, write))
        };
        if stored {
            self.state = RecordingState::Recording {
                last_timestamp: timestamp,
            };
        }
        stored
    }

    /// Append a pre-encoded sample directly when recording is active and decimation is due,
    /// without modifying leading timestamp bytes.
    #[must_use]
    pub fn sample_raw(&mut self, sample: [u8; RECORD_SIZE]) -> bool {
        if !self.state.is_recording() || !self.records.sample_due() {
            return false;
        }
        self.records.push(&sample)
    }

    /// Apply one standard recorder request and return the package-specific reply action.
    #[must_use]
    pub fn handle_request(&mut self, payload: &[u8]) -> DataRecorderReply {
        DataRecorderRequest::try_from(payload).map_or(DataRecorderReply::None, |request| {
            self.apply_request(request)
        })
    }

    /// Apply a parsed request. Controls remain available without storage.
    #[must_use]
    pub fn apply_request(&mut self, request: DataRecorderRequest) -> DataRecorderReply {
        use DataRecorderRequest as Request;
        match request {
            Request::Record(true) => self.start(),
            Request::Record(false) => self.stop(),
            Request::AutoStart(enabled) => {
                self.policy_flags.set(DataRecorderFlags::AUTOSTART, enabled);
            }
            Request::AutoStop(enabled) => {
                self.policy_flags.set(DataRecorderFlags::AUTOSTOP, enabled);
            }
            Request::Decimation(interval) => self.records.set_decimation(interval),
            Request::Status => (),
            Request::Header | Request::Data(_) if !self.has_capability() => {
                return DataRecorderReply::None;
            }
            Request::Header => {
                self.stop();
                return DataRecorderReply::Header;
            }
            Request::Data(offset) => return DataRecorderReply::Data(offset),
        }
        DataRecorderReply::Status
    }

    /// Encode a selected reply into caller-provided storage.
    ///
    /// Returns the number of bytes written, or `None` when there is no reply or
    /// the buffer cannot hold its fixed header. Data replies contain only whole records.
    #[must_use]
    pub fn write_reply<const HEADER_SIZE: usize, const DATA_RESPONSE_CAPACITY: usize>(
        &self,
        action: DataRecorderReply,
        protocol: &DataRecorderProtocol<HEADER_SIZE, DATA_RESPONSE_CAPACITY>,
        reported_capacity: Option<usize>,
        response: &mut [u8],
    ) -> Option<usize> {
        match action {
            DataRecorderReply::None => None,
            DataRecorderReply::Status => {
                let duration = reported_capacity
                    .map_or_else(
                        || self.records.recording_duration_centiseconds(),
                        |capacity| {
                            self.records
                                .recording_duration_centiseconds_at_capacity(capacity)
                        },
                    )
                    .to_be_bytes();
                response.get_mut(..7)?.copy_from_slice(&[
                    protocol.package_id,
                    protocol.status_command,
                    u8::from(self.has_capability()),
                    self.flags().bits(),
                    self.records.decimation().get(),
                    duration[0],
                    duration[1],
                ]);
                Some(7)
            }
            DataRecorderReply::Header => {
                if HEADER_SIZE < 6 {
                    return None;
                }
                let header = response.get_mut(..HEADER_SIZE)?;
                header.copy_from_slice(&protocol.header);
                *header.get_mut(1)? = protocol.header_command;
                header.get_mut(2..6)?.copy_from_slice(
                    &u32::try_from(self.records.len())
                        .unwrap_or(u32::MAX)
                        .to_be_bytes(),
                );
                Some(HEADER_SIZE)
            }
            DataRecorderReply::Data(offset) => {
                if self.records.is_empty() {
                    return None;
                }
                let (header, data) = response.split_at_mut_checked(6)?;
                let offset_bytes = offset.to_be_bytes();
                header.copy_from_slice(&[
                    protocol.package_id,
                    protocol.data_command,
                    offset_bytes[0],
                    offset_bytes[1],
                    offset_bytes[2],
                    offset_bytes[3],
                ]);
                let mut written = 6;
                let mut index = usize::try_from(offset).unwrap_or(usize::MAX);
                if RECORD_SIZE != 0 {
                    for target in data.as_chunks_mut::<RECORD_SIZE>().0 {
                        if !self.records.read_into(index, target) {
                            break;
                        }
                        written += RECORD_SIZE;
                        index = index.saturating_add(1);
                    }
                }
                Some(written)
            }
        }
    }

    /// Apply one recorder request and emit its standard package wire response, if any.
    pub fn reply_to_request<const HEADER_SIZE: usize, const DATA_RESPONSE_CAPACITY: usize>(
        &mut self,
        payload: &[u8],
        protocol: &DataRecorderProtocol<HEADER_SIZE, DATA_RESPONSE_CAPACITY>,
        reported_capacity: Option<usize>,
        reply: &mut impl FnMut(&[u8]) -> bool,
    ) {
        let action = self.handle_request(payload);
        let mut send = |response: &mut [u8], limit: usize| {
            if let Some(len) = self.write_reply(action, protocol, reported_capacity, response) {
                let _ = reply(response.get(..len.min(limit)).unwrap_or_default());
            }
        };
        match action {
            DataRecorderReply::None => {}
            DataRecorderReply::Status => {
                send(&mut [0; 7], 7);
            }
            DataRecorderReply::Header => {
                send(&mut [0; HEADER_SIZE], HEADER_SIZE);
            }
            DataRecorderReply::Data(_) => {
                // The original fixed writer emitted a truncated prefix for capacities below six.
                if DATA_RESPONSE_CAPACITY < 6 {
                    send(&mut [0; 6], DATA_RESPONSE_CAPACITY);
                } else {
                    send(&mut [0; DATA_RESPONSE_CAPACITY], DATA_RESPONSE_CAPACITY);
                }
            }
        }
    }

    /// Borrow the fixed-record ring and its sample-rate bookkeeping.
    #[must_use]
    pub const fn records(&self) -> &DecimatedRecordRing<S, RECORD_SIZE> {
        &self.records
    }

    /// Mutably borrow the fixed-record ring and its sample-rate bookkeeping.
    pub const fn records_mut(&mut self) -> &mut DecimatedRecordRing<S, RECORD_SIZE> {
        &mut self.records
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::Cell;

    #[test]
    fn a_cursor_outside_the_current_capacity_has_no_write_slot() {
        let mut cursor = RingCursor::default();
        cursor.commit_write(2);
        assert_eq!(cursor.write_slot(1), None);
        assert_eq!(cursor.write_slot(2), Some(1));
    }

    #[test]
    fn rejected_sample_writes_do_not_commit_the_cursor_or_timestamp() {
        struct RejectWrites;
        impl FixedRecordStorage for RejectWrites {
            fn len(&self) -> usize {
                12
            }
            fn write(&mut self, _: usize, _: &[u8]) -> bool {
                false
            }
            fn read(&self, _: usize, _: &mut [u8]) -> bool {
                false
            }
        }
        let mut recorder = DataRecorder::<_, 6>::new(RejectWrites, NonZeroU16::MIN);
        recorder.start();
        let before = recorder.state;
        assert!(!recorder.sample_with(SystemInstant::from_ticks(10), |slot| slot[4] = 3));
        assert_eq!(recorder.state, before);
        assert!(recorder.records().is_empty());
    }

    #[test]
    #[cfg(panic = "unwind")]
    fn unwinding_encoder_preserves_a_full_ring() {
        use std::panic::{AssertUnwindSafe, catch_unwind};
        let mut recorder =
            DataRecorder::<_, 6>::new(FirmwareDataRecorderBuffer::for_test(6), NonZeroU16::MIN);
        recorder.start();
        assert!(recorder.sample([0, 0, 0, 10, 1, 2]));
        let failed = catch_unwind(AssertUnwindSafe(|| {
            let _ = recorder.sample_with(SystemInstant::from_ticks(15), |slot| {
                slot[5] = 99;
                panic!("encoder interrupted");
            });
        }));
        assert!(failed.is_err());
        assert_eq!(recorder.records().get(0), Some([0, 0, 0, 10, 1, 2]));
        assert!(recorder.sample_with(SystemInstant::from_ticks(10), |slot| slot[4] = 7));
        assert_eq!(recorder.records().get(0), Some([0, 0, 0, 11, 7, 0]));
    }

    #[test]
    fn default_ring_cursor_is_empty() {
        assert_eq!(RingCursor::default().len(24), 0);
    }

    #[test]
    fn ring_cursor_preserves_newest_slots_across_capacities_and_wraps() {
        for capacity in 0_usize..=32 {
            for writes in 0..=capacity.saturating_mul(3).saturating_add(1) {
                let mut ring = RingCursor::default();
                for _ in 0..writes {
                    if ring.write_slot(capacity).is_some() {
                        ring.commit_write(capacity);
                    }
                }

                let len = writes.min(capacity);
                assert_eq!(ring.len(capacity), len);
                for index in 0..len {
                    let expected = writes.saturating_sub(len).saturating_add(index) % capacity;
                    assert_eq!(ring.slot_at(index, capacity), Some(expected));
                }
                assert_eq!(ring.slot_at(len, capacity), None);
            }
        }
    }

    #[test]
    fn fixed_record_ring_keeps_latest_records_in_oldest_first_order() {
        let mut records = FixedRecordRing::<[u8; 6], 2>::new([0; 6]);
        for record in [[1, 2], [3, 4], [5, 6], [7, 8]] {
            assert!(records.push(&record));
        }

        assert_eq!(records.len(), 3);
        assert_eq!(records.get(0), Some([3, 4]));
        assert_eq!(records.get(1), Some([5, 6]));
        assert_eq!(records.get(2), Some([7, 8]));
        assert_eq!(records.get(3), None);
    }

    #[test]
    fn replacing_optional_record_storage_clears_and_disables_the_ring() {
        let mut records = FixedRecordRing::<Option<[u8; 4]>, 2>::new(Some([0; 4]));
        assert!(records.push(&[1, 2]));

        records.replace_storage(None);

        assert_eq!(records.capacity(), 0);
        assert!(records.is_empty());
        assert!(!records.push(&[3, 4]));
        assert_eq!(records.get(0), None);
    }

    #[test]
    fn decimated_record_ring_records_every_nth_sample_and_reset_restarts_the_count() {
        let mut records =
            DecimatedRecordRing::<[u8; 6], 2>::new([0; 6], NonZeroU16::new(620).unwrap());
        records.set_decimation(NonZeroU8::new(3).unwrap());

        assert!(!records.sample_due());
        assert!(!records.sample_due());
        assert!(records.sample_due());
        assert!(records.push(&[1, 2]));
        assert_eq!(records.get(0), Some([1, 2]));

        assert!(!records.sample_due());
        records.reset();
        assert!(!records.sample_due());
        assert!(!records.sample_due());
        assert!(records.sample_due());
    }

    #[test]
    fn decimation_policy_transitions_from_auto_to_manual_without_losing_its_factor() {
        let mut records =
            DecimatedRecordRing::<[u8; 48], 2>::new([0; 48], NonZeroU16::new(620).unwrap());
        let window = RecordingWindow::try_new(VescSeconds::from_seconds(10.0)).unwrap();

        assert_eq!(records.decimation, DecimationMode::Auto(NonZeroU8::MIN));
        records
            .configure_sample_rate(SampleRate::from_hertz(48.0), Some(window))
            .unwrap();
        assert_eq!(
            records.decimation,
            DecimationMode::Auto(NonZeroU8::new(20).unwrap())
        );

        records.set_decimation(NonZeroU8::new(3).unwrap());
        records
            .configure_sample_rate(SampleRate::from_hertz(96.0), Some(window))
            .unwrap();
        assert_eq!(
            records.decimation,
            DecimationMode::Manual(NonZeroU8::new(3).unwrap())
        );

        records.recalculate_decimation(window).unwrap();
        assert_eq!(
            records.decimation,
            DecimationMode::Manual(NonZeroU8::new(40).unwrap())
        );
        records
            .configure_sample_rate(SampleRate::from_hertz(48.0), Some(window))
            .unwrap();
        assert_eq!(
            records.decimation,
            DecimationMode::Manual(NonZeroU8::new(40).unwrap())
        );
    }

    #[test]
    fn recorder_lifecycle_keeps_recording_flag_timestamp_and_samples_consistent() {
        let mut recorder = DataRecorder::<[u8; 12], 4>::new([0; 12], NonZeroU16::new(100).unwrap());

        assert_eq!(recorder.state, RecordingState::Stopped);
        assert!(!recorder.flags().contains(DataRecorderFlags::RECORDING));
        assert!(!recorder.sample([0; 4]));

        recorder.start();
        assert_eq!(
            recorder.state,
            RecordingState::Recording {
                last_timestamp: SystemInstant::from_ticks(0)
            }
        );
        assert!(recorder.flags().contains(DataRecorderFlags::RECORDING));
        assert!(recorder.sample([0; 4]));
        assert_eq!(
            recorder.state,
            RecordingState::Recording {
                last_timestamp: SystemInstant::from_ticks(1)
            }
        );

        recorder.stop();
        assert_eq!(recorder.state, RecordingState::Stopped);
        assert!(!recorder.flags().contains(DataRecorderFlags::RECORDING));
        assert_eq!(recorder.records().len(), 1);
        assert!(!recorder.sample([0; 4]));

        recorder.start();
        assert!(recorder.records().is_empty());
        assert_eq!(
            recorder.state,
            RecordingState::Recording {
                last_timestamp: SystemInstant::from_ticks(0)
            }
        );
    }

    #[test]
    fn unavailable_recorder_cannot_enter_the_recording_state() {
        let mut recorder =
            DataRecorder::<Option<[u8; 12]>, 4>::new(None, NonZeroU16::new(100).unwrap());

        recorder.start();

        assert_eq!(recorder.state, RecordingState::Stopped);
        assert!(!recorder.flags().contains(DataRecorderFlags::RECORDING));
        assert!(!recorder.sample([0; 4]));
    }

    #[test]
    fn only_a_real_start_changes_the_producer_session() {
        let mut recorder = DataRecorder::<[u8; 24], 6>::new([0; 24], NonZeroU16::MIN);
        assert_eq!(recorder.sampling_schedule(), None);
        recorder.trigger(true);
        let (first, _) = recorder.sampling_schedule().unwrap();
        let every = NonZeroU8::MAX;
        let _ = recorder.apply_request(DataRecorderRequest::Decimation(every));
        let _ = recorder.apply_request(DataRecorderRequest::AutoStart(false));
        recorder.trigger(true);
        assert_eq!(recorder.sampling_schedule(), Some((first, every)));
        let _ = recorder.apply_request(DataRecorderRequest::Record(true));
        assert_ne!(recorder.sampling_schedule().unwrap().0, first);
        recorder.trigger(false);
        assert_eq!(recorder.sampling_schedule(), None);
        recorder.session = u16::MAX;
        recorder.start();
        assert_eq!(recorder.sampling_schedule(), Some((0, every)));
    }

    #[test]
    fn producer_selection_matches_local_decimation_across_interval_changes() {
        let mut local = DataRecorder::<[u8; 24], 6>::new([0; 24], NonZeroU16::MIN);
        local.start();
        let mut queued = local;
        let mut phase = SampleDecimator::default();
        for interval in [3, 3, 2, 2, 2, 1, 4, 4, 4, 4] {
            let every = NonZeroU8::new(interval).unwrap();
            local.records_mut().set_decimation(every);
            queued.records_mut().set_decimation(every);
            let now = SystemInstant::from_ticks(1);
            let encode = |out: &mut [u8; 6]| out[4..].fill(interval);
            assert_eq!(
                local.sample_with(now, encode),
                phase
                    .select(every, now)
                    .is_some_and(|due| queued.record_due_with(due, encode))
            );
            assert_eq!(local.records().len(), queued.records().len());
        }
        for i in 0..local.records().len() {
            assert_eq!(local.records().get(i), queued.records().get(i));
        }
        queued.stop();
        let due = phase
            .select(NonZeroU8::MIN, SystemInstant::from_ticks(2))
            .unwrap();
        assert!(!queued.record_due_with(due, |_| panic!("stopped")));
    }

    #[test]
    fn sample_with_invokes_encoder_only_for_active_due_samples() {
        let mut recorder = DataRecorder::<[u8; 24], 6>::new([0; 24], NonZeroU16::new(100).unwrap());
        let encoded = Cell::new(0);
        let encode = |sample: &mut [u8; 6]| {
            encoded.set(encoded.get() + 1);
            sample[4..].fill(0);
        };

        assert!(!recorder.sample_with(SystemInstant::from_ticks(1), encode));
        assert_eq!(encoded.get(), 0);

        recorder.start();
        recorder
            .records_mut()
            .set_decimation(NonZeroU8::new(3).unwrap());
        for timestamp in 1..=2 {
            assert!(
                !recorder.sample_with(SystemInstant::from_ticks(timestamp), |sample| {
                    encoded.set(encoded.get() + 1);
                    sample[4..].fill(0);
                })
            );
        }
        assert_eq!(encoded.get(), 0);

        assert!(
            recorder.sample_with(SystemInstant::from_ticks(3), |sample| {
                encoded.set(encoded.get() + 1);
                sample[4..].fill(0);
            })
        );
        assert_eq!(encoded.get(), 1);
        assert_eq!(recorder.records().get(0), Some([0, 0, 0, 3, 0, 0]));
    }

    #[test]
    fn sample_with_rejects_records_without_timestamp_without_advancing_decimation() {
        let mut recorder = DataRecorder::<[u8; 8], 3>::new([0; 8], NonZeroU16::new(100).unwrap());
        recorder.start();
        recorder
            .records_mut()
            .set_decimation(NonZeroU8::new(2).unwrap());
        let encoded = Cell::new(0);
        let encode = |_: &mut [u8; 3]| {
            encoded.set(encoded.get() + 1);
        };

        assert!(!recorder.sample_with(SystemInstant::from_ticks(1), encode));
        assert!(!recorder.sample_with(SystemInstant::from_ticks(2), encode));
        assert_eq!(encoded.get(), 0);
        assert!(recorder.records().is_empty());
        assert_eq!(
            recorder.state,
            RecordingState::Recording {
                last_timestamp: SystemInstant::from_ticks(0)
            }
        );
    }

    #[test]
    fn sample_rate_refresh_can_preserve_decimation_while_updating_duration() {
        let mut records =
            DecimatedRecordRing::<[u8; 48], 2>::new([0; 48], NonZeroU16::new(620).unwrap());

        let window = RecordingWindow::try_new(VescSeconds::from_seconds(10.0)).unwrap();
        records
            .configure_sample_rate(SampleRate::from_hertz(48.0), Some(window))
            .unwrap();
        assert_eq!(records.decimation().get(), 20);
        assert_eq!(records.recording_duration_centiseconds(), 50);

        records
            .configure_sample_rate(SampleRate::from_hertz(24.0), None)
            .unwrap();
        assert_eq!(records.decimation().get(), 20);
        assert_eq!(records.recording_duration_centiseconds(), 100);
    }

    #[test]
    fn sample_rate_refresh_recalculates_auto_decimation_until_overridden() {
        let mut records =
            DecimatedRecordRing::<[u8; 48], 2>::new([0; 48], NonZeroU16::new(620).unwrap());

        let window = RecordingWindow::try_new(VescSeconds::from_seconds(10.0)).unwrap();
        records
            .configure_sample_rate(SampleRate::from_hertz(48.0), Some(window))
            .unwrap();
        assert_eq!(records.decimation().get(), 20);

        records
            .configure_sample_rate(SampleRate::from_hertz(96.0), Some(window))
            .unwrap();
        assert_eq!(records.decimation().get(), 40);

        records.set_decimation(NonZeroU8::new(3).unwrap());
        records
            .configure_sample_rate(SampleRate::from_hertz(48.0), Some(window))
            .unwrap();
        assert_eq!(records.decimation().get(), 3);
    }

    #[test]
    fn decimation_factor_rejects_values_that_do_not_fit() {
        let mut records =
            DecimatedRecordRing::<[u8; 1], 1>::new([0; 1], NonZeroU16::new(256).unwrap());
        let window = RecordingWindow::try_new(VescSeconds::from_seconds(1.0)).unwrap();
        assert_eq!(
            records.recalculate_decimation(window),
            Err(RecordingWindowError::DecimationOutOfRange),
        );
    }

    #[test]
    fn recording_window_accepts_protocol_duration_and_decimation_boundaries() {
        let window = RecordingWindow::try_new(VescSeconds::from_seconds(655.0)).unwrap();
        assert_eq!(window.duration(), VescSeconds::from_seconds(655.0));

        let mut records =
            DecimatedRecordRing::<[u8; 1], 1>::new([0; 1], NonZeroU16::new(255).unwrap());
        let one_second = RecordingWindow::try_new(VescSeconds::from_seconds(1.0)).unwrap();
        assert_eq!(records.recalculate_decimation(one_second), Ok(()));
        assert_eq!(records.decimation().get(), u8::MAX);
    }

    #[test]
    fn recording_window_validates_duration_and_derived_limits() {
        for seconds in [0.0, -1.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(
                RecordingWindow::try_new(VescSeconds::from_seconds(seconds)),
                Err(RecordingWindowError::InvalidDuration),
            );
        }
        for seconds in [0.00001, 700.0, 500_000.0] {
            assert_eq!(
                RecordingWindow::try_new(VescSeconds::from_seconds(seconds)),
                Err(RecordingWindowError::DurationOutOfRange),
            );
        }
        let window = RecordingWindow::try_new(VescSeconds::from_seconds(10.0)).unwrap();
        let mut records =
            DecimatedRecordRing::<[u8; 48], 2>::new([0; 48], NonZeroU16::new(620).unwrap());
        assert_eq!(
            records.configure_sample_rate(SampleRate::from_hertz(f32::NAN), Some(window)),
            Err(RecordingWindowError::InvalidSampleRate),
        );
        assert_eq!(
            records.configure_sample_rate(SampleRate::from_hertz(48.0), Some(window)),
            Ok(()),
        );
        assert_eq!(records.decimation().get(), 20);
    }

    #[test]
    fn package_data_recorder_preserves_the_shared_vesc_request_state_machine() {
        let mut recorder = DataRecorder::<[u8; 12], 4>::new([0; 12], NonZeroU16::new(100).unwrap());

        assert_eq!(
            recorder.flags(),
            DataRecorderFlags::AUTOSTART | DataRecorderFlags::AUTOSTOP
        );
        assert_eq!(
            recorder.handle_request(&[1, 2, 0]),
            DataRecorderReply::Status
        );
        assert_eq!(recorder.flags(), DataRecorderFlags::AUTOSTOP);
        assert_eq!(
            recorder.handle_request(&[1, 1, 1]),
            DataRecorderReply::Status
        );
        assert!(recorder.flags().contains(DataRecorderFlags::RECORDING));

        let before = recorder;
        for payload in [&[][..], &[2], &[1, 1], &[1, 255], &[2, 2], &[2, 2, 0, 0, 0]] {
            assert_eq!(recorder.handle_request(payload), DataRecorderReply::None);
            assert_eq!(recorder, before);
        }

        assert!(recorder.sample([0, 0, 0, 0]));
        assert!(recorder.sample([0, 0, 0, 0]));
        assert_eq!(recorder.records().get(0), Some([0, 0, 0, 1]));
        assert_eq!(recorder.records().get(1), Some([0, 0, 0, 2]));
        assert_eq!(recorder.handle_request(&[2, 1]), DataRecorderReply::Header);
        assert!(!recorder.flags().contains(DataRecorderFlags::RECORDING));
        assert_eq!(
            recorder.handle_request(&[2, 2, 0, 0, 0, 1]),
            DataRecorderReply::Data(1)
        );
        assert_eq!(recorder.handle_request(&[2, 2, 0]), DataRecorderReply::None);
    }

    #[test]
    fn package_data_recorder_frames_standard_status_header_and_data_replies() {
        let mut recorder = DataRecorder::<[u8; 8], 2>::new([0; 8], NonZeroU16::new(100).unwrap());
        let protocol = DataRecorderProtocol::<7, 11>::new(101, 41, 42, 43, [101, 0, 0, 0, 0, 0, 9]);
        recorder.start();
        assert!(recorder.records_mut().push(&[0, 1]));

        let mut replies = std::vec::Vec::new();
        for request in [&[1, 0][..], &[2, 1], &[2, 2, 0, 0, 0, 0]] {
            recorder.reply_to_request(request, &protocol, None, &mut |bytes| {
                replies.push(bytes.to_vec());
                true
            });
        }

        assert_eq!(replies[0], [101, 41, 1, 0b111, 1, 0, 4]);
        assert_eq!(replies[1], [101, 42, 0, 0, 0, 1, 9]);
        assert_eq!(replies[2], [101, 43, 0, 0, 0, 0, 0, 1]);
    }

    #[test]
    fn recorder_reply_writes_whole_records_and_preserves_short_sdk_prefix() {
        let mut recorder = DataRecorder::<[u8; 6], 2>::new([0; 6], NonZeroU16::new(100).unwrap());
        assert!(recorder.records_mut().push(&[10, 11]));
        assert!(recorder.records_mut().push(&[12, 13]));
        let protocol = DataRecorderProtocol::<7, 3>::new(101, 41, 42, 43, [101, 0, 0, 0, 0, 0, 9]);
        let action = DataRecorderReply::Data(0);
        let mut short = [0xaa; 5];
        assert_eq!(
            recorder.write_reply(action, &protocol, None, &mut short),
            None
        );
        assert_eq!(short, [0xaa; 5]);
        let mut response = [0xaa; 9];
        assert_eq!(
            recorder.write_reply(action, &protocol, None, &mut response),
            Some(8)
        );
        assert_eq!(response, [101, 43, 0, 0, 0, 0, 10, 11, 0xaa]);
        assert_eq!(
            recorder.write_reply(DataRecorderReply::Data(9), &protocol, None, &mut response),
            Some(6)
        );
        assert_eq!(&response[..6], &[101, 43, 0, 0, 0, 9]);
        let mut emitted = std::vec::Vec::new();
        recorder.reply_to_request(&[2, 2, 0, 0, 0, 0], &protocol, None, &mut |bytes| {
            emitted.push(bytes.to_vec());
            true
        });
        assert_eq!(emitted, [[101, 43, 0]]);
    }

    #[test]
    fn package_data_recorder_omits_unavailable_and_empty_data_replies() {
        let protocol = DataRecorderProtocol::<6, 8>::new(101, 41, 42, 43, [101, 0, 0, 0, 0, 0]);
        let mut recorder =
            DataRecorder::<Option<[u8; 2]>, 2>::new(None, NonZeroU16::new(100).unwrap());
        let mut replies = std::vec::Vec::new();

        recorder.reply_to_request(&[1, 0], &protocol, Some(1), &mut |bytes| {
            replies.push(bytes.to_vec());
            true
        });
        recorder.replace_storage(Some([0; 2]));
        recorder.reply_to_request(&[2, 2, 0, 0, 0, 0], &protocol, None, &mut |bytes| {
            replies.push(bytes.to_vec());
            true
        });

        assert_eq!(replies, [[101, 41, 0, 0b110, 1, 0, 1]]);
    }

    #[test]
    fn package_data_recorder_handles_32_bit_timestamp_rollover() {
        let mut recorder = DataRecorder::<[u8; 24], 4>::new([0; 24], NonZeroU16::new(100).unwrap());
        recorder.start();

        assert!(recorder.sample((u32::MAX - 2).to_be_bytes()));
        assert!(recorder.sample(u32::MAX.to_be_bytes()));
        assert!(recorder.sample(0_u32.to_be_bytes()));
        assert!(recorder.sample(5_u32.to_be_bytes()));
        // Duplicate or slightly older timestamps after wrap advance by one tick.
        assert!(recorder.sample(5_u32.to_be_bytes()));
        assert!(recorder.sample(u32::MAX.to_be_bytes()));

        assert_eq!(
            recorder.records().get(0),
            Some((u32::MAX - 2).to_be_bytes())
        );
        assert_eq!(recorder.records().get(1), Some(u32::MAX.to_be_bytes()));
        assert_eq!(recorder.records().get(2), Some(0_u32.to_be_bytes()));
        assert_eq!(recorder.records().get(3), Some(5_u32.to_be_bytes()));
        assert_eq!(recorder.records().get(4), Some(6_u32.to_be_bytes()));
        assert_eq!(recorder.records().get(5), Some(7_u32.to_be_bytes()));
    }

    #[test]
    fn sample_raw_preserves_little_endian_bytes_across_wrap_around() {
        let mut recorder = DataRecorder::<[u8; 16], 8>::new([0; 16], NonZeroU16::new(500).unwrap());
        assert!(!recorder.sample_raw([1, 2, 3, 4, 5, 6, 7, 8]));

        recorder.start();
        // Leading LE u32 timestamps including 0, non-monotonic, and wrap-around must stay verbatim.
        let s0 = [0x00, 0x00, 0x00, 0x00, 0xaa, 0xbb, 0xcc, 0xdd];
        let s1 = [0x01, 0x00, 0x00, 0x00, 0x11, 0x22, 0x33, 0x44];
        let s2 = [0x00, 0x00, 0x00, 0x00, 0x55, 0x66, 0x77, 0x88];
        assert!(recorder.sample_raw(s0));
        assert!(recorder.sample_raw(s1));
        assert!(recorder.sample_raw(s2));

        assert_eq!(recorder.records().len(), 2);
        assert_eq!(recorder.records().get(0), Some(s1));
        assert_eq!(recorder.records().get(1), Some(s2));
    }

    #[test]
    fn decimated_ring_replace_storage_resets_decimation_counter() {
        let mut ring =
            DecimatedRecordRing::<[u8; 8], 2>::new([0; 8], NonZeroU16::new(100).unwrap());
        ring.set_decimation(NonZeroU8::new(3).unwrap());

        assert!(!ring.sample_due());
        assert!(!ring.sample_due());

        ring.replace_storage([0; 8]);
        assert!(!ring.sample_due());
        assert!(!ring.sample_due());
        assert!(ring.sample_due());
    }
}
