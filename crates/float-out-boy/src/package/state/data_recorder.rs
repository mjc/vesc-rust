use super::super::FloatOutBoyShared;
#[cfg(test)]
use super::FloatOutBoyPackageState;
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS,
    FloatOutBoyAppDataCommand, FloatOutBoyDataRecorderFlags, FloatOutBoyRealtimeLiveValues,
    FloatOutBoyRunState, FloatOutBoyWheelSlipState, counted_item_ids_len, realtime_value,
    write_counted_item_ids,
};
#[cfg(test)]
use vescpkg_rs::SystemInstant;
use vescpkg_rs::{
    Angle, DataRecorder, LockToken, MotorCurrent, RecordingWindow, SampleRate, VescMessage,
    VescSeconds,
};

/// Zero-sized capability tag for the IMU -> Recorder SPSC producer.
pub(in crate::package) struct RecorderProdTag;

/// Zero-sized capability tag for the IMU -> Recorder SPSC consumer.
pub(in crate::package) struct RecorderConsTag;

/// One compact IMU sample frame queued lock-free for the data recorder consumer.
///
/// Stores only the timestamp and IMU-produced fields actually encoded by
/// `FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS` (28 bytes/frame -> 448 bytes for 16 slots).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(in crate::package) struct RecorderSampleFrame {
    pub(in crate::package) timestamp: vescpkg_rs::SystemInstant,
    pub(in crate::package) balance_current: MotorCurrent,
    pub(in crate::package) balance_pitch: Angle,
    pub(in crate::package) pitch: Angle,
    pub(in crate::package) imu_elapsed: VescSeconds,
    pub(in crate::package) imu_frequency: SampleRate,
    pub(in crate::package) latency_excess_ms: f32,
}

impl RecorderSampleFrame {
    #[inline]
    pub(in crate::package) const fn from_imu(
        timestamp: vescpkg_rs::SystemInstant,
        imu: super::super::imu_callback::ImuToMainTelemetry,
    ) -> Self {
        Self {
            timestamp,
            balance_current: imu.balance_current,
            balance_pitch: imu.balance_pitch,
            pitch: imu.pitch,
            imu_elapsed: imu.imu_elapsed,
            imu_frequency: imu.imu_frequency,
            latency_excess_ms: imu.latency_excess_ms,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, VescMessage)]
#[vesc_message(prefix = [
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::DataRecord.id()
])]
pub(in crate::package) struct DataRecorderStatusResponse {
    capability: u8,
    flags: u8,
    decimation: u8,
    duration: u16,
}

#[derive(VescMessage)]
#[vesc_message(prefix = [
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::DataRecordData.id()
])]
struct DataRecorderDataHeader {
    offset: u32,
}

const RECORDED_VALUE_COUNT: usize = FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS.len();
const SAMPLE_SIZE: usize = 4 + 1 + 2 * RECORDED_VALUE_COUNT;
const HEADER_RESPONSE_LEN: usize = 6 + counted_item_ids_len(&FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS);
pub(in crate::package) const DATA_RESPONSE_HEADER_LEN: usize = DataRecorderDataHeader::WIRE_LEN;
const DEFAULT_SAMPLE_RATE_HZ: u16 = 620;
const DEFAULT_SAMPLE_RATE: core::num::NonZeroU16 =
    match core::num::NonZeroU16::new(DEFAULT_SAMPLE_RATE_HZ) {
        Some(rate) => rate,
        None => core::num::NonZeroU16::MIN,
    };
const TARGET_RECORDING_WINDOW: vescpkg_rs::VescSeconds =
    vescpkg_rs::VescSeconds::from_seconds(10.0);
#[cfg(test)]
const TEST_SAMPLE_CAPACITY: usize = 24;

#[cfg(test)]
type DataRecorderStorage = Option<[u8; TEST_SAMPLE_CAPACITY * SAMPLE_SIZE]>;
#[cfg(not(test))]
type DataRecorderStorage = Option<vescpkg_rs::FirmwareDataRecorderBuffer>;

pub(super) type FloatOutBoyDataRecorder = DataRecorder<DataRecorderStorage, SAMPLE_SIZE>;

pub(super) struct DataRecorderDomain {
    pub(super) recorder: FloatOutBoyDataRecorder,
    pub(super) rx: vescpkg_rs::ConsumerPerm<RecorderConsTag>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum DataRecorderReplySnapshot {
    Unsupported,
    None,
    Status(DataRecorderStatusResponse),
    Header { count: u32 },
    Data { offset: u32, sample_len: usize },
}

impl DataRecorderReplySnapshot {
    #[inline(never)]
    pub(in crate::package) fn log_rejection(
        self,
        effects: &vescpkg_rs::FirmwareEffects,
        payload: &[u8],
    ) {
        let mut log = vescpkg_rs::FirmwareLog::<64>::new();
        match (self, payload) {
            (Self::Unsupported, _) => log.write_bytes(b"Data Record not supported."),
            (_, [] | [_]) => log.write_bytes(b"Data Record request missing data."),
            (_, [1, 1..=u8::MAX]) => {
                log.write_bytes(b"Data Record request missing value, length: 2");
            }
            (_, [2, 2, ..]) if payload.len() < 6 => {
                log.write_bytes(b"Data Record request missing offset, length: ");
                log.write_u32(u32::try_from(payload.len()).unwrap_or(u32::MAX));
            }
            _ => return,
        }
        let _ = log.flush(effects);
    }

    pub(in crate::package) fn write_to(self, response: &mut [u8]) -> Option<usize> {
        match self {
            Self::Unsupported | Self::None => None,
            Self::Status(status) => status.encode(response),
            Self::Header { count } => {
                let header = response.get_mut(..HEADER_RESPONSE_LEN)?;
                for (dst, &src) in header.iter_mut().zip(&DATA_RECORD_HEADER_BYTES) {
                    *dst = src;
                }
                if let Some(count_slot) = header.get_mut(2..6) {
                    for (dst, &src) in count_slot.iter_mut().zip(&count.to_be_bytes()) {
                        *dst = src;
                    }
                }
                Some(HEADER_RESPONSE_LEN)
            }
            Self::Data { offset, sample_len } => {
                let header_len = DataRecorderDataHeader { offset }.encode(response)?;
                header_len
                    .checked_add(sample_len)
                    .filter(|length| *length <= response.len())
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum DataRecorderTrigger {
    Start,
    Stop,
}

#[derive(Debug, Clone, Copy)]
pub(in crate::package) struct DataRecorderSampleSnapshot {
    pub(super) all_data_payloads: super::RideData,
    pub(super) live_values: FloatOutBoyRealtimeLiveValues,
}

fn encode_sample(snapshot: DataRecorderSampleSnapshot) -> [u8; SAMPLE_SIZE] {
    let ride_state = snapshot.all_data_payloads.ride_state();
    let flags = ride_state.setpoint_adjustment().id() << 4
        | snapshot.all_data_payloads.footpad().state().id() << 2
        | u8::from(ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected) << 1
        | u8::from(ride_state.run_state() == FloatOutBoyRunState::Running);
    let mut sample = [0_u8; SAMPLE_SIZE];
    sample[4] = flags;
    for (target, item) in sample[5..]
        .as_chunks_mut::<2>()
        .0
        .iter_mut()
        .zip(FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS)
    {
        *target = vescpkg_rs::protocol_buffer::float16_auto_bits(realtime_value(
            &snapshot.all_data_payloads,
            item,
            snapshot.live_values,
        ))
        .to_be_bytes();
    }
    sample
}

pub(super) fn default_data_recorder_domain(
    rx: vescpkg_rs::ConsumerPerm<RecorderConsTag>,
) -> DataRecorderDomain {
    DataRecorderDomain {
        recorder: DataRecorder::new(
            #[cfg(test)]
            Some([0; TEST_SAMPLE_CAPACITY * SAMPLE_SIZE]),
            #[cfg(not(test))]
            None,
            DEFAULT_SAMPLE_RATE,
        ),
        rx,
    }
}

#[cfg(test)]
impl FloatOutBoyPackageState {
    pub(in crate::package) fn data_recorder_sample_snapshot(&self) -> DataRecorderSampleSnapshot {
        DataRecorderSampleSnapshot {
            all_data_payloads: self.all_data_payloads,
            live_values: Self::realtime_live_values(
                self.imu_elapsed,
                self.imu_frequency,
                self.latency_excess_ms,
                &self.remote_control,
                self.atr,
            ),
        }
    }
}

fn recorder_snapshot_from_channels(
    ride: super::packet_response::RideTelemetrySnapshot,
    frame: RecorderSampleFrame,
) -> DataRecorderSampleSnapshot {
    let all_data_payloads = ride
        .ride_data
        .with_balance_current(frame.balance_current)
        .with_balance_pitch(frame.balance_pitch)
        .with_pitch(frame.pitch);
    let live_values = FloatOutBoyRealtimeLiveValues::new(
        frame.imu_elapsed,
        frame.imu_frequency,
        crate::protocol::FloatOutBoyRealtimeControlLatency::from_milliseconds(
            frame.latency_excess_ms,
        ),
        ride.remote_input,
        crate::protocol::FloatOutBoyRealtimeAtrAccelerationDiff::from_erpm_delta(
            ride.atr_accel_diff,
        ),
        crate::protocol::FloatOutBoyRealtimeAtrSpeedBoost::from_units(ride.atr_speed_boost),
        ride.atr_transition_boost,
        crate::protocol::FloatOutBoyRealtimeMotorTemperatures::default(),
    );
    DataRecorderSampleSnapshot {
        all_data_payloads,
        live_values,
    }
}

impl FloatOutBoyShared {
    #[inline]
    fn sync_recorder_flags(&self, recorder: &FloatOutBoyDataRecorder) {
        if recorder.has_capability() {
            self.recorder_capable.set();
        } else {
            self.recorder_capable.clear();
        }
        if recorder
            .flags()
            .contains(vescpkg_rs::DataRecorderFlags::RECORDING)
        {
            self.recorder_active.set();
        } else {
            self.recorder_active.clear();
        }
    }

    fn read_ride_for_pending_recorder_frames(
        &self,
    ) -> Option<super::packet_response::RideTelemetrySnapshot> {
        if self.recorder_queue.is_empty() {
            return None;
        }
        let mut ride = super::packet_response::RideTelemetrySnapshot::default();
        self.ride_telemetry.read_into(&mut ride).then_some(ride)
    }

    fn drain_recorder_queue_locked(
        &self,
        domain: &mut DataRecorderDomain,
        ride: super::packet_response::RideTelemetrySnapshot,
    ) {
        for _ in 0..self.recorder_queue.capacity() {
            let Some(frame) = self.recorder_queue.pop(&mut domain.rx) else {
                break;
            };
            let snapshot = recorder_snapshot_from_channels(ride, frame);
            let _ = domain
                .recorder
                .sample_with(frame.timestamp, || encode_sample(snapshot));
        }
        self.sync_recorder_flags(&domain.recorder);
    }

    /// Drain all lock-free IMU frames queued for the data recorder.
    ///
    /// Fast-paths immediately without locking `data_recorder` when empty, and
    /// reads `ride_telemetry` wait-free so no state lock is ever acquired.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn drain_recorder_queue(&self, token: &mut impl LockToken) {
        let Some(ride) = self.read_ride_for_pending_recorder_frames() else {
            return;
        };
        self.data_recorder.with_lock(token, |domain| {
            self.drain_recorder_queue_locked(domain, ride);
        });
    }

    /// Try to drain up to one full queue of lock-free IMU frames without blocking.
    ///
    /// Returns immediately if `recorder_queue` is empty, `ride_telemetry` is
    /// unavailable, or `data_recorder` is currently locked by another thread.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn try_drain_recorder_queue(&self, token: &mut impl LockToken) {
        let Some(ride) = self.read_ride_for_pending_recorder_frames() else {
            return;
        };
        let _ = self.data_recorder.try_with_lock(token, |domain| {
            self.drain_recorder_queue_locked(domain, ride);
        });
    }

    #[cfg(test)]
    pub(in crate::package) fn with_data_recorder_locked_for_test<R>(
        &self,
        token: &mut impl LockToken,
        f: impl FnOnce() -> R,
    ) -> R {
        self.data_recorder.with_lock(token, |_| f())
    }

    #[cfg(test)]
    pub(in crate::package) fn stop_data_recorder(&self, token: &mut impl LockToken) {
        self.data_recorder.with_lock(token, |domain| {
            domain.recorder.replace_storage(None);
            self.sync_recorder_flags(&domain.recorder);
        });
    }

    pub(in crate::package) fn initialize_data_recorder(
        &self,
        buffer: Option<vescpkg_rs::FirmwareDataRecorderBuffer>,
        token: &mut impl LockToken,
    ) {
        self.data_recorder.with_lock(token, |domain| {
            let recorder = &mut domain.recorder;
            let storage = buffer.filter(|buffer| buffer.len() >= SAMPLE_SIZE);
            #[cfg(test)]
            {
                let storage = storage.map(|_| [0; TEST_SAMPLE_CAPACITY * SAMPLE_SIZE]);
                recorder.replace_storage(storage);
            }
            #[cfg(not(test))]
            {
                let Ok(window) = RecordingWindow::try_new(TARGET_RECORDING_WINDOW) else {
                    recorder.replace_storage(None);
                    self.sync_recorder_flags(recorder);
                    return;
                };
                if recorder.initialize(storage, window).is_err() {
                    recorder.replace_storage(None);
                }
            }
            self.sync_recorder_flags(recorder);
        });
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn configure_data_recorder_sample_rate(
        &self,
        sample_rate: SampleRate,
        token: &mut impl LockToken,
    ) {
        let Ok(window) = RecordingWindow::try_new(TARGET_RECORDING_WINDOW) else {
            return;
        };
        self.data_recorder.with_lock(token, |domain| {
            let _ = domain
                .recorder
                .records_mut()
                .configure_sample_rate(sample_rate, Some(window));
        });
    }

    #[cfg(test)]
    pub(in crate::package) fn sample_data_recorder(
        &self,
        timestamp: SystemInstant,
        snapshot: DataRecorderSampleSnapshot,
        token: &mut impl LockToken,
    ) {
        self.data_recorder.with_lock(token, |domain| {
            let _ = domain
                .recorder
                .sample_with(timestamp, || encode_sample(snapshot));
            self.sync_recorder_flags(&domain.recorder);
        });
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn trigger_data_recorder(
        &self,
        trigger: DataRecorderTrigger,
        token: &mut impl LockToken,
    ) {
        if matches!(trigger, DataRecorderTrigger::Stop) {
            self.drain_recorder_queue(token);
        }
        let engage = matches!(trigger, DataRecorderTrigger::Start);
        self.data_recorder.with_lock(token, |domain| {
            domain.recorder.trigger(engage);
            self.sync_recorder_flags(&domain.recorder);
        });
    }

    #[cfg(test)]
    pub(in crate::package) fn data_recorder_capable(&self, _token: &mut impl LockToken) -> bool {
        self.recorder_capable.is_set()
    }

    pub(in crate::package) fn data_recorder_flags_lock_free(&self) -> FloatOutBoyDataRecorderFlags {
        if !self.recorder_capable.is_set() {
            FloatOutBoyDataRecorderFlags::empty()
        } else if self.recorder_active.is_set() {
            FloatOutBoyDataRecorderFlags::RECORDING
        } else {
            FloatOutBoyDataRecorderFlags::empty()
        }
    }

    pub(in crate::package) fn prepare_data_recorder_reply(
        &self,
        payload: &[u8],
        data_buffer: &mut [u8],
        token: &mut impl LockToken,
    ) -> DataRecorderReplySnapshot {
        let pending_ride = self.read_ride_for_pending_recorder_frames();
        self.data_recorder.with_lock(token, |domain| {
            if let Some(ride) = pending_ride {
                self.drain_recorder_queue_locked(domain, ride);
            }
            let recorder = &mut domain.recorder;
            if !recorder.has_capability() {
                self.sync_recorder_flags(recorder);
                return DataRecorderReplySnapshot::Unsupported;
            }
            #[cfg(test)]
            let reported_capacity = Some(TEST_SAMPLE_CAPACITY);
            #[cfg(not(test))]
            let reported_capacity = None;
            let reply = match recorder.handle_request(payload) {
                vescpkg_rs::DataRecorderReply::None => DataRecorderReplySnapshot::None,
                vescpkg_rs::DataRecorderReply::Status => {
                    let duration = reported_capacity.map_or_else(
                        || recorder.records().recording_duration_centiseconds(),
                        |capacity| {
                            recorder
                                .records()
                                .recording_duration_centiseconds_at_capacity(capacity)
                        },
                    );
                    DataRecorderReplySnapshot::Status(DataRecorderStatusResponse {
                        capability: u8::from(recorder.has_capability()),
                        flags: recorder.flags().bits(),
                        decimation: recorder.records().decimation().get(),
                        duration,
                    })
                }
                vescpkg_rs::DataRecorderReply::Header => DataRecorderReplySnapshot::Header {
                    count: u32::try_from(recorder.records().len()).unwrap_or(u32::MAX),
                },
                vescpkg_rs::DataRecorderReply::Data(offset) => {
                    let mut sample_len = 0_usize;
                    let mut index = usize::try_from(offset).unwrap_or(usize::MAX);
                    for target in data_buffer.as_chunks_mut::<SAMPLE_SIZE>().0 {
                        if !recorder.records().read_into(index, target) {
                            break;
                        }
                        sample_len = sample_len.saturating_add(SAMPLE_SIZE);
                        index = index.saturating_add(1);
                    }
                    if recorder.records().is_empty() {
                        DataRecorderReplySnapshot::None
                    } else {
                        DataRecorderReplySnapshot::Data { offset, sample_len }
                    }
                }
            };
            self.sync_recorder_flags(recorder);
            reply
        })
    }
}

const fn build_data_record_header() -> [u8; HEADER_RESPONSE_LEN] {
    let mut bytes = [0; HEADER_RESPONSE_LEN];
    bytes[0] = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
    bytes[1] = FloatOutBoyAppDataCommand::DataRecordHeader.id();
    let (bytes, _) = write_counted_item_ids(bytes, 6, &FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS);
    bytes
}

const DATA_RECORD_HEADER_BYTES: [u8; HEADER_RESPONSE_LEN] = build_data_record_header();
