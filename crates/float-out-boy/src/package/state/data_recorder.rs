use super::super::FloatOutBoyShared;
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS,
    FloatOutBoyAppDataCommand, FloatOutBoyDataRecorderFlags, FloatOutBoyRunState,
    FloatOutBoyWheelSlipState, counted_item_ids_len, write_counted_item_ids,
};
#[cfg(test)]
use vescpkg_rs::SystemInstant;
use vescpkg_rs::{
    Angle, DataRecorder, LockToken, MotorCurrent, RecordingWindow, SampleRate, VescSeconds,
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

const RECORDED_VALUE_COUNT: usize = FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS.len();
const _: () = assert!(RECORDED_VALUE_COUNT == 14);
const SAMPLE_SIZE: usize = 4 + 1 + 2 * RECORDED_VALUE_COUNT;
const HEADER_RESPONSE_LEN: usize = 6 + counted_item_ids_len(&FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS);
pub(in crate::package) const DATA_RESPONSE_HEADER_LEN: usize = 6;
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

#[inline(never)]
fn log_recorder_rejection(
    effects: &vescpkg_rs::FirmwareEffects,
    unsupported: bool,
    payload: &[u8],
) {
    let mut log = vescpkg_rs::FirmwareLog::<64>::new();
    match (unsupported, payload) {
        (true, _) => log.write_bytes(b"Data Record not supported."),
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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum DataRecorderTrigger {
    Start,
    Stop,
}

fn encode_sample(
    ride: &super::packet_response::RideTelemetrySnapshot,
    frame: RecorderSampleFrame,
) -> [u8; SAMPLE_SIZE] {
    let ride_data = &ride.ride_data;
    let ride_state = ride_data.ride_state();
    let setpoints = ride_data.setpoints();
    let flags = ride_state.setpoint_adjustment().id() << 4
        | ride_data.footpad().state().id() << 2
        | u8::from(ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected) << 1
        | u8::from(ride_state.run_state() == FloatOutBoyRunState::Running);
    let values: [f32; RECORDED_VALUE_COUNT] = [
        frame.imu_elapsed.as_seconds() * 1000.0,
        frame.imu_frequency.as_hertz(),
        frame.latency_excess_ms,
        ride_data
            .electrical_speed()
            .rpm()
            .as_revolutions_per_minute(),
        ride_data.directional_motor_current().current().as_amps(),
        ride_data.duty_cycle().ratio().as_ratio(),
        ride_data.motor_battery_voltage().voltage().as_volts(),
        frame.pitch.as_degrees(),
        frame.balance_pitch.as_degrees(),
        setpoints.board().as_degrees(),
        setpoints.atr().as_degrees(),
        setpoints.torque_tilt().as_degrees(),
        frame.balance_current.current().as_amps(),
        ride.atr_transition_boost,
    ];
    let mut sample = [0_u8; SAMPLE_SIZE];
    sample[4] = flags;
    for (target, value) in sample[5..].as_chunks_mut::<2>().0.iter_mut().zip(values) {
        *target = vescpkg_rs::protocol_buffer::float16_auto_bits(value).to_be_bytes();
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
            let _ = domain
                .recorder
                .sample_with(frame.timestamp, || encode_sample(&ride, frame));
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
        ride: &super::packet_response::RideTelemetrySnapshot,
        frame: RecorderSampleFrame,
        token: &mut impl LockToken,
    ) {
        self.data_recorder.with_lock(token, |domain| {
            let _ = domain
                .recorder
                .sample_with(timestamp, || encode_sample(ride, frame));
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
        response: &mut [u8],
        io: &mut vescpkg_rs::FirmwareEffects,
    ) -> Option<usize> {
        let pending_ride = self.read_ride_for_pending_recorder_frames();
        let (unsupported, written) = self.data_recorder.with_lock(io, |domain| {
            if let Some(ride) = pending_ride {
                self.drain_recorder_queue_locked(domain, ride);
            }
            let recorder = &mut domain.recorder;
            if !recorder.has_capability() {
                self.sync_recorder_flags(recorder);
                return (true, None);
            }
            let reply = recorder.handle_request(payload);
            let written = write_data_recorder_reply(recorder, reply, response);
            self.sync_recorder_flags(recorder);
            (false, written)
        });
        if written.is_none() {
            log_recorder_rejection(io, unsupported, payload);
        }
        written
    }
}

fn write_data_recorder_reply(
    recorder: &FloatOutBoyDataRecorder,
    reply: vescpkg_rs::DataRecorderReply,
    response: &mut [u8],
) -> Option<usize> {
    #[cfg(test)]
    let reported_capacity = Some(TEST_SAMPLE_CAPACITY);
    #[cfg(not(test))]
    let reported_capacity = None;
    match reply {
        vescpkg_rs::DataRecorderReply::None => None,
        vescpkg_rs::DataRecorderReply::Status => {
            let duration = reported_capacity
                .map_or_else(
                    || recorder.records().recording_duration_centiseconds(),
                    |capacity| {
                        recorder
                            .records()
                            .recording_duration_centiseconds_at_capacity(capacity)
                    },
                )
                .to_be_bytes();
            let bytes = [
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::DataRecord.id(),
                u8::from(recorder.has_capability()),
                recorder.flags().bits(),
                recorder.records().decimation().get(),
                duration[0],
                duration[1],
            ];
            let dst = response.get_mut(..bytes.len())?;
            for (slot, &byte) in dst.iter_mut().zip(&bytes) {
                *slot = byte;
            }
            Some(bytes.len())
        }
        vescpkg_rs::DataRecorderReply::Header => {
            let count = u32::try_from(recorder.records().len())
                .unwrap_or(u32::MAX)
                .to_be_bytes();
            let header = response.get_mut(..HEADER_RESPONSE_LEN)?;
            for (dst, &src) in header.iter_mut().zip(&DATA_RECORD_HEADER_BYTES) {
                *dst = src;
            }
            if let Some(count_slot) = header.get_mut(2..6) {
                for (dst, &src) in count_slot.iter_mut().zip(&count) {
                    *dst = src;
                }
            }
            Some(HEADER_RESPONSE_LEN)
        }
        vescpkg_rs::DataRecorderReply::Data(offset) => {
            if recorder.records().is_empty() {
                return None;
            }
            let (header, data_buffer) = response.split_at_mut_checked(DATA_RESPONSE_HEADER_LEN)?;
            let mut sample_len = 0_usize;
            let mut index = usize::try_from(offset).unwrap_or(usize::MAX);
            for target in data_buffer.as_chunks_mut::<SAMPLE_SIZE>().0 {
                if !recorder.records().read_into(index, target) {
                    break;
                }
                sample_len = sample_len.saturating_add(SAMPLE_SIZE);
                index = index.saturating_add(1);
            }
            let offset_bytes = offset.to_be_bytes();
            let prefix = [
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::DataRecordData.id(),
                offset_bytes[0],
                offset_bytes[1],
                offset_bytes[2],
                offset_bytes[3],
            ];
            for (slot, &byte) in header.iter_mut().zip(&prefix) {
                *slot = byte;
            }
            Some(DATA_RESPONSE_HEADER_LEN.saturating_add(sample_len))
        }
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
