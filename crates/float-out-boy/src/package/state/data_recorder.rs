use super::super::FloatOutBoyShared;
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS,
    FloatOutBoyAppDataCommand, FloatOutBoyDataRecorderFlags, FloatOutBoyRunState,
    FloatOutBoyWheelSlipState, counted_item_ids_len, write_counted_item_ids,
};
use vescpkg_rs::data_recorder::{DataRecorderRequest, RequestError};
use vescpkg_rs::{DataRecorder, DataRecorderProtocol, LockToken, RecordingWindow, SampleRate};

/// Zero-sized capability tag for the IMU -> Recorder SPSC producer.
pub(in crate::package) struct RecorderProdTag;

/// Zero-sized capability tag for the IMU -> Recorder SPSC consumer.
pub(in crate::package) struct RecorderConsTag;

/// One compact IMU sample frame queued lock-free for the data recorder consumer.
///
/// Stores the timestamp and six IMU-produced wire float16 values
/// (16 bytes/frame -> 256 bytes for 16 slots).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(in crate::package) struct RecorderSampleFrame {
    pub(in crate::package) timestamp: vescpkg_rs::SystemInstant,
    pub(in crate::package) imu_values: [u16; 6],
}

impl RecorderSampleFrame {
    #[inline]
    pub(in crate::package) fn from_imu(
        timestamp: vescpkg_rs::SystemInstant,
        imu: &super::super::imu_callback::ImuToMainTelemetry,
    ) -> Self {
        Self {
            timestamp,
            imu_values: [
                imu.imu_elapsed.as_seconds() * 1000.0,
                imu.imu_frequency.as_hertz(),
                imu.latency_excess_ms,
                imu.pitch.as_degrees(),
                imu.balance_pitch.as_degrees(),
                imu.balance_current.current().as_amps(),
            ]
            .map(vesc_protocol::buffer::float16_auto_bits),
        }
    }
}

const _: () = assert!(core::mem::size_of::<RecorderSampleFrame>() == 16);

pub(super) const RECORDED_VALUE_COUNT: usize = FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS.len();
const _: () = assert!(RECORDED_VALUE_COUNT == 14);
pub(super) const SAMPLE_SIZE: usize = 4 + 1 + 2 * RECORDED_VALUE_COUNT;
const HEADER_RESPONSE_LEN: usize = 6 + counted_item_ids_len(&FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS);
#[cfg(test)]
pub(in crate::package) const DATA_RESPONSE_HEADER_LEN: usize = 6;
const DEFAULT_SAMPLE_RATE_HZ: u16 = 620;
const DEFAULT_SAMPLE_RATE: core::num::NonZeroU16 =
    match core::num::NonZeroU16::new(DEFAULT_SAMPLE_RATE_HZ) {
        Some(rate) => rate,
        None => core::num::NonZeroU16::MIN,
    };
const TARGET_RECORDING_WINDOW: RecordingWindow =
    match RecordingWindow::try_new(vescpkg_rs::VescSeconds::from_seconds(10.0)) {
        Ok(window) => window,
        Err(_) => panic!("the recorder target must fit the firmware duration field"),
    };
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

/// A live recorder whose storage was installed before callbacks and workers started.
struct AvailableRecorder<'a>(&'a FloatOutBoyShared);

fn log_recorder_rejection(
    effects: &vescpkg_rs::FirmwareEffects,
    error: Option<RequestError>,
    len: usize,
) {
    let message = match error {
        None => c"Data Record not supported.",
        Some(RequestError::MissingData) => c"Data Record request missing data.",
        Some(RequestError::MissingValue) => c"Data Record request missing value, length: 2",
        Some(RequestError::MissingOffset) => {
            let _ = vescpkg_rs::FirmwareLog::<64>::send_decimal(
                effects,
                c"Data Record request missing offset, length: ",
                u32::try_from(len).unwrap_or(u32::MAX),
            );
            return;
        }
        Some(RequestError::Unknown) => return,
    };
    let _ = effects.log_cstr(message);
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum FloatOutBoyStopCause {
    Fault(super::FloatOutBoyStopCondition),
    FlywheelFootpad,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum RecorderStatus {
    Unavailable,
    Idle,
    Recording,
}

impl RecorderStatus {
    fn available(recorder: &FloatOutBoyDataRecorder) -> Self {
        if recorder
            .flags()
            .contains(vescpkg_rs::DataRecorderFlags::RECORDING)
        {
            Self::Recording
        } else {
            Self::Idle
        }
    }
}

impl vescpkg_rs::PackU32 for RecorderStatus {
    fn pack_u32(self) -> u32 {
        match self {
            Self::Unavailable => 0,
            Self::Idle => 1,
            Self::Recording => 2,
        }
    }

    fn unpack_u32(bits: u32) -> Self {
        match bits {
            1 => Self::Idle,
            2 => Self::Recording,
            _ => Self::Unavailable,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum DataRecorderTrigger {
    Start,
    Stop,
}

#[derive(Clone, Copy)]
pub(in crate::package) enum DataRecorderOperation<'a> {
    Rate(SampleRate),
    Start {
        rate: Option<SampleRate>,
    },
    Stop {
        rate: Option<SampleRate>,
        ride_data: &'a super::RideData,
        atr_transition_boost: f32,
    },
}

impl super::FloatOutBoyPackageState {
    pub(in crate::package) fn data_recorder_stop_operation(
        &self,
        rate: Option<SampleRate>,
    ) -> DataRecorderOperation<'_> {
        DataRecorderOperation::Stop {
            rate,
            ride_data: &self.all_data_payloads,
            atr_transition_boost: self.ride_modifiers.transition_boost(),
        }
    }
}

/// Main's contribution is identical for every frame drained together.
pub(super) struct RecorderBatch {
    flags: u8,
    values: [u16; 8],
}

impl RecorderBatch {
    pub(super) fn new(ride: &super::RideData, atr_transition_boost: f32) -> Self {
        let state = ride.ride_state();
        let setpoints = ride.setpoints();
        Self {
            flags: state.setpoint_adjustment().id() << 4
                | ride.footpad().state().id() << 2
                | u8::from(state.wheelslip() == FloatOutBoyWheelSlipState::Detected) << 1
                | u8::from(state.run_state() == FloatOutBoyRunState::Running),
            values: [
                ride.electrical_speed().rpm().as_revolutions_per_minute(),
                ride.directional_motor_current().current().as_amps(),
                ride.duty_cycle().ratio().as_ratio(),
                ride.motor_battery_voltage().voltage().as_volts(),
                setpoints.board().as_degrees(),
                setpoints.atr().as_degrees(),
                setpoints.torque_tilt().as_degrees(),
                atr_transition_boost,
            ]
            .map(vesc_protocol::buffer::float16_auto_bits),
        }
    }

    pub(super) fn encode(&self, frame: &RecorderSampleFrame, sample: &mut [u8; SAMPLE_SIZE]) {
        let [dt, hz, latency, pitch, balance, amps] = frame.imu_values;
        let [erpm, current, duty, voltage, board, atr, tilt, boost] = self.values;
        let fields: [u16; RECORDED_VALUE_COUNT] = [
            dt, hz, latency, erpm, current, duty, voltage, pitch, balance, board, atr, tilt, amps,
            boost,
        ];
        sample[4] = self.flags;
        for (target, value) in sample[5..].as_chunks_mut::<2>().0.iter_mut().zip(fields) {
            *target = value.to_be_bytes();
        }
    }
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
    fn available_recorder(&self) -> Option<AvailableRecorder<'_>> {
        match self.recorder_status.load() {
            RecorderStatus::Unavailable => None,
            RecorderStatus::Idle | RecorderStatus::Recording => Some(AvailableRecorder(self)),
        }
    }

    #[inline]
    pub(super) fn sync_recorder_flags(&self, recorder: &FloatOutBoyDataRecorder) {
        let status = if recorder.has_capability() {
            RecorderStatus::available(recorder)
        } else {
            RecorderStatus::Unavailable
        };
        self.recorder_status.store(status);
    }

    fn drain_recorder_queue_locked(
        &self,
        domain: &mut DataRecorderDomain,
        ride_data: &super::RideData,
        atr_transition_boost: f32,
    ) {
        let batch = RecorderBatch::new(ride_data, atr_transition_boost);
        let frames = (0..self.recorder_queue.capacity())
            .map_while(|_| self.recorder_queue.pop(&mut domain.rx));
        for frame in frames {
            let _ = domain.recorder.sample_with(frame.timestamp, |sample| {
                batch.encode(&frame, sample);
            });
        }
    }

    /// Main still owns the previous tick's ride data at this point. Skip a
    /// busy recorder, subject to the OS mutex race documented by `try_with_lock`.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn try_drain_recorder_queue(
        &self,
        state: &super::FloatOutBoyPackageState,
        token: &mut impl LockToken,
    ) {
        if !self.recorder_queue.is_empty() {
            let _ = self.data_recorder.try_with_lock(token, |domain| {
                self.drain_recorder_queue_locked(
                    domain,
                    &state.all_data_payloads,
                    state.ride_modifiers.transition_boost(),
                );
            });
        }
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
                if recorder
                    .initialize(storage, TARGET_RECORDING_WINDOW)
                    .is_err()
                {
                    recorder.replace_storage(None);
                }
            }
            self.sync_recorder_flags(recorder);
        });
    }

    /// Apply Main's changes under one recorder lock. The updated rate governs
    /// any samples queued between the periodic drain and the stop request.
    pub(in crate::package) fn update_recorder(
        &self,
        operation: DataRecorderOperation<'_>,
        token: &mut impl LockToken,
    ) {
        self.data_recorder.with_lock(token, |domain| {
            let mut configure = |rate| {
                let _ = domain
                    .recorder
                    .records_mut()
                    .configure_sample_rate(rate, Some(TARGET_RECORDING_WINDOW));
            };
            let start = match operation {
                DataRecorderOperation::Rate(rate) => return configure(rate),
                DataRecorderOperation::Start { rate } => {
                    if let Some(rate) = rate {
                        configure(rate);
                    }
                    true
                }
                DataRecorderOperation::Stop {
                    rate,
                    ride_data,
                    atr_transition_boost,
                } => {
                    if let Some(rate) = rate {
                        configure(rate);
                    }
                    self.drain_recorder_queue_locked(domain, ride_data, atr_transition_boost);
                    false
                }
            };
            domain.recorder.trigger(start);
            self.sync_recorder_flags(&domain.recorder);
        });
    }

    pub(in crate::package) fn data_recorder_flags_lock_free(&self) -> FloatOutBoyDataRecorderFlags {
        if self.recorder_status.load() == RecorderStatus::Recording {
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
        // Production storage is installed once at startup, before any callbacks or
        // workers can run. Status may change between idle and recording afterward,
        // but recorder availability cannot change at this boundary.
        let result = self.available_recorder().ok_or(None).and_then(|recorder| {
            DataRecorderRequest::try_from(payload)
                .map(|request| (recorder, request))
                .map_err(Some)
        });
        match result {
            Ok((recorder, request)) => recorder.reply(request, response, io),
            Err(error) => {
                log_recorder_rejection(io, error, payload.len());
                None
            }
        }
    }
}

impl AvailableRecorder<'_> {
    fn reply(
        self,
        request: DataRecorderRequest,
        response: &mut [u8],
        io: &mut vescpkg_rs::FirmwareEffects,
    ) -> Option<usize> {
        let shared = self.0;
        let mut ride = core::mem::MaybeUninit::uninit();
        let pending_ride = if shared.recorder_queue.is_empty() {
            None
        } else {
            shared.ride_telemetry.read_into_uninit(&mut ride)
        };
        shared.data_recorder.with_lock(io, |domain| {
            if let Some(ride) = pending_ride {
                shared.drain_recorder_queue_locked(domain, &ride.0, ride.1.atr_transition_boost);
            }
            let recorder = &mut domain.recorder;
            let reply = recorder.apply_request(request);
            #[cfg(test)]
            let reported_capacity = Some(TEST_SAMPLE_CAPACITY);
            #[cfg(not(test))]
            let reported_capacity = None;
            let written =
                recorder.write_reply(reply, &DATA_RECORD_PROTOCOL, reported_capacity, response);
            shared
                .recorder_status
                .store(RecorderStatus::available(recorder));
            written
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
const DATA_RECORD_PROTOCOL: DataRecorderProtocol<HEADER_RESPONSE_LEN, 0> =
    DataRecorderProtocol::new(
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::DataRecord.id(),
        FloatOutBoyAppDataCommand::DataRecordHeader.id(),
        FloatOutBoyAppDataCommand::DataRecordData.id(),
        DATA_RECORD_HEADER_BYTES,
    );

#[cfg(test)]
mod recorder_status_tests {
    use super::RecorderStatus;
    use vescpkg_rs::PackU32;

    #[test]
    fn recorder_status_round_trips_all_publication_states() {
        for status in [
            RecorderStatus::Unavailable,
            RecorderStatus::Idle,
            RecorderStatus::Recording,
        ] {
            assert_eq!(RecorderStatus::unpack_u32(status.pack_u32()), status);
        }
    }
}
