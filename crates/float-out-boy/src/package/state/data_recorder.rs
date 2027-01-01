use super::super::FloatOutBoyShared;
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS,
    FloatOutBoyAppDataCommand, FloatOutBoyDataRecorderFlags, FloatOutBoyRunState,
    FloatOutBoyWheelSlipState, counted_item_ids_len, write_counted_item_ids,
};
use vescpkg_rs::data_recorder::{DataRecorderRequest, RequestError};
use vescpkg_rs::{
    Angle, DataRecorder, DataRecorderProtocol, LockToken, MotorCurrent, RecordingWindow,
    SampleRate, VescSeconds,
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
        imu: &super::super::imu_callback::ImuToMainTelemetry,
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

pub(super) fn encode_sample(
    ride_data: &super::RideData,
    atr_transition_boost: f32,
    frame: &RecorderSampleFrame,
    sample: &mut [u8; SAMPLE_SIZE],
) {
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
        atr_transition_boost,
    ];
    sample[4] = flags;
    for (target, &value) in sample[5..].as_chunks_mut::<2>().0.iter_mut().zip(&values) {
        *target = vesc_protocol::buffer::float16_auto_bits(value).to_be_bytes();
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
        let frames = (0..self.recorder_queue.capacity())
            .map_while(|_| self.recorder_queue.pop(&mut domain.rx));
        for frame in frames {
            let _ = domain.recorder.sample_with(frame.timestamp, |sample| {
                encode_sample(ride_data, atr_transition_boost, &frame, sample);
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
