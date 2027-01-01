use super::super::FloatOutBoyShared;
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS,
    FloatOutBoyAppDataCommand, FloatOutBoyDataRecorderFlags, FloatOutBoyRunState,
    FloatOutBoyWheelSlipState, counted_item_ids_len, write_counted_item_ids,
};
use core::num::NonZeroU8;
use core::sync::atomic::{AtomicBool, Ordering};
use vescpkg_rs::data_recorder::{DataRecorderRequest, DueSample, RequestError, SampleDecimator};
use vescpkg_rs::{DataRecorder, DataRecorderProtocol, LockToken, RecordingWindow, SampleRate};

/// Zero-sized capability tag for the IMU -> Recorder SPSC producer.
pub(in crate::package) struct RecorderProdTag;

/// Zero-sized capability tag for the IMU -> Recorder SPSC consumer.
pub(in crate::package) struct RecorderConsTag;

/// One compact IMU sample frame queued lock-free for the data recorder consumer.
///
/// Stores the timestamp and six IMU-produced wire float16 values.
#[derive(Debug, PartialEq)]
pub(in crate::package) struct RecorderSampleFrame {
    due: DueSample,
    pub(in crate::package) imu_values: [u16; 6],
}

impl RecorderSampleFrame {
    #[cfg(test)]
    pub(in crate::package) fn for_test(
        now: vescpkg_rs::SystemInstant,
        imu: &super::super::imu_callback::ImuToMainTelemetry,
    ) -> Self {
        Self::from_imu(
            SampleDecimator::default()
                .select(NonZeroU8::MIN, now)
                .unwrap(),
            imu,
        )
    }

    #[inline]
    fn from_imu(due: DueSample, imu: &super::super::imu_callback::ImuToMainTelemetry) -> Self {
        Self {
            due,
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
    restarting: bool,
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
pub(in crate::package) struct RecorderStatus(u32);

impl RecorderStatus {
    // A nonzero low byte is the active interval. Idle must remain distinct
    // from the all-zero unavailable state used during startup.
    pub(in crate::package) const UNAVAILABLE: Self = Self(0);
    pub(in crate::package) const IDLE: Self = Self(1 << 8);
    const RESTARTING: Self = Self(1 << 9);

    pub(in crate::package) fn recording(session: u16, every: NonZeroU8) -> Self {
        Self(u32::from(session) << 16 | u32::from(every.get()))
    }

    pub(in crate::package) fn schedule(self) -> Option<(u16, NonZeroU8)> {
        let [factor, _, lo, hi] = self.0.to_le_bytes();
        Some((u16::from_le_bytes([lo, hi]), NonZeroU8::new(factor)?))
    }
}

impl vescpkg_rs::PackU32 for RecorderStatus {
    fn pack_u32(self) -> u32 {
        self.0
    }
    fn unpack_u32(bits: u32) -> Self {
        Self(bits)
    }
}

/// Only the IMU advances the phase. The session changes even for two starts
/// with no callback in between. Changing the interval retains the count.
#[derive(Default)]
pub(in crate::package) struct RecorderSampler {
    session: u16,
    phase: SampleDecimator,
}

struct ActiveCapture<'a>(&'a AtomicBool);

impl Drop for ActiveCapture<'_> {
    fn drop(&mut self) {
        self.0.store(false, Ordering::SeqCst);
    }
}

impl RecorderSampler {
    pub(in crate::package) fn capture(
        &mut self,
        shared: &FloatOutBoyShared,
        tx: &mut vescpkg_rs::ProducerPerm<RecorderProdTag>,
        imu: &super::super::imu_callback::ImuToMainTelemetry,
    ) {
        shared.recorder_capture_active.store(true, Ordering::SeqCst);
        let _active = ActiveCapture(&shared.recorder_capture_active);
        if let Some((session, every)) = shared.recorder_status.load_sequential().schedule() {
            if shared.recorder_reset_phase.swap(false, Ordering::SeqCst) || session != self.session
            {
                self.session = session;
                self.phase = SampleDecimator::default();
            }
            if let Some(due) = self.phase.select(every, imu.last_sample_ticks) {
                let _ = shared
                    .recorder_queue
                    .push_with(tx, || RecorderSampleFrame::from_imu(due, imu));
            }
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

    pub(super) fn encode(&self, imu_values: [u16; 6], sample: &mut [u8; SAMPLE_SIZE]) {
        let [dt, hz, latency, pitch, balance, amps] = imu_values;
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
        restarting: false,
    }
}

impl FloatOutBoyShared {
    fn available_recorder(&self) -> Option<AvailableRecorder<'_>> {
        (self.recorder_status.load() != RecorderStatus::UNAVAILABLE)
            .then_some(AvailableRecorder(self))
    }

    pub(super) fn sync_recorder_flags(&self, recorder: &FloatOutBoyDataRecorder) {
        let status = match recorder.sampling_schedule() {
            Some((session, every)) => RecorderStatus::recording(session, every),
            None if recorder.has_capability() => RecorderStatus::IDLE,
            None => RecorderStatus::UNAVAILABLE,
        };
        self.recorder_status.store_sequential(status);
    }

    fn finish_recorder_restart(&self, domain: &mut DataRecorderDomain) {
        if domain.restarting && !self.recorder_capture_active.load(Ordering::SeqCst) {
            while self.recorder_queue.pop(&mut domain.rx).is_some() {}
            self.recorder_reset_phase.store(true, Ordering::SeqCst);
            domain.restarting = false;
            self.sync_recorder_flags(&domain.recorder);
        }
    }

    fn begin_recorder_restart(&self, domain: &mut DataRecorderDomain) {
        domain.restarting = true;
        self.recorder_status
            .store_sequential(RecorderStatus::RESTARTING);
    }

    fn sync_recorder_domain(&self, domain: &mut DataRecorderDomain) {
        if domain.restarting {
            if domain.recorder.sampling_schedule().is_some() {
                self.finish_recorder_restart(domain);
            } else {
                domain.restarting = false;
                self.sync_recorder_flags(&domain.recorder);
            }
        } else {
            self.sync_recorder_flags(&domain.recorder);
        }
    }

    fn drain_recorder_queue_locked(
        &self,
        domain: &mut DataRecorderDomain,
        ride_data: &super::RideData,
        atr_transition_boost: f32,
    ) {
        if !self.recorder_queue.is_empty() {
            let batch = RecorderBatch::new(ride_data, atr_transition_boost);
            let frames = (0..self.recorder_queue.capacity())
                .map_while(|_| self.recorder_queue.pop(&mut domain.rx));
            for frame in frames {
                let _ = domain.recorder.record_due_with(frame.due, |sample| {
                    batch.encode(frame.imu_values, sample);
                });
            }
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
        if !self.recorder_queue.is_empty()
            || self.recorder_status.load() == RecorderStatus::RESTARTING
        {
            let _ = self.data_recorder.try_with_lock(token, |domain| {
                self.finish_recorder_restart(domain);
                if !domain.restarting {
                    self.drain_recorder_queue_locked(
                        domain,
                        &state.all_data_payloads,
                        state.ride_modifiers.transition_boost(),
                    );
                }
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
            self.sync_recorder_domain(domain);
        });
    }

    /// A new rate applies to future captures. Queued frames are already due.
    pub(in crate::package) fn update_recorder(
        &self,
        operation: DataRecorderOperation<'_>,
        token: &mut impl LockToken,
    ) {
        self.data_recorder.with_lock(token, |domain| {
            let rate = match operation {
                DataRecorderOperation::Rate(rate) => Some(rate),
                DataRecorderOperation::Start { rate }
                | DataRecorderOperation::Stop { rate, .. } => rate,
            };
            if let Some(rate) = rate {
                let _ = domain
                    .recorder
                    .records_mut()
                    .configure_sample_rate(rate, Some(TARGET_RECORDING_WINDOW));
            }
            match operation {
                DataRecorderOperation::Rate(_) => (),
                DataRecorderOperation::Start { .. } => {
                    if domain.recorder.has_capability()
                        && domain
                            .recorder
                            .flags()
                            .contains(vescpkg_rs::data_recorder::DataRecorderFlags::AUTOSTART)
                    {
                        self.begin_recorder_restart(domain);
                    }
                    domain.recorder.trigger(true);
                }
                DataRecorderOperation::Stop {
                    ride_data,
                    atr_transition_boost,
                    ..
                } => {
                    if !domain.restarting {
                        self.drain_recorder_queue_locked(domain, ride_data, atr_transition_boost);
                    }
                    domain.recorder.trigger(false);
                }
            }
            self.sync_recorder_domain(domain);
        });
    }

    pub(in crate::package) fn data_recorder_flags_lock_free(&self) -> FloatOutBoyDataRecorderFlags {
        if self.recorder_status.load().schedule().is_some() {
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
            if let Some(ride) = pending_ride
                && !domain.restarting
            {
                shared.drain_recorder_queue_locked(domain, &ride.0, ride.1.atr_transition_boost);
            }
            if request == DataRecorderRequest::Record(true) && domain.recorder.has_capability() {
                shared.begin_recorder_restart(domain);
            }
            let recorder = &mut domain.recorder;
            let reply = recorder.apply_request(request);
            #[cfg(test)]
            let reported_capacity = Some(TEST_SAMPLE_CAPACITY);
            #[cfg(not(test))]
            let reported_capacity = None;
            let written =
                recorder.write_reply(reply, &DATA_RECORD_PROTOCOL, reported_capacity, response);
            shared.sync_recorder_domain(domain);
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
        assert!(RecorderStatus::UNAVAILABLE.schedule().is_none());
        assert!(RecorderStatus::IDLE.schedule().is_none());
        for session in [0, 1, u16::MAX] {
            for every in [core::num::NonZeroU8::MIN, core::num::NonZeroU8::MAX] {
                let status = RecorderStatus::recording(session, every);
                assert_eq!(status.schedule(), Some((session, every)));
            }
        }
        for status in [
            RecorderStatus::UNAVAILABLE,
            RecorderStatus::IDLE,
            RecorderStatus::recording(u16::MAX, core::num::NonZeroU8::MAX),
        ] {
            assert_eq!(RecorderStatus::unpack_u32(status.pack_u32()), status);
        }
    }
}
