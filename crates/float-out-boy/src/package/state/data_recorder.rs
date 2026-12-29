use super::{FloatOutBoyPackageState, FloatOutBoySharedState};
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS,
    FloatOutBoyAppDataCommand, FloatOutBoyDataRecorderFlags, FloatOutBoyRealtimeLiveValues,
    FloatOutBoyRunState, FloatOutBoyWheelSlipState, counted_item_ids_len, realtime_value,
    write_counted_item_ids,
};
use vescpkg_rs::{DataRecorder, RecordingWindow, SampleRate, SystemInstant, VescMessage};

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
pub(in crate::package) const DATA_RESPONSE_CAPACITY: usize = 511;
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

    pub(in crate::package) fn write_to(
        self,
        response: &mut [u8; DATA_RESPONSE_CAPACITY],
    ) -> Option<usize> {
        match self {
            Self::Unsupported | Self::None => None,
            Self::Status(status) => status.encode(response),
            Self::Header { count } => {
                response[..HEADER_RESPONSE_LEN].copy_from_slice(&DATA_RECORD_HEADER_BYTES);
                response[2..6].copy_from_slice(&count.to_be_bytes());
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

pub(super) const fn default_data_recorder() -> FloatOutBoyDataRecorder {
    DataRecorder::new(
        #[cfg(test)]
        Some([0; TEST_SAMPLE_CAPACITY * SAMPLE_SIZE]),
        #[cfg(not(test))]
        None,
        DEFAULT_SAMPLE_RATE,
    )
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn data_recorder_sample_snapshot(&self) -> DataRecorderSampleSnapshot {
        DataRecorderSampleSnapshot {
            all_data_payloads: self.all_data_payloads,
            live_values: Self::realtime_live_values(
                &self.frequency_trackers.imu,
                self.latency_tracker,
                &self.remote_control,
                &self.ride_modifiers,
            ),
        }
    }
}

impl FloatOutBoySharedState {
    #[cfg(test)]
    pub(in crate::package) fn stop_data_recorder(&self) {
        if let Some(recorder) = &self.data_recorder {
            recorder.with_lock(|recorder| recorder.replace_storage(None));
        }
    }

    pub(in crate::package) fn initialize_data_recorder(
        &self,
        buffer: Option<vescpkg_rs::FirmwareDataRecorderBuffer>,
    ) {
        let Some(recorder) = &self.data_recorder else {
            return;
        };
        recorder.with_lock(|recorder| {
            let Ok(window) = RecordingWindow::try_new(TARGET_RECORDING_WINDOW) else {
                recorder.replace_storage(None);
                return;
            };
            let storage = buffer.filter(|buffer| buffer.len() >= SAMPLE_SIZE);
            #[cfg(test)]
            let storage = storage.map(|_| [0; TEST_SAMPLE_CAPACITY * SAMPLE_SIZE]);
            if recorder.initialize(storage, window).is_err() {
                recorder.replace_storage(None);
            }
        });
    }

    pub(in crate::package) fn configure_data_recorder_sample_rate(&self, sample_rate: SampleRate) {
        let Ok(window) = RecordingWindow::try_new(TARGET_RECORDING_WINDOW) else {
            return;
        };
        if let Some(recorder) = &self.data_recorder {
            recorder.with_lock(|recorder| {
                let _ = recorder
                    .records_mut()
                    .configure_sample_rate(sample_rate, Some(window));
            });
        }
    }

    pub(in crate::package) fn sample_data_recorder(
        &self,
        timestamp: SystemInstant,
        snapshot: DataRecorderSampleSnapshot,
    ) {
        if let Some(recorder) = &self.data_recorder {
            recorder.with_lock(|recorder| {
                let _ = recorder.sample_with(timestamp, || encode_sample(snapshot));
            });
        }
    }

    pub(in crate::package) fn trigger_data_recorder(&self, trigger: DataRecorderTrigger) {
        let engage = matches!(trigger, DataRecorderTrigger::Start);
        if let Some(recorder) = &self.data_recorder {
            recorder.with_lock(|recorder| recorder.trigger(engage));
        }
    }

    pub(in crate::package) fn data_recorder_capable(&self) -> bool {
        self.data_recorder
            .as_ref()
            .is_some_and(|recorder| recorder.with_lock(|recorder| recorder.has_capability()))
    }

    pub(in crate::package) fn data_recorder_flags(&self) -> FloatOutBoyDataRecorderFlags {
        self.data_recorder
            .as_ref()
            .map_or_else(FloatOutBoyDataRecorderFlags::empty, |recorder| {
                recorder.with_lock(|recorder| recorder.available_flags())
            })
    }

    pub(in crate::package) fn prepare_data_recorder_reply(
        &self,
        payload: &[u8],
        data_buffer: &mut [u8],
    ) -> DataRecorderReplySnapshot {
        let Some(recorder) = &self.data_recorder else {
            return DataRecorderReplySnapshot::Unsupported;
        };
        recorder.with_lock(|recorder| {
            if !recorder.has_capability() {
                return DataRecorderReplySnapshot::Unsupported;
            }
            #[cfg(test)]
            let reported_capacity = Some(TEST_SAMPLE_CAPACITY);
            #[cfg(not(test))]
            let reported_capacity = None;
            match recorder.handle_request(payload) {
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
            }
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
