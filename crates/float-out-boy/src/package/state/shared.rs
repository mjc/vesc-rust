//! Worker permissions, shared storage, and publication of Main snapshots.
use super::{
    AuxPublishState, DataRecorderDomain, FloatOutBoyInternalLedOwner, FloatOutBoyPackageState,
    MotorConfigSnapshot, PublishedImu, RecorderConsTag, RecorderProdTag, RecorderSampleFrame,
    RideData, RuntimeFlagsSnapshot, StartupSignal, data_recorder, lcm,
};
use crate::config::FLOAT_OUT_BOY_CONFIG_LEN;
use crate::package::{app_data, custom_config, imu_callback, threads};
use vescpkg_rs::{FirmwareFaultWireCode, Ratio, SignedRatio, SystemInstant};

/// Wait-free snapshot published by Main/Config for `AppData` telemetry and data recorder draining.
pub(in crate::package) type RideTelemetrySnapshot = (RideData, RideTelemetryDetails);

#[derive(Debug, Clone, Copy, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct RideTelemetryDetails {
    pub(in crate::package) motor_duty_raw: Ratio,
    pub(in crate::package) remote_input: SignedRatio,
    pub(in crate::package) atr_accel_diff: f32,
    pub(in crate::package) atr_speed_boost: f32,
    pub(in crate::package) atr_transition_boost: f32,
    pub(in crate::package) firmware_fault_code: FirmwareFaultWireCode,
    pub(in crate::package) fatal_error: bool,
    pub(in crate::package) active_alert_mask: u32,
    pub(in crate::package) balance_reset_epoch: u32,
}

/// Zero-sized capability tag for the `Main`-owned `FloatOutBoyPackageState` cell
/// (`OwnerCell<FloatOutBoyPackageState, MainStateTag>` + `OwnerPerm<MainStateTag>`).
pub(in crate::package) struct MainStateTag;

/// Zero-sized capability tag for all seqlocks written exclusively by `Main`.
pub(in crate::package) struct MainWriterTag;

/// Zero-sized capability tag for all SPSC queues consumed exclusively by `Main`.
pub(in crate::package) struct MainConsumerTag;

/// Zero-sized publish/consume permissions owned alongside `OwnerPerm<MainStateTag>`
/// by `FloatOutBoyMainWorker`.
pub(in crate::package) struct MainPublishPerms {
    pub(in crate::package) tx: vescpkg_rs::WriterPerm<MainWriterTag>,
    pub(in crate::package) cfg_tx: vescpkg_rs::WriterPerm<imu_callback::ImuCfgTag>,
    pub(in crate::package) events_tx: vescpkg_rs::WriterPerm<imu_callback::ImuEventsTag>,
    pub(in crate::package) rx: vescpkg_rs::ConsumerPerm<MainConsumerTag>,
}

const _: () = assert!(core::mem::size_of::<MainPublishPerms>() == 0);

/// A worker gets its tick publisher only after publishing the startup snapshots.
pub(in crate::package) struct RunningPublisher(MainPublishPerms);

const _: () = assert!(core::mem::size_of::<RunningPublisher>() == 0);

impl RunningPublisher {
    pub(in crate::package) fn receiver(
        &mut self,
    ) -> &mut vescpkg_rs::ConsumerPerm<MainConsumerTag> {
        &mut self.0.rx
    }

    pub(in crate::package) fn publish_tick(
        &mut self,
        shared: &FloatOutBoyShared,
        state: &mut FloatOutBoyPackageState,
        now: SystemInstant,
    ) {
        shared.publish_snapshots(state, &mut self.0);
        if state.should_publish_main_to_aux() {
            shared
                .main_to_aux
                .write_ref(&mut self.0.tx, &state.prepare_aux_led_state(now));
            state.main_to_aux_publish = AuxPublishState::Published;
        }
        shared.publish_pending_lcm(state);
    }
}

/// Zero-sized capability bundle handed exclusively to `FloatOutBoyMainWorker`.
pub struct MainWorkerSeed {
    pub(in crate::package) main_state: vescpkg_rs::OwnerPerm<MainStateTag>,
    pub(in crate::package) tx: MainPublishPerms,
    #[cfg(test)]
    pub(in crate::package) test_tune_order: u8,
}

#[cfg(not(test))]
const _: () = assert!(core::mem::size_of::<MainWorkerSeed>() == 0);

/// Zero-sized capability tag for the `Aux`-owned `FloatOutBoyInternalLedOwner` cell
/// (`OwnerCell<FloatOutBoyInternalLedOwner, AuxLedsTag>` + `OwnerPerm<AuxLedsTag>`).
pub(in crate::package) struct AuxLedsTag;

/// Zero-sized capability bundle handed exclusively to `FloatOutBoyAuxWorker`.
pub struct AuxWorkerSeed {
    pub(in crate::package) aux_event_tx: vescpkg_rs::ProducerPerm<threads::AuxEventProdTag>,
    pub(in crate::package) leds_perm: vescpkg_rs::OwnerPerm<AuxLedsTag>,
}

const _: () = assert!(core::mem::size_of::<AuxWorkerSeed>() == 0);

/// Zero-sized startup tokens transferred from `VescPackage::init_payload` to `start`.
pub struct FloatOutBoyStartTokens {
    pub(in crate::package) main_seed: MainWorkerSeed,
    pub(in crate::package) aux_seed: AuxWorkerSeed,
}

#[cfg(not(test))]
const _: () = assert!(core::mem::size_of::<FloatOutBoyStartTokens>() == 0);

/// Zero-sized write/producer permissions transferred to `FloatOutBoyAppData`.
pub(in crate::package) struct AppDataChannelPerms {
    pub(in crate::package) main_cmd_tx: vescpkg_rs::ProducerPerm<app_data::MainCmdProdTag>,
}

const _: () = assert!(core::mem::size_of::<AppDataChannelPerms>() == 0);

#[cfg(not(feature = "alloc"))]
type InternalLedDmaStorage =
    vescpkg_rs::leds::DmaBuffer<{ crate::leds::MAX_INTERNAL_LED_DMA_PULSES }>;
#[cfg(feature = "alloc")]
type InternalLedDmaStorage = ();

#[cfg(not(feature = "alloc"))]
pub(in crate::package) const fn new_internal_led_dma_storage() -> InternalLedDmaStorage {
    vescpkg_rs::leds::DmaBuffer::new()
}
#[cfg(feature = "alloc")]
pub(in crate::package) const fn new_internal_led_dma_storage() -> InternalLedDmaStorage {}

/// Main and Aux own their mutable state. The workers and callbacks exchange
/// snapshots, ordered commands, and the latest motor settings. Only recorder
/// storage needs a firmware mutex for synchronous requests and final drains.
pub struct FloatOutBoyShared {
    pub(in crate::package) main_state: vescpkg_rs::OwnerCell<FloatOutBoyPackageState, MainStateTag>,
    pub(in crate::package) aux_leds: vescpkg_rs::OwnerCell<FloatOutBoyInternalLedOwner, AuxLedsTag>,
    pub(crate) led_dma: InternalLedDmaStorage,
    pub(super) startup_signal: StartupSignal,
    pub(super) data_recorder: vescpkg_rs::PackageMutex<DataRecorderDomain>,
    pub(in crate::package) main_to_imu:
        vescpkg_rs::Seqlock<imu_callback::MainToImuFast, MainWriterTag>,
    pub(in crate::package) main_to_imu_cfg:
        vescpkg_rs::Seqlock<imu_callback::MainToImuConfigPayload, imu_callback::ImuCfgTag>,
    pub(in crate::package) main_to_imu_events:
        vescpkg_rs::Seqlock<imu_callback::MainToImuEventsPayload, imu_callback::ImuEventsTag>,
    pub(in crate::package) imu_to_main:
        vescpkg_rs::Seqlock<imu_callback::ImuToMainTelemetry, imu_callback::ImuToMainTag>,
    pub(in crate::package) ride_telemetry:
        vescpkg_rs::Seqlock<RideTelemetrySnapshot, MainWriterTag>,
    pub(in crate::package) active_config: vescpkg_rs::Seqlock<
        vescpkg_rs::PackedWords<{ custom_config::CONFIG_SEQLOCK_WORDS }>,
        MainWriterTag,
    >,
    pub(in crate::package) pending_config: custom_config::PendingConfigMailbox,
    pub(in crate::package) alerts_history:
        vescpkg_rs::Seqlock<vescpkg_rs::FirmwareFaultHistory<20>, MainWriterTag>,
    pub(crate) bms_sample: vescpkg_rs::ConfigMailbox<vescpkg_rs::BmsSample>,
    pub(in crate::package) aux_motor_config: vescpkg_rs::sync::LatestValue<
        MotorConfigSnapshot,
        threads::AuxEventProdTag,
        MainConsumerTag,
    >,
    pub(in crate::package) aux_events: vescpkg_rs::SpscQueue<
        super::InternalLedStepOutcome,
        8,
        threads::AuxEventProdTag,
        MainConsumerTag,
    >,
    pub(in crate::package) main_to_aux: vescpkg_rs::Seqlock<threads::AuxLedState, MainWriterTag>,
    pub(in crate::package) pending_tune: vescpkg_rs::ConfigMailbox<app_data::PendingTune>,
    pub(in crate::package) main_cmd_queue:
        vescpkg_rs::SpscQueue<app_data::MainCommand, 16, app_data::MainCmdProdTag, MainConsumerTag>,
    pub(in crate::package) recorder_queue:
        vescpkg_rs::SpscQueue<RecorderSampleFrame, 16, RecorderProdTag, RecorderConsTag>,
    pub(in crate::package) runtime_flags: vescpkg_rs::AtomicPacked<RuntimeFlagsSnapshot>,
    pub(in crate::package) lcm_sync: vescpkg_rs::AtomicPacked<lcm::LcmSyncSnapshot>,
    pub(in crate::package) recorder_status: vescpkg_rs::AtomicPacked<data_recorder::RecorderStatus>,
    pub(in crate::package) recorder_capture_active: core::sync::atomic::AtomicBool,
    pub(in crate::package) recorder_reset_phase: core::sync::atomic::AtomicBool,
}

impl FloatOutBoyShared {
    /// Initialize shared package state directly in heap payload storage without
    /// staging `FloatOutBoyPackageState` or all channels simultaneously on the
    /// startup call stack, returning the zero-sized channel capability bundles.
    pub(in crate::package) fn init_in_place(
        pitch: vescpkg_rs::Angle,
    ) -> (
        impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self>,
        FloatOutBoyStartTokens,
        imu_callback::ImuChannelPerms,
        AppDataChannelPerms,
    ) {
        let (main_to_imu, main_tx) = vescpkg_rs::Seqlock::init_in_place_unwritten();
        let (main_to_imu_cfg, cfg_tx) = vescpkg_rs::Seqlock::init_in_place_unwritten();
        let (main_to_imu_events, events_tx) = vescpkg_rs::Seqlock::init_in_place_unwritten();
        let (imu_to_main, imu_tx) = vescpkg_rs::Seqlock::init_in_place_zeroed();
        let (ride_telemetry, _) = vescpkg_rs::Seqlock::init_in_place_unwritten();
        // Thread setup publishes the selected image before any reader can run.
        let (active_config, _) = vescpkg_rs::Seqlock::init_in_place_unwritten();
        let (alerts_history, _) = vescpkg_rs::Seqlock::init_in_place_zeroed();
        let (main_to_aux, _) = vescpkg_rs::Seqlock::init_in_place_zeroed();
        let (aux_events, aux_event_tx, main_rx) = vescpkg_rs::SpscQueue::init_in_place();
        let (main_cmd_queue, main_cmd_tx, _) = vescpkg_rs::SpscQueue::init_in_place();
        let (recorder_queue, recorder_tx, recorder_rx) = vescpkg_rs::SpscQueue::init_in_place();
        let (main_state, main_state_perm) = vescpkg_rs::OwnerCell::init_in_place_zeroed(
            FloatOutBoyPackageState::init_in_place(pitch),
        );
        let (aux_leds, leds_perm) = vescpkg_rs::OwnerCell::init_in_place_zeroed(
            FloatOutBoyInternalLedOwner::default_in_place(),
        );

        let init = vescpkg_rs::init_zeroed_in_place!(FloatOutBoyShared {
            zeroed {
                main_state: main_state,
                aux_leds: aux_leds,
                main_to_imu: main_to_imu,
                main_to_imu_cfg: main_to_imu_cfg,
                main_to_imu_events: main_to_imu_events,
                imu_to_main: imu_to_main,
                ride_telemetry: ride_telemetry,
                active_config: active_config,
                pending_config: custom_config::PendingConfigMailbox::init_in_place_zeroed(),
                alerts_history: alerts_history,
                bms_sample: vescpkg_rs::ConfigMailbox::init_in_place_zeroed(),
                aux_events: aux_events,
                main_to_aux: main_to_aux,
                pending_tune: vescpkg_rs::ConfigMailbox::init_in_place_zeroed(),
                main_cmd_queue: main_cmd_queue,
                recorder_queue: recorder_queue,
                runtime_flags: vescpkg_rs::pin_init::zeroed(),
                lcm_sync: vescpkg_rs::pin_init::zeroed(),
                recorder_status: vescpkg_rs::pin_init::zeroed(),
                recorder_capture_active: vescpkg_rs::pin_init::zeroed(),
                recorder_reset_phase: vescpkg_rs::pin_init::zeroed(),
            },
            aux_motor_config: vescpkg_rs::sync::LatestValue::default(),
            startup_signal: StartupSignal::try_new(),
            led_dma: new_internal_led_dma_storage(),
            data_recorder: vescpkg_rs::PackageMutex::new(
                data_recorder::default_data_recorder_domain(recorder_rx),
            ),
        });
        let tokens = FloatOutBoyStartTokens {
            main_seed: MainWorkerSeed {
                #[cfg(test)]
                test_tune_order: 0,
                main_state: main_state_perm,
                tx: MainPublishPerms {
                    tx: main_tx,
                    cfg_tx,
                    events_tx,
                    rx: main_rx,
                },
            },
            aux_seed: AuxWorkerSeed {
                aux_event_tx,
                leds_perm,
            },
        };
        let imu_perms = imu_callback::ImuChannelPerms {
            imu_tx,
            recorder_tx,
        };
        let app_perms = AppDataChannelPerms { main_cmd_tx };
        (init, tokens, imu_perms, app_perms)
    }

    pub(in crate::package) fn with_imu_sample(&self, consume: impl FnOnce(PublishedImu<'_>)) {
        let _ = self.imu_to_main.read_with(|frame| {
            if let Some(sample) = frame.published() {
                consume(sample);
            }
        });
    }

    /// Attempt final teardown of the internal LED driver during package stop.
    #[cfg(not(feature = "alloc"))]
    pub(crate) fn close_internal_leds(&mut self) {
        let _ = self.aux_leds.get_mut().close_driver();
    }

    /// Read the latest packed runtime flags wait-free.
    #[inline]
    pub(crate) fn runtime_flags(&self) -> RuntimeFlagsSnapshot {
        self.runtime_flags.load()
    }

    /// Store packed runtime flags.
    #[inline]
    pub(in crate::package) fn store_runtime_flags(&self, snapshot: RuntimeFlagsSnapshot) {
        self.runtime_flags.store(snapshot);
    }

    pub(in crate::package) fn publish_initial(
        &self,
        state: &mut FloatOutBoyPackageState,
        tx: &mut MainPublishPerms,
    ) {
        self.publish_snapshots(state, tx);
        self.publish_pending_lcm(state);
    }

    pub(in crate::package) fn publish_ready(
        &self,
        state: &mut FloatOutBoyPackageState,
        tx: MainPublishPerms,
        now: SystemInstant,
    ) -> RunningPublisher {
        let mut publisher = RunningPublisher(tx);
        publisher.publish_tick(self, state, now);
        publisher
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn publish_snapshots(&self, state: &mut FloatOutBoyPackageState, tx: &mut MainPublishPerms) {
        self.publish_main_to_imu(state, tx);
        self.publish_ride_telemetry(state, &mut tx.tx);
        if state.active_config_dirty {
            self.publish_active_config(state, &mut tx.tx);
        }
        if let Some(ack) = state.pending_config_ack.take() {
            self.pending_config.mark_applied(ack);
        }
        if state.alerts_dirty {
            self.publish_alerts_history(state, &mut tx.tx);
        }
        self.store_runtime_flags(state.runtime_flags_snapshot());
    }

    fn publish_pending_lcm(&self, state: &mut FloatOutBoyPackageState) {
        if let Some(update) = state.pending_lcm.take() {
            self.lcm_sync.store(update);
        }
    }

    #[cold]
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn publish_main_to_imu_cfg(
        &self,
        state: &mut FloatOutBoyPackageState,
        perm: &mut vescpkg_rs::WriterPerm<imu_callback::ImuCfgTag>,
    ) {
        let cfg_payload = state.main_to_imu_cfg_payload();
        state.imu_cfg_ver = self.main_to_imu_cfg.write_ref_version(perm, &cfg_payload);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn publish_main_to_imu(
        &self,
        state: &mut FloatOutBoyPackageState,
        tx: &mut MainPublishPerms,
    ) {
        if !state.imu_cfg_ver.is_committed() {
            self.publish_main_to_imu_cfg(state, &mut tx.cfg_tx);
        }
        if !state.imu_events_ver.is_committed() {
            state.imu_events_ver = self
                .main_to_imu_events
                .write_ref_version(&mut tx.events_tx, &state.imu_events);
        }
        let fast = state.main_to_imu_fast();
        self.main_to_imu.write_ref(&mut tx.tx, &fast);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn publish_ride_telemetry(
        &self,
        state: &FloatOutBoyPackageState,
        perm: &mut vescpkg_rs::WriterPerm<MainWriterTag>,
    ) {
        self.ride_telemetry.write_pair_ref(
            perm,
            &state.all_data_payloads,
            &state.ride_telemetry_details(),
        );
    }

    #[cold]
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn publish_active_config(
        &self,
        state: &mut FloatOutBoyPackageState,
        perm: &mut vescpkg_rs::WriterPerm<MainWriterTag>,
    ) {
        let mut words = vescpkg_rs::PackedWords::<{ custom_config::CONFIG_SEQLOCK_WORDS }>::ZERO;
        words.with_bytes_le_mut(|bytes| {
            if let Some(image) = bytes.first_chunk_mut::<FLOAT_OUT_BOY_CONFIG_LEN>() {
                state.config.encode_into_bytes(image);
            }
        });
        self.active_config.write_ref(perm, &words);
        state.active_config_dirty = false;
    }

    #[cold]
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn publish_alerts_history(
        &self,
        state: &mut FloatOutBoyPackageState,
        perm: &mut vescpkg_rs::WriterPerm<MainWriterTag>,
    ) {
        self.alerts_history.write_ref(perm, &state.alert_tracker);
        state.alerts_dirty = false;
    }

    #[cfg(test)]
    pub(in crate::package) fn publish_main_to_aux(
        &self,
        state: &mut FloatOutBoyPackageState,
        perm: &mut vescpkg_rs::WriterPerm<MainWriterTag>,
    ) {
        self.main_to_aux.write_ref(perm, &state.aux_led_state());
        state.main_to_aux_publish = AuxPublishState::Published;
    }

    /// Access package state directly when holding exclusive ownership.
    pub(crate) fn state_mut(&mut self) -> &mut FloatOutBoyPackageState {
        self.main_state.get_mut()
    }

    /// Borrow the optional startup wakeup signal.
    pub(crate) const fn startup_signal(&self) -> &StartupSignal {
        &self.startup_signal
    }

    pub(crate) fn signal_startup(&self) {
        self.startup_signal.signal();
    }
}
