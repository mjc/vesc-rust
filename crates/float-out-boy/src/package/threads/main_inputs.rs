//! Main consumes coalesced snapshots and drains ordered commands before each ride decision.

use crate::package::FloatOutBoyShared;
use crate::package::app_data::MainCommand;
use crate::package::state::{
    ConfigPersistenceOutcome, FloatOutBoyPackageState, MainConsumerTag, RestoreKind, TuneCommand,
};
use vescpkg_rs::{ConsumerPerm, FirmwareEffects, SystemInstant};

#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn drain_pending_config_mailbox(
    shared: &FloatOutBoyShared,
    state: &mut FloatOutBoyPackageState,
    now: SystemInstant,
) {
    let _ = shared.pending_config.with_unapplied(|ack, image| {
        state.accept_pending_config(ack, image, now);
    });
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn drain_bms_sample_mailbox(
    shared: &FloatOutBoyShared,
    state: &mut FloatOutBoyPackageState,
) {
    let _ = shared.bms_sample.with_unapplied(|seq, sample| {
        shared.bms_sample.mark_applied(seq);
        state.record_bms_sample(*sample);
    });
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn drain_aux_events_queue(
    shared: &FloatOutBoyShared,
    main_rx: &mut ConsumerPerm<MainConsumerTag>,
    state: &mut FloatOutBoyPackageState,
) {
    shared
        .aux_motor_config
        .consume(main_rx, |config| state.ingest_motor_config(*config));
    let events = (0..shared.aux_events.capacity()).map_while(|_| shared.aux_events.pop(main_rx));
    for event in events {
        state.finish_internal_led_step(event);
    }
}

/// An ordered generation is retired even when Main rejects the ride-time edit.
enum DueTune<'a> {
    Valid(&'a [u8]),
    Invalid,
}

impl<'a> DueTune<'a> {
    fn at_order(bytes: &'a [u8], order: u8) -> Option<Self> {
        let (wire, &[len, edits]) = bytes.split_last_chunk::<2>()?;
        (edits == order).then(|| match wire.get(..usize::from(len)) {
            Some(payload) => Self::Valid(payload),
            None => Self::Invalid,
        })
    }

    fn consume(self, state: &mut FloatOutBoyPackageState, now: SystemInstant) {
        match self {
            Self::Valid(payload) => {
                state.apply_tune_config(TuneCommand::Runtime(payload), now);
            }
            Self::Invalid => {}
        }
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn drain_main_cmd_queue(
    shared: &FloatOutBoyShared,
    main_rx: &mut ConsumerPerm<MainConsumerTag>,
    tune_order: &mut u8,
    state: &mut FloatOutBoyPackageState,
    io: &FirmwareEffects,
    now: SystemInstant,
    should_terminate: bool,
) -> Result<bool, vescpkg_rs::ReadContended> {
    // Snapshot the command count first so a racing Save cannot overtake its tune.
    // At most 16 edits can be outstanding, so the wrapping byte is unambiguous.
    let count = shared.main_cmd_queue.len();
    let mut scratch = core::mem::MaybeUninit::uninit();
    let mut tune = shared.pending_tune.snapshot_into(&mut scratch)?;
    let mut wrote_flash = false;
    let mut commands = (0..count).map_while(|_| shared.main_cmd_queue.pop(main_rx));
    loop {
        tune.apply_if(|words| {
            words.with_bytes_le(|bytes| {
                DueTune::at_order(bytes, *tune_order)
                    .map(|due| due.consume(state, now))
                    .is_some()
            })
        });
        let Some(cmd) = commands.next() else {
            break;
        };
        if cmd.orders_tune() {
            *tune_order = tune_order.wrapping_add(1);
        }
        match cmd {
            MainCommand::CfgSave => {
                state.request_active_config_persistence();
                wrote_flash |=
                    state.flush_parked_config_persistence(io, now, false, should_terminate)
                        == ConfigPersistenceOutcome::Attempted;
            }
            MainCommand::CfgRestore => state.queue_config_restore(RestoreKind::Settings),
            MainCommand::Lock { disabled } => {
                state.queue_config_restore(RestoreKind::Lock(disabled));
            }
            MainCommand::Handtest { enabled } => {
                if let Some(kind) = state.prepare_handtest_command(enabled) {
                    state.queue_config_restore(kind);
                }
            }
            MainCommand::Flywheel(request) => {
                if let Some(kind) = state.prepare_flywheel_request_at(request, None) {
                    state.queue_config_restore(kind);
                }
            }
            MainCommand::TuneDefaults => {
                state.apply_tune_config(TuneCommand::Defaults, now);
            }
            MainCommand::TuneTilt(ref tune) => {
                state.apply_tune_config(TuneCommand::Tilt(tune), now);
            }
            MainCommand::TuneOther(ref tune) => {
                state.apply_tune_config(TuneCommand::Other(tune), now);
            }
            MainCommand::Booster(bytes) => {
                state.apply_tune_config(TuneCommand::Booster(bytes), now);
            }
            MainCommand::ChargingState(reading) => {
                state.handle_charging_state_command(now, reading);
            }
            MainCommand::Remote(value) => state.handle_remote_command(now, value),
            MainCommand::AlertsClearFatal => state.clear_fatal_alert(),
            MainCommand::LightsControl { mask, value, seq } => {
                state.apply_lights_control_command(mask, value, seq);
            }
        }
    }
    Ok(wrote_flash)
}

pub(in crate::package) fn drain_main_inputs(
    shared: &FloatOutBoyShared,
    main_rx: &mut ConsumerPerm<MainConsumerTag>,
    tune_order: &mut u8,
    state: &mut FloatOutBoyPackageState,
    io: &FirmwareEffects,
    now: SystemInstant,
    should_terminate: bool,
) -> bool {
    drain_pending_config_mailbox(shared, state, now);
    drain_bms_sample_mailbox(shared, state);
    if shared.aux_motor_config.has_pending() || !shared.aux_events.is_empty() {
        drain_aux_events_queue(shared, main_rx, state);
    }
    drain_main_cmd_queue(
        shared,
        main_rx,
        tune_order,
        state,
        io,
        now,
        should_terminate,
    )
    .unwrap_or(false)
}
