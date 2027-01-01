//! Aux drives LED hardware and refreshes motor settings and IMU rates.

use super::{AuxEvent, AuxLedState};
use crate::config::decode_led_update_into;
use crate::leds::{
    FloatOutBoyHardwareLedsConfig, FloatOutBoyLedTravelDirection, FloatOutBoyLedUpdate,
    FloatOutBoyLedsConfig,
};
use crate::package::FloatOutBoyShared;
use crate::package::state::{AuxWorkerSeed, snapshot_motor_config};
use crate::package::state::{InternalLedStepOutcome, LedFramePhase};
use crate::protocol::FloatOutBoyRunState;
use core::time::Duration;
use vescpkg_rs::FirmwareThreads;
use vescpkg_rs::{Firmware, FirmwareEffects, SampleRate, SystemInstant, ThreadPriority};

// C map: `LEDS_REFRESH_RATE` is `30` at `third_party/float-out-boy/src/leds.h:26`;
// `aux_thd` sleeps `1e6 / LEDS_REFRESH_RATE` at `third_party/float-out-boy/src/main.c:1155`.
const FLOAT_OUT_BOY_LEDS_REFRESH_RATE_HZ: u32 = 30;
const FLOAT_OUT_BOY_AUX_LOOP_TIME_US: u32 = 1_000_000 / FLOAT_OUT_BOY_LEDS_REFRESH_RATE_HZ;

const AUX_MOTOR_CONFIG_REFRESH_INTERVAL: vescpkg_rs::TickDuration =
    vescpkg_rs::TickDuration::saturating_from_millis(500);
pub(super) const AUX_STARTUP_WAIT_TIMEOUT: vescpkg_rs::TickDuration =
    vescpkg_rs::TickDuration::saturating_from_millis(20);
pub(in crate::package) fn aux_motor_config_refresh_due(
    last_refresh: SystemInstant,
    now: SystemInstant,
) -> bool {
    now.wrapping_duration_since(last_refresh) > AUX_MOTOR_CONFIG_REFRESH_INTERVAL
}

fn run_aux_thread_startup(shared: &FloatOutBoyShared, firmware: Firmware) -> bool {
    let threads = firmware.threads();
    let configured = shared.runtime_flags().startup_configured();
    let ready = if configured {
        !threads.should_terminate()
    } else {
        shared
            .startup_signal()
            .wait_until(&threads, AUX_STARTUP_WAIT_TIMEOUT, || {
                shared.runtime_flags().startup_configured()
            })
    };
    if !ready {
        return false;
    }
    if let Ok(priority) = ThreadPriority::try_new(-1) {
        let _ = threads.set_priority(priority);
    }
    true
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum LedAction {
    None,
    UpdateEffects,
    Close,
    ReplaceOpen,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum LedPublication {
    Proceed,
    Backpressured,
    RetryRefresh,
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn decode_led_config_into(
    shared: &FloatOutBoyShared,
    hardware_out: Option<&mut FloatOutBoyHardwareLedsConfig>,
    effects_out: &mut FloatOutBoyLedsConfig,
) -> Option<()> {
    shared
        .active_config
        .read_with(|words| {
            words.with_bytes_le(|bytes| decode_led_update_into(bytes, effects_out, hardware_out))
        })?
        .then_some(())?;
    let flags = shared.runtime_flags();
    effects_out.on = flags.lights_enabled();
    effects_out.headlights_on = flags.headlights_enabled();
    Some(())
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn read_led_frame(
    shared: &FloatOutBoyShared,
    mail: &AuxLedState,
    firmware: Firmware,
) -> Option<FloatOutBoyLedUpdate> {
    let mut ride = core::mem::MaybeUninit::uninit();
    let (data, _) = shared.ride_telemetry.read_into_uninit(&mut ride)?;
    let ride_state = data.ride_state();
    if ride_state.run_state() == FloatOutBoyRunState::Startup {
        return None;
    }
    let telemetry = firmware.telemetry();
    let (motor_current_saturation, battery_current_saturation) =
        data.current_saturations(mail.motor_limits, mail.battery_limits);
    Some(FloatOutBoyLedUpdate {
        run_state: ride_state.run_state(),
        mode: ride_state.mode(),
        travel_direction: if ride_state.darkride().is_active() {
            FloatOutBoyLedTravelDirection::Reversed
        } else {
            FloatOutBoyLedTravelDirection::Normal
        },
        footpad: data.footpad().state(),
        pitch_degrees: data.pitch().as_degrees(),
        distance: telemetry.signed_trip_distance().distance().as_meters(),
        battery_level: telemetry.battery_level().as_fraction(),
        duty_cycle: data.duty_cycle().ratio().as_ratio(),
        motor_current_saturation,
        battery_current_saturation,
        moving: telemetry
            .electrical_speed()
            .rpm()
            .as_revolutions_per_minute()
            .abs()
            > 10.0,
    })
}

pub(crate) struct FloatOutBoyAuxWorker {
    seed: AuxWorkerSeed,
    last_motor_config_refresh: SystemInstant,
    last_replace_seq: u32,
    last_effects_seq: u32,
    last_confirm_seq: u32,
    last_operational: Option<bool>,
    pending_led: Option<InternalLedStepOutcome>,
    last_imu_sample_rate: SampleRate,
}

impl FloatOutBoyAuxWorker {
    fn push_event(&mut self, shared: &FloatOutBoyShared, event: AuxEvent) -> bool {
        shared
            .aux_events
            .push(&mut self.seed.aux_event_tx, event)
            .is_ok()
    }

    // Keep the result until Main accepts it. Repeating the driver action
    // would open hardware twice or lose the failed-close confirmation.
    fn publish_led_result(
        &mut self,
        shared: &FloatOutBoyShared,
        outcome: InternalLedStepOutcome,
    ) -> LedPublication {
        if !self.push_event(shared, AuxEvent::LedHardware(outcome)) {
            self.pending_led = Some(outcome);
            return LedPublication::Backpressured;
        }
        self.last_operational = Some(outcome.operational);
        if outcome.retry_refresh {
            LedPublication::RetryRefresh
        } else {
            LedPublication::Proceed
        }
    }

    fn select_led_action(&self, mail: &AuxLedState) -> LedAction {
        if mail.replace_seq != self.last_replace_seq {
            if mail.replace_open {
                LedAction::ReplaceOpen
            } else {
                LedAction::Close
            }
        } else if mail.effects_seq != self.last_effects_seq {
            LedAction::UpdateEffects
        } else {
            LedAction::None
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn run_led_step(
        &mut self,
        shared: &FloatOutBoyShared,
        firmware: Firmware,
        system_time_ticks: SystemInstant,
    ) {
        #[cfg(not(feature = "alloc"))]
        let dma_buffer = Some(&shared.led_dma);
        #[cfg(feature = "alloc")]
        let dma_buffer = None;
        if let Some(outcome) = self.pending_led.take()
            && self.publish_led_result(shared, outcome) != LedPublication::Proceed
        {
            return;
        }
        let imu_sample_rate = firmware.settings().imu_sample_rate();
        if imu_sample_rate != self.last_imu_sample_rate
            && self.push_event(
                shared,
                AuxEvent::ImuRate {
                    rate: imu_sample_rate,
                    at: system_time_ticks,
                },
            )
        {
            self.last_imu_sample_rate = imu_sample_rate;
        }

        let _ = shared.main_to_aux.read_with(|mail| {
            let action = self.select_led_action(mail);
            let confirmation = (mail.confirmation_seq != self.last_confirm_seq)
                .then(|| SystemInstant::from_ticks(mail.confirmation_ticks));

            let replaced = match action {
                LedAction::ReplaceOpen | LedAction::Close => true,
                LedAction::UpdateEffects | LedAction::None => false,
            };
            let Some(outcome) = shared
                .aux_leds
                .with_mut(&mut self.seed.leds_perm, |leds| {
                    let mut phase = LedFramePhase::Draw;
                    let retry_refresh = match action {
                        LedAction::ReplaceOpen | LedAction::UpdateEffects => {
                            let mut hardware = FloatOutBoyHardwareLedsConfig::default();
                            decode_led_config_into(
                                shared,
                                replaced.then_some(&mut hardware),
                                leds.config_mut(),
                            )?;
                            if replaced {
                                if !leds.close_driver() {
                                    return Some(leds.step_outcome(confirmation, true));
                                }
                                if leds.open_with_hardware(&hardware, dma_buffer) {
                                    phase = LedFramePhase::Latch;
                                }
                            }
                            false
                        }
                        LedAction::Close => !leds.close_driver(),
                        LedAction::None => false,
                    };

                    if !retry_refresh {
                        leds.render_step(confirmation, phase, || {
                            let frame = read_led_frame(shared, mail, firmware)?;
                            Some((frame, firmware.clock().uptime()))
                        });
                    }

                    Some(leds.step_outcome(confirmation, retry_refresh))
                })
                .flatten()
            else {
                return;
            };

            self.last_replace_seq = mail.replace_seq;
            self.last_effects_seq = mail.effects_seq;
            self.last_confirm_seq = mail.confirmation_seq;
            if replaced
                || outcome.retry_refresh
                || self.last_operational != Some(outcome.operational)
            {
                self.publish_led_result(shared, outcome);
            }
        });
    }

    fn housekeeping(&mut self, shared: &FloatOutBoyShared, firmware: Firmware, now: SystemInstant) {
        if aux_motor_config_refresh_due(self.last_motor_config_refresh, now) {
            let config = snapshot_motor_config(firmware.telemetry(), firmware.settings());
            // Leave the refresh due if Main is taking the previous value.
            if shared
                .aux_motor_config
                .try_publish(&mut self.seed.aux_event_tx, config)
            {
                self.last_motor_config_refresh = now;
            }
        }
    }
}

impl vescpkg_rs::Worker<FloatOutBoyShared> for FloatOutBoyAuxWorker {
    type Seed = AuxWorkerSeed;

    fn start(
        shared: &FloatOutBoyShared,
        seed: Self::Seed,
        fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Option<Self> {
        // C map: Float Out Boy v1.2.1 `aux_thd` starts at
        // `third_party/float-out-boy/src/main.c:1130`.
        if !run_aux_thread_startup(shared, *fw) {
            return None;
        }
        Some(Self {
            seed,
            last_motor_config_refresh: SystemInstant::default(),
            last_replace_seq: 0,
            last_effects_seq: 0,
            last_confirm_seq: 0,
            last_operational: None,
            pending_led: None,
            last_imu_sample_rate: SampleRate::from_hertz(0.0),
        })
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn step(
        &mut self,
        shared: &FloatOutBoyShared,
        fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Option<Duration> {
        let system_time_ticks = fw.clock().now();
        self.run_led_step(shared, *fw, system_time_ticks);
        self.housekeeping(shared, *fw, system_time_ticks);
        if fw.threads().should_terminate() {
            let _ = shared.aux_leds.with_mut(&mut self.seed.leds_perm, |leds| {
                let _ = leds.close_driver();
            });
            return None;
        }
        Some(Duration::from_micros(u64::from(
            FLOAT_OUT_BOY_AUX_LOOP_TIME_US,
        )))
    }
}
