use crate::leds::{
    FloatOutBoyHardwareLedsConfig, FloatOutBoyLedRenderer, FloatOutBoyLedTravelDirection,
    FloatOutBoyLedUpdate, FloatOutBoyLedsConfig,
};
use vescpkg_rs::{FallibleBox, MotorTelemetry, SystemInstant, TickDuration};

use super::FloatOutBoyPackageState;

mod driver;
#[cfg(not(target_arch = "arm"))]
mod hardware;

use driver::FloatOutBoyInternalLedDriver;

const CONFIRMATION_COOLDOWN: TickDuration = TickDuration::saturating_from_millis(800);

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum ConfirmationCooldown {
    #[default]
    Ready,
    Active(SystemInstant),
}

impl ConfirmationCooldown {
    fn can_trigger(self, now: SystemInstant) -> bool {
        match self {
            Self::Ready => true,
            Self::Active(timer) => now
                .checked_duration_since(timer)
                .is_some_and(|elapsed| elapsed > CONFIRMATION_COOLDOWN),
        }
    }

    fn expire(&mut self, now: SystemInstant) {
        if self.can_trigger(now) {
            *self = Self::Ready;
        }
    }
}

#[derive(Debug)]
struct FloatOutBoyInternalLedRuntime {
    renderer: FloatOutBoyLedRenderer,
    config: FloatOutBoyLedsConfig,
    driver: FloatOutBoyInternalLedDriver,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum PendingLedUpdate {
    #[default]
    None,
    EffectsDirty,
    Refresh,
}

/// Minimal LED request and status state shared with `FloatOutBoyAuxWorker`.
#[derive(Debug, Default)]
#[cfg_attr(test, derive(Clone, PartialEq))]
pub(super) struct InternalLedSharedState {
    pending_confirmation: Option<SystemInstant>,
    confirmation_cooldown: ConfirmationCooldown,
    pending_update: PendingLedUpdate,
    // Unknown until the worker has completed the latest hardware request.
    operational: Option<bool>,
    driver_uses_b6: bool,
}

#[derive(Clone, Copy)]
pub(in crate::package) struct InternalLedFrameSnapshot {
    pub(in crate::package) mode: crate::protocol::FloatOutBoyMode,
    pub(in crate::package) travel_direction: FloatOutBoyLedTravelDirection,
    pub(in crate::package) footpad: crate::protocol::FloatOutBoyFootpadState,
    pub(in crate::package) pitch: vescpkg_rs::Angle,
    pub(in crate::package) duty_cycle: f32,
    pub(in crate::package) motor_saturation: f32,
    pub(in crate::package) battery_saturation: f32,
}

impl InternalLedSharedState {
    pub(super) const fn operational_is_some(&self) -> bool {
        self.operational.is_some()
    }
}

#[derive(Clone, Copy)]
pub(in crate::package) enum LedCommand {
    None,
    UpdateConfig(FloatOutBoyLedsConfig),
    Replace {
        configuration: Option<(FloatOutBoyHardwareLedsConfig, FloatOutBoyLedsConfig)>,
    },
}

/// Snapshot taken under the state lock and rendered outside it by `FloatOutBoyAuxWorker`.
pub(in crate::package) struct InternalLedStepSnapshot {
    pub(in crate::package) command: LedCommand,
    pub(in crate::package) operational: Option<bool>,
    pub(in crate::package) confirmation: Option<SystemInstant>,
    pub(in crate::package) run_state: crate::protocol::FloatOutBoyRunState,
    pub(in crate::package) frame: Option<InternalLedFrameSnapshot>,
}

impl InternalLedStepSnapshot {
    pub(in crate::package) fn needs_clock(&self) -> bool {
        self.frame.is_some()
    }

    pub(in crate::package) fn needs_publication(&self, outcome: &InternalLedStepOutcome) -> bool {
        // Only a hardware refresh can change pins or need a retry. It always
        // clears the published status, even when replacing a working strip.
        self.operational != Some(outcome.operational)
    }
}

/// Status and retry metadata published back after an unlocked LED step.
#[derive(Clone, Copy)]
pub(in crate::package) struct InternalLedStepOutcome {
    pub(in crate::package) confirmation: Option<SystemInstant>,
    pub(in crate::package) retry_refresh: bool,
    pub(in crate::package) operational: bool,
    pub(in crate::package) driver_uses_b6: bool,
}

/// Worker-owned internal LED renderer and DMA driver.
///
/// On ARM, `FloatOutBoyAuxWorker` holds this owner for its lifetime so
/// `WorkerThread` teardown drops the inner `Ws2812Strip` via RAII, releasing
/// DMA storage and the peripheral lease on success or retaining both safely if
/// hardware stop fails.
#[derive(Debug, Default)]
pub(in crate::package) struct FloatOutBoyInternalLedOwner {
    runtime: Option<FallibleBox<FloatOutBoyInternalLedRuntime>>,
}

impl FloatOutBoyInternalLedOwner {
    pub(in crate::package) const fn new() -> Self {
        Self { runtime: None }
    }

    pub(in crate::package) fn is_operational(&self) -> bool {
        self.runtime
            .as_deref()
            .is_some_and(|runtime| runtime.driver.is_operational())
    }

    pub(in crate::package) fn uses_b6(&self) -> bool {
        self.runtime
            .as_deref()
            .is_some_and(|runtime| runtime.driver.uses_b6())
    }

    pub(in crate::package) fn needs_frame_for(&self, command: &LedCommand) -> bool {
        match command {
            LedCommand::Replace { configuration } => {
                configuration.as_ref().is_some_and(|(_, c)| c.on)
            }
            LedCommand::UpdateConfig(next) => self
                .runtime
                .as_deref()
                .is_some_and(|r| r.renderer.needs_frame(next)),
            LedCommand::None => self
                .runtime
                .as_deref()
                .is_some_and(|r| r.renderer.needs_frame(&r.config)),
        }
    }

    /// Apply a snapshot outside the package state lock and return status for publication.
    pub(in crate::package) fn run_step(
        &mut self,
        snapshot: &InternalLedStepSnapshot,
        telemetry: &impl MotorTelemetry,
        current_time: f32,
        paint: impl FnOnce(&FloatOutBoyLedRenderer),
    ) -> InternalLedStepOutcome {
        self.run_step_with_teardown(
            snapshot,
            telemetry,
            current_time,
            |runtime| runtime.driver.close(),
            paint,
        )
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn run_step_with_teardown(
        &mut self,
        snapshot: &InternalLedStepSnapshot,
        telemetry: &impl MotorTelemetry,
        current_time: f32,
        teardown: impl FnOnce(&mut FloatOutBoyInternalLedRuntime) -> bool,
        paint: impl FnOnce(&FloatOutBoyLedRenderer),
    ) -> InternalLedStepOutcome {
        let retry_refresh = match snapshot.command {
            LedCommand::Replace { configuration } => {
                let closed = self.runtime.as_deref_mut().is_none_or(teardown);
                if closed {
                    self.runtime = None;
                    if let Some((hardware, config)) = configuration {
                        self.runtime = configure_runtime(hardware, config);
                    }
                }
                !closed
            }
            LedCommand::UpdateConfig(_) | LedCommand::None => false,
        };

        if !retry_refresh && let Some(runtime) = self.runtime.as_deref_mut() {
            if let LedCommand::UpdateConfig(config) = snapshot.command {
                runtime.config = config;
            }
            if let Some(timestamp) = snapshot.confirmation {
                runtime
                    .renderer
                    .force_confirmation(timestamp.since_wrap().as_vesc_seconds().as_seconds());
            }
            if runtime.renderer.update_with(
                &runtime.config,
                snapshot.run_state,
                current_time,
                || {
                    let frame = snapshot.frame?;
                    Some(FloatOutBoyLedUpdate {
                        run_state: snapshot.run_state,
                        mode: frame.mode,
                        travel_direction: frame.travel_direction,
                        footpad: frame.footpad,
                        pitch_degrees: crate::protocol::degrees(frame.pitch),
                        distance: telemetry.signed_trip_distance().distance().as_meters(),
                        battery_level: telemetry.battery_level().as_fraction(),
                        duty_cycle: frame.duty_cycle,
                        motor_current_saturation: frame.motor_saturation,
                        battery_current_saturation: frame.battery_saturation,
                        moving: telemetry
                            .electrical_speed()
                            .rpm()
                            .as_revolutions_per_minute()
                            .abs()
                            > 10.0,
                    })
                },
            ) && runtime.driver.render(&runtime.renderer)
            {
                paint(&runtime.renderer);
            }
        }

        InternalLedStepOutcome {
            confirmation: snapshot.confirmation,
            retry_refresh,
            operational: self.is_operational(),
            driver_uses_b6: self.uses_b6(),
        }
    }

    #[cfg(test)]
    pub(crate) fn configure(
        &mut self,
        hardware: FloatOutBoyHardwareLedsConfig,
        config: FloatOutBoyLedsConfig,
    ) {
        self.runtime = configure_runtime(hardware, config);
    }

    #[cfg(test)]
    pub(crate) fn has_runtime_for_test(&self) -> bool {
        self.runtime.is_some()
    }

    #[cfg(test)]
    pub(crate) fn config_for_test(&self) -> Option<FloatOutBoyLedsConfig> {
        self.runtime.as_deref().map(|runtime| runtime.config)
    }

    #[cfg(test)]
    pub(crate) fn confirmation_start_for_test(&self) -> Option<f32> {
        self.runtime
            .as_deref()
            .map(|runtime| runtime.renderer.confirmation_start_for_test())
    }
}

impl FloatOutBoyPackageState {
    fn configured_for_b6(&self) -> bool {
        self.serialized_config
            .hardware_led_mode()
            .uses_internal_leds()
            && self.serialized_config.hardware_led_pin() == crate::leds::FloatOutBoyLedPin::B6
    }

    pub(super) fn leds_reserve_ppm(&self) -> bool {
        // Keep the old pin reserved until the aux worker finishes closing it.
        self.configured_for_b6() || self.internal_leds.driver_uses_b6
    }

    pub(super) fn internal_leds_capable(&self) -> bool {
        if !self
            .serialized_config
            .hardware_led_mode()
            .uses_internal_leds()
        {
            return false;
        }
        // The AppUI can query Info only once, before the first aux tick. Use
        // wiring viability until setup finishes, then honor actual open failures.
        if let Some(operational) = self.internal_leds.operational {
            return operational;
        }
        self.serialized_config
            .led_hardware()
            .is_some_and(|hardware| {
                FloatOutBoyInternalLedDriver::required_pulse_count(hardware).is_some()
            })
    }

    pub(super) fn request_internal_led_refresh(&mut self) {
        self.internal_leds.operational = None;
        self.internal_leds.pending_update = PendingLedUpdate::Refresh;
    }

    pub(super) fn mark_internal_led_effects_dirty(&mut self) {
        if self.internal_leds.pending_update == PendingLedUpdate::None {
            self.internal_leds.pending_update = PendingLedUpdate::EffectsDirty;
        }
    }

    pub(crate) fn start_internal_led_confirmation(&mut self, system_time_ticks: SystemInstant) {
        if self
            .internal_leds
            .confirmation_cooldown
            .can_trigger(system_time_ticks)
        {
            self.internal_leds.confirmation_cooldown =
                ConfirmationCooldown::Active(system_time_ticks);
            self.internal_leds.pending_confirmation = Some(system_time_ticks);
        }
    }

    #[cfg(test)]
    pub(in crate::package) fn take_internal_led_step(
        &mut self,
        owner: &FloatOutBoyInternalLedOwner,
        system_time_ticks: SystemInstant,
    ) -> InternalLedStepSnapshot {
        self.internal_leds
            .confirmation_cooldown
            .expire(system_time_ticks);
        let confirmation = self
            .internal_leds
            .pending_confirmation
            .take()
            .filter(|&timestamp| {
                !ConfirmationCooldown::Active(timestamp).can_trigger(system_time_ticks)
            });
        let command = match core::mem::take(&mut self.internal_leds.pending_update) {
            PendingLedUpdate::Refresh => {
                let configuration = self
                    .serialized_config
                    .led_hardware()
                    .filter(|hardware| hardware.mode.uses_internal_leds())
                    .and_then(|hardware| Some((hardware, self.effective_led_effects()?)));
                // Keep B6 reserved until the worker publishes the result, even if
                // a newer request switches pins while the lock is released.
                self.internal_leds.driver_uses_b6 |=
                    configuration.as_ref().is_some_and(|(hardware, _)| {
                        hardware.pin == crate::leds::FloatOutBoyLedPin::B6
                    });
                LedCommand::Replace { configuration }
            }
            PendingLedUpdate::EffectsDirty => self
                .effective_led_effects()
                .map_or(LedCommand::None, LedCommand::UpdateConfig),
            PendingLedUpdate::None => LedCommand::None,
        };
        let ride_state = self.all_data_payloads.ride_state();
        let drawing = match &command {
            LedCommand::Replace { configuration } => {
                configuration.as_ref().is_some_and(|(_, c)| c.on)
            }
            LedCommand::UpdateConfig(next) => owner
                .runtime
                .as_deref()
                .is_some_and(|r| r.renderer.needs_frame(next)),
            LedCommand::None => owner
                .runtime
                .as_deref()
                .is_some_and(|r| r.renderer.needs_frame(&r.config)),
        };
        let frame = (drawing
            && ride_state.run_state() != crate::protocol::FloatOutBoyRunState::Startup)
            .then(|| {
                let (motor_saturation, battery_saturation) = self.current_saturations();
                InternalLedFrameSnapshot {
                    mode: ride_state.mode(),
                    travel_direction: if ride_state.darkride().is_active() {
                        FloatOutBoyLedTravelDirection::Reversed
                    } else {
                        FloatOutBoyLedTravelDirection::Normal
                    },
                    footpad: self.all_data_payloads.footpad().state(),
                    pitch: self.all_data_payloads.pitch(),
                    duty_cycle: self.all_data_payloads.duty_cycle().ratio().as_ratio(),
                    motor_saturation,
                    battery_saturation,
                }
            });
        InternalLedStepSnapshot {
            command,
            operational: self.internal_leds.operational,
            confirmation,
            run_state: ride_state.run_state(),
            frame,
        }
    }

    pub(in crate::package) fn finish_internal_led_step(&mut self, outcome: InternalLedStepOutcome) {
        self.internal_leds.driver_uses_b6 = outcome.driver_uses_b6;
        if outcome.retry_refresh {
            self.request_internal_led_refresh();
            if self.internal_leds.pending_confirmation.is_none() {
                self.internal_leds.pending_confirmation = outcome.confirmation;
            }
        } else if self.internal_leds.pending_update != PendingLedUpdate::Refresh {
            self.internal_leds.operational = Some(outcome.operational);
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn prepare_aux_led_state(
        &mut self,
        system_time_ticks: Option<SystemInstant>,
    ) -> crate::package::threads::AuxLedState {
        if let Some(now) = system_time_ticks {
            self.internal_leds.confirmation_cooldown.expire(now);
            if let Some(timestamp) = self
                .internal_leds
                .pending_confirmation
                .take()
                .filter(|&timestamp| !ConfirmationCooldown::Active(timestamp).can_trigger(now))
            {
                self.main_to_aux_confirm_seq = self.main_to_aux_confirm_seq.wrapping_add(1);
                self.main_to_aux_confirm_ticks = timestamp.as_ticks();
            }
        }
        match core::mem::take(&mut self.internal_leds.pending_update) {
            PendingLedUpdate::Refresh => {
                let hw_opt = self
                    .serialized_config
                    .led_hardware()
                    .filter(|hw| hw.mode.uses_internal_leds());
                let effects_opt = hw_opt.and_then(|_| self.effective_led_effects());
                if let (Some(hardware), Some(_)) = (hw_opt, effects_opt) {
                    self.internal_leds.driver_uses_b6 |=
                        hardware.pin == crate::leds::FloatOutBoyLedPin::B6;
                    self.main_to_aux_replace_open = true;
                } else {
                    self.main_to_aux_replace_open = false;
                }
                self.main_to_aux_replace_seq = self.main_to_aux_replace_seq.wrapping_add(1);
            }
            PendingLedUpdate::EffectsDirty => {
                if self.effective_led_effects().is_some() {
                    self.main_to_aux_effects_seq = self.main_to_aux_effects_seq.wrapping_add(1);
                }
            }
            PendingLedUpdate::None => {}
        }

        let (motor_saturation, battery_saturation) = self.current_saturations();
        crate::package::threads::AuxLedState {
            replace_seq: self.main_to_aux_replace_seq,
            replace_open: self.main_to_aux_replace_open,
            effects_seq: self.main_to_aux_effects_seq,
            confirmation_seq: self.main_to_aux_confirm_seq,
            confirmation_ticks: self.main_to_aux_confirm_ticks,
            motor_saturation,
            battery_saturation,
        }
    }

    pub(in crate::package) fn has_pending_main_to_aux_command(&self) -> bool {
        self.internal_leds.pending_update != PendingLedUpdate::None
            || self.internal_leds.pending_confirmation.is_some()
    }

    #[cfg(test)]
    pub(crate) fn internal_leds_operational(&self) -> bool {
        self.internal_leds.operational == Some(true)
    }

    #[cfg(test)]
    pub(super) fn internal_led_refresh_pending_for_test(&self) -> bool {
        self.internal_leds.pending_update == PendingLedUpdate::Refresh
    }

    #[cfg(test)]
    fn pending_internal_led_confirmation_for_test(&self) -> Option<SystemInstant> {
        self.internal_leds.pending_confirmation
    }

    #[cfg(test)]
    pub(crate) fn internal_led_confirmation_start_for_test(&self) -> Option<f32> {
        self.internal_leds
            .pending_confirmation
            .or_else(|| {
                (self.main_to_aux_confirm_seq != 0)
                    .then(|| SystemInstant::from_ticks(self.main_to_aux_confirm_ticks))
            })
            .map(|timestamp| timestamp.since_wrap().as_vesc_seconds().as_seconds())
    }
}

#[cfg(test)]
mod tests;

#[cfg_attr(target_arch = "arm", inline(never))]
fn configure_runtime(
    hardware: FloatOutBoyHardwareLedsConfig,
    config: FloatOutBoyLedsConfig,
) -> Option<FallibleBox<FloatOutBoyInternalLedRuntime>> {
    if !hardware.mode.uses_internal_leds() {
        return None;
    }
    let runtime = FloatOutBoyInternalLedRuntime {
        renderer: FloatOutBoyLedRenderer::new(hardware, config, 0.0),
        config,
        driver: FloatOutBoyInternalLedDriver::new(hardware),
    };
    let mut runtime = FallibleBox::try_new(runtime).ok()?;
    runtime.driver.open().then_some(runtime)
}
