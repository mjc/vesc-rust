use crate::leds::{
    FloatOutBoyHardwareLedsConfig, FloatOutBoyLedRenderer, FloatOutBoyLedUpdate,
    FloatOutBoyLedsConfig, LedRunState,
};
#[cfg(test)]
use vescpkg_rs::FirmwareMotorTelemetry;
use vescpkg_rs::{SystemInstant, TickDuration, VescSeconds};

use super::FloatOutBoyPackageState;

mod driver;

/// Applies only to the tick in which the driver is opened.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum LedFramePhase {
    Latch,
    Draw,
}

use driver::FloatOutBoyInternalLedDriver;

const CONFIRMATION_COOLDOWN: TickDuration = TickDuration::saturating_from_millis(800);

fn cooldown_ready(cooldown: Option<SystemInstant>, now: SystemInstant) -> bool {
    cooldown.is_none_or(|timer| {
        now.checked_duration_since(timer)
            .is_some_and(|elapsed| elapsed > CONFIRMATION_COOLDOWN)
    })
}

fn expire_cooldown(cooldown: &mut Option<SystemInstant>, now: SystemInstant) {
    if cooldown_ready(*cooldown, now) {
        *cooldown = None;
    }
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
    confirmation_cooldown: Option<SystemInstant>,
    pending_update: PendingLedUpdate,
    // Unknown until the worker has completed the latest hardware request.
    operational: Option<bool>,
    driver_uses_b6: bool,
    replace_open: bool,
}

impl InternalLedSharedState {
    fn take_confirmation(&mut self, now: SystemInstant) -> Option<SystemInstant> {
        expire_cooldown(&mut self.confirmation_cooldown, now);
        self.pending_confirmation
            .take()
            .filter(|&timestamp| !cooldown_ready(Some(timestamp), now))
    }
}

impl InternalLedSharedState {
    pub(super) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(InternalLedSharedState {
            zeroed {
                driver_uses_b6: vescpkg_rs::pin_init::zeroed(),
                replace_open: vescpkg_rs::pin_init::zeroed(),
            },
            pending_confirmation: None,
            confirmation_cooldown: None,
            pending_update: PendingLedUpdate::None,
            operational: None,
        })
    }
}

#[cfg(test)]
#[derive(Clone, Copy)]
pub(in crate::package) enum LedCommand {
    None,
    UpdateConfig(FloatOutBoyLedsConfig),
    Replace {
        configuration: Option<(FloatOutBoyHardwareLedsConfig, FloatOutBoyLedsConfig)>,
    },
}

/// Snapshot taken under the state lock and rendered outside it by `FloatOutBoyAuxWorker`.
#[cfg(test)]
pub(in crate::package) struct InternalLedStepSnapshot {
    pub(in crate::package) command: LedCommand,
    pub(in crate::package) operational: Option<bool>,
    pub(in crate::package) confirmation: Option<SystemInstant>,
    pub(in crate::package) frame: Option<FloatOutBoyLedUpdate>,
}

#[cfg(test)]
impl InternalLedStepSnapshot {
    pub(in crate::package) fn needs_clock(&self) -> bool {
        self.frame.is_some()
    }

    pub(in crate::package) fn needs_publication(&self, outcome: &InternalLedStepOutcome) -> bool {
        // Publish retry requests directly instead of relying on callers clearing `operational`.
        outcome.retry_refresh || self.operational != Some(outcome.operational)
    }
}

/// Status and retry metadata published back after an unlocked LED step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct InternalLedStepOutcome {
    pub(in crate::package) confirmation: Option<SystemInstant>,
    pub(in crate::package) retry_refresh: bool,
    pub(in crate::package) operational: bool,
    pub(in crate::package) driver_uses_b6: bool,
}

/// Internal LED renderer, active config, and DMA driver stored inline
/// in `FloatOutBoyShared::aux_leds` (`OwnerCell<_, AuxLedsTag>`).
///
/// `FloatOutBoyAuxWorker` accesses this cell exclusively via its zero-sized
/// `OwnerPerm<AuxLedsTag>`, closes the driver on termination in `step`, and
/// `PackageStopDisposition::Drop` drops the inner `Ws2812Strip` via RAII,
/// releasing DMA storage and the peripheral lease on success or retaining both
/// safely if hardware stop fails.
#[derive(Debug)]
pub(in crate::package) struct FloatOutBoyInternalLedOwner {
    renderer: FloatOutBoyLedRenderer,
    config: FloatOutBoyLedsConfig,
    driver: FloatOutBoyInternalLedDriver,
    #[cfg(test)]
    pub(in crate::package) last_step_painted: bool,
    #[cfg(test)]
    dma_buffer: &'static vescpkg_rs::leds::DmaBuffer<{ crate::leds::MAX_INTERNAL_LED_DMA_PULSES }>,
}

#[cfg(test)]
fn new_test_dma_buffer()
-> &'static vescpkg_rs::leds::DmaBuffer<{ crate::leds::MAX_INTERNAL_LED_DMA_PULSES }> {
    std::boxed::Box::leak(std::boxed::Box::new(vescpkg_rs::leds::DmaBuffer::new()))
}

#[cfg(test)]
impl Default for FloatOutBoyInternalLedOwner {
    fn default() -> Self {
        Self {
            renderer: FloatOutBoyLedRenderer::default(),
            config: FloatOutBoyLedsConfig::default(),
            driver: FloatOutBoyInternalLedDriver::new(),
            last_step_painted: false,
            dma_buffer: new_test_dma_buffer(),
        }
    }
}

impl FloatOutBoyInternalLedOwner {
    pub(in crate::package) fn default_in_place()
    -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        #[cfg(not(test))]
        {
            vescpkg_rs::init_zeroed_in_place!(FloatOutBoyInternalLedOwner {
                zeroed {
                    renderer: FloatOutBoyLedRenderer::default_in_place(),
                    driver: FloatOutBoyInternalLedDriver::default_in_place(),
                },
                config: FloatOutBoyLedsConfig::default(),
            })
        }
        #[cfg(test)]
        {
            vescpkg_rs::init_zeroed_in_place!(FloatOutBoyInternalLedOwner {
                zeroed {
                    renderer: FloatOutBoyLedRenderer::default_in_place(),
                    last_step_painted: vescpkg_rs::pin_init::zeroed(),
                },
                config: FloatOutBoyLedsConfig::default(),
                driver: FloatOutBoyInternalLedDriver::new(),
                dma_buffer: new_test_dma_buffer(),
            })
        }
    }

    pub(in crate::package) fn is_operational(&self) -> bool {
        self.driver.is_operational()
    }

    pub(in crate::package) fn uses_b6(&self) -> bool {
        self.driver.uses_b6()
    }

    pub(in crate::package) fn close_driver(&mut self) -> bool {
        self.driver.close()
    }

    pub(in crate::package) fn config_mut(&mut self) -> &mut FloatOutBoyLedsConfig {
        &mut self.config
    }

    /// Open a replacement driver using the already-decoded `self.config` and `hardware`.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn open_with_hardware(
        &mut self,
        hardware: &FloatOutBoyHardwareLedsConfig,
        dma_buffer: Option<
            &vescpkg_rs::leds::DmaBuffer<{ crate::leds::MAX_INTERNAL_LED_DMA_PULSES }>,
        >,
    ) -> bool {
        if !self.driver.open_with_buffer(hardware, dma_buffer) {
            return false;
        }
        self.renderer.reset(hardware, &self.config, 0.0);
        true
    }

    /// Advance the renderer and paint the active driver in place.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn render_step(
        &mut self,
        confirmation: Option<SystemInstant>,
        phase: LedFramePhase,
        read: impl FnOnce() -> Option<(FloatOutBoyLedUpdate<LedRunState>, VescSeconds)>,
    ) {
        #[cfg(test)]
        {
            self.last_step_painted = false;
        }
        if let Some(active_strip) = self.driver.active_strip() {
            let renderer = &mut self.renderer;
            if let Some(timestamp) = confirmation {
                renderer.force_confirmation(timestamp.since_wrap().as_vesc_seconds());
            }
            if renderer.needs_frame(&self.config)
                && let Some((input, now)) = read()
            {
                renderer.update_active(&self.config, &input, now);
                // The initial off frame must latch before the first draw.
                if phase == LedFramePhase::Draw && active_strip.render(renderer) {
                    #[cfg(test)]
                    {
                        self.last_step_painted = true;
                    }
                }
            }
        }
    }

    pub(in crate::package) fn step_outcome(
        &self,
        confirmation: Option<SystemInstant>,
        retry_refresh: bool,
    ) -> InternalLedStepOutcome {
        InternalLedStepOutcome {
            confirmation,
            retry_refresh,
            operational: self.is_operational(),
            driver_uses_b6: self.uses_b6(),
        }
    }

    #[cfg(test)]
    fn configure_in_place(
        &mut self,
        hardware: &FloatOutBoyHardwareLedsConfig,
        config: &FloatOutBoyLedsConfig,
        dma_buffer: Option<
            &vescpkg_rs::leds::DmaBuffer<{ crate::leds::MAX_INTERNAL_LED_DMA_PULSES }>,
        >,
    ) {
        self.config = *config;
        let _ = self.open_with_hardware(hardware, dma_buffer);
    }

    #[cfg(test)]
    pub(in crate::package) fn needs_frame_for(&self, command: &LedCommand) -> bool {
        match command {
            LedCommand::Replace { configuration } => {
                configuration.as_ref().is_some_and(|(_, c)| c.on)
            }
            LedCommand::UpdateConfig(next) => {
                self.driver.is_operational() && self.renderer.needs_frame(next)
            }
            LedCommand::None => {
                self.driver.is_operational() && self.renderer.needs_frame(&self.config)
            }
        }
    }

    /// Apply a snapshot outside the package state lock and return status for publication.
    #[cfg(test)]
    pub(in crate::package) fn run_step(
        &mut self,
        snapshot: &InternalLedStepSnapshot,
        telemetry: FirmwareMotorTelemetry,
        current_time: f32,
    ) -> InternalLedStepOutcome {
        let dma_buffer = Some(self.dma_buffer);
        let (retry_refresh, just_opened) = match &snapshot.command {
            LedCommand::Replace { configuration } => {
                let closed = self.close_driver();
                let mut opened = false;
                if closed && let Some((hardware, config)) = configuration {
                    self.configure_in_place(hardware, config, dma_buffer);
                    opened = self.is_operational();
                }
                (!closed, opened)
            }
            LedCommand::UpdateConfig(config) => {
                self.config = *config;
                (false, false)
            }
            LedCommand::None => (false, false),
        };

        if retry_refresh {
            self.last_step_painted = false;
        } else {
            let input = snapshot.frame.map(|mut frame| {
                frame.distance = telemetry.signed_trip_distance().distance().as_meters();
                frame.battery_level = telemetry.battery_level().as_fraction();
                frame.moving = telemetry
                    .electrical_speed()
                    .rpm()
                    .as_revolutions_per_minute()
                    .abs()
                    > 10.0;
                frame
            });
            self.render_step(
                snapshot.confirmation,
                if just_opened {
                    LedFramePhase::Latch
                } else {
                    LedFramePhase::Draw
                },
                || {
                    input
                        .and_then(FloatOutBoyLedUpdate::active)
                        .map(|frame| (frame, VescSeconds::from_seconds(current_time)))
                },
            );
        }

        self.step_outcome(snapshot.confirmation, retry_refresh)
    }
}

impl FloatOutBoyPackageState {
    fn configured_for_b6(&self) -> bool {
        self.config.hardware_led_mode().uses_internal_leds()
            && self.config.hardware_led_pin() == crate::leds::FloatOutBoyLedPin::B6
    }

    pub(super) fn leds_reserve_ppm(&self) -> bool {
        // Keep the old pin reserved until the aux worker finishes closing it.
        self.configured_for_b6() || self.internal_leds.driver_uses_b6
    }

    pub(super) fn internal_leds_capable(&self) -> bool {
        if !self.config.hardware_led_mode().uses_internal_leds() {
            return false;
        }
        // The AppUI can query Info only once, before the first aux tick. Use
        // wiring viability until setup finishes, then honor actual open failures.
        if let Some(operational) = self.internal_leds.operational {
            return operational;
        }
        self.config.led_hardware().is_some_and(|hardware| {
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
        if cooldown_ready(self.internal_leds.confirmation_cooldown, system_time_ticks) {
            self.internal_leds.confirmation_cooldown = Some(system_time_ticks);
            self.internal_leds.pending_confirmation = Some(system_time_ticks);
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

    pub(in crate::package) fn prepare_aux_led_state(
        &mut self,
        now: SystemInstant,
    ) -> crate::package::threads::AuxLedState {
        if let Some(timestamp) = self.internal_leds.take_confirmation(now) {
            self.main_to_aux_confirm_seq = self.main_to_aux_confirm_seq.wrapping_add(1);
            self.main_to_aux_confirm_ticks = timestamp.as_ticks();
        }
        self.aux_led_state()
    }

    pub(super) fn aux_led_state(&mut self) -> crate::package::threads::AuxLedState {
        match core::mem::take(&mut self.internal_leds.pending_update) {
            PendingLedUpdate::Refresh => {
                // The active configuration has already passed the wire parser.
                // Aux owns the full decode and driver setup.
                self.internal_leds.replace_open =
                    self.config.hardware_led_mode().uses_internal_leds();
                self.internal_leds.driver_uses_b6 |= self.configured_for_b6();
                self.main_to_aux_replace_seq = self.main_to_aux_replace_seq.wrapping_add(1);
            }
            PendingLedUpdate::EffectsDirty => {
                self.main_to_aux_effects_seq = self.main_to_aux_effects_seq.wrapping_add(1);
            }
            PendingLedUpdate::None => {}
        }

        crate::package::threads::AuxLedState {
            replace_seq: self.main_to_aux_replace_seq,
            replace_open: self.internal_leds.replace_open,
            effects_seq: self.main_to_aux_effects_seq,
            confirmation_seq: self.main_to_aux_confirm_seq,
            confirmation_ticks: self.main_to_aux_confirm_ticks,
            motor_limits: self.motor_config.motor_current_limits,
            battery_limits: self.motor_config.battery_current_limits,
        }
    }

    pub(in crate::package) fn has_pending_main_to_aux_command(&self) -> bool {
        self.internal_leds.pending_update != PendingLedUpdate::None
            || self.internal_leds.pending_confirmation.is_some()
    }
}

#[cfg(test)]
mod tests;
