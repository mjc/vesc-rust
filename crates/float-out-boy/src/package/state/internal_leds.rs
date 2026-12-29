use crate::leds::{
    FloatOutBoyHardwareLedsConfig, FloatOutBoyLedRenderer, FloatOutBoyLedTravelDirection,
    FloatOutBoyLedUpdate, FloatOutBoyLedsConfig,
};
use vescpkg_rs::{MotorTelemetry, SystemInstant, TickDuration};

use super::FloatOutBoyPackageState;

mod driver;
#[cfg(not(target_arch = "arm"))]
mod hardware;

use driver::FloatOutBoyInternalLedDriver;

const CONFIRMATION_COOLDOWN: TickDuration = TickDuration::saturating_from_millis(800);

#[cfg(not(target_arch = "arm"))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct InlineAllocation<T>(T);

#[cfg(not(target_arch = "arm"))]
impl<T> core::ops::Deref for InlineAllocation<T> {
    type Target = T;

    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

#[cfg(not(target_arch = "arm"))]
impl<T> core::ops::DerefMut for InlineAllocation<T> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}

#[cfg(target_arch = "arm")]
type RuntimeAllocation = vescpkg_rs::FallibleBox<FloatOutBoyInternalLedRuntime>;
#[cfg(not(target_arch = "arm"))]
type RuntimeAllocation = InlineAllocation<FloatOutBoyInternalLedRuntime>;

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

#[derive(Debug, PartialEq)]
#[cfg_attr(not(target_arch = "arm"), derive(Clone, Copy))]
struct FloatOutBoyInternalLedRuntime {
    renderer: FloatOutBoyLedRenderer,
    config: FloatOutBoyLedsConfig,
    driver: FloatOutBoyInternalLedDriver,
}

impl FloatOutBoyInternalLedRuntime {
    fn apply_confirmation(&mut self, timestamp: SystemInstant) {
        self.renderer
            .force_confirmation(timestamp.since_wrap().as_vesc_seconds().as_seconds());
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
    confirmation_cooldown: ConfirmationCooldown,
    pending_update: PendingLedUpdate,
    setup_complete: bool,
    operational: bool,
    driver_uses_b6: bool,
}

#[derive(Clone, Copy)]
enum LedCommand {
    None,
    UpdateConfig(FloatOutBoyLedsConfig),
    Replace {
        configuration: Option<(FloatOutBoyHardwareLedsConfig, FloatOutBoyLedsConfig)>,
    },
}

/// Snapshot taken under the state lock and rendered outside it by `FloatOutBoyAuxWorker`.
pub(in crate::package) struct InternalLedStepSnapshot {
    command: LedCommand,
    confirmation: Option<SystemInstant>,
    ride_state: crate::protocol::FloatOutBoyRideState,
    footpad: crate::protocol::FloatOutBoyFootpadState,
    pitch: vescpkg_rs::Angle,
    duty_cycle: f32,
    motor_saturation: f32,
    battery_saturation: f32,
}

/// Status and retry metadata published back after an unlocked LED step.
#[derive(Clone, Copy)]
pub(in crate::package) struct InternalLedStepOutcome {
    retry_confirmation: Option<SystemInstant>,
    retry_refresh: bool,
    operational: bool,
    driver_uses_b6: bool,
}

/// Worker-owned internal LED renderer and DMA driver.
///
/// On ARM, `FloatOutBoyAuxWorker` holds this owner for its lifetime so
/// `WorkerThread` teardown drops the inner `Ws2812Strip` via RAII, releasing
/// DMA storage and the peripheral lease on success or retaining both safely if
/// hardware stop fails.
#[derive(Debug, Default)]
#[cfg_attr(test, derive(PartialEq))]
pub(in crate::package) struct FloatOutBoyInternalLedOwner {
    runtime: Option<RuntimeAllocation>,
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

    fn apply_confirmation(&mut self, timestamp: SystemInstant) {
        if let Some(runtime) = self.runtime.as_deref_mut() {
            runtime.apply_confirmation(timestamp);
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
        let mut retry_refresh = false;
        let mut retry_confirmation = None;
        match snapshot.command {
            LedCommand::Replace { configuration } => {
                if self.runtime.as_deref_mut().is_none_or(teardown) {
                    self.runtime = None;
                    if let Some((hardware, config)) = configuration {
                        self.runtime = configure_runtime(hardware, config);
                    }
                    if let Some(timestamp) = snapshot.confirmation {
                        self.apply_confirmation(timestamp);
                    }
                } else {
                    retry_refresh = true;
                    retry_confirmation = snapshot.confirmation;
                }
            }
            LedCommand::UpdateConfig(config) => {
                if let Some(runtime) = self.runtime.as_deref_mut() {
                    runtime.config = config;
                }
                if let Some(timestamp) = snapshot.confirmation {
                    self.apply_confirmation(timestamp);
                }
            }
            LedCommand::None => {
                if let Some(timestamp) = snapshot.confirmation {
                    self.apply_confirmation(timestamp);
                }
            }
        }

        if !retry_refresh && let Some(runtime) = self.runtime.as_deref_mut() {
            let ride_state = snapshot.ride_state;
            let frame = FloatOutBoyLedUpdate {
                run_state: ride_state.run_state(),
                mode: ride_state.mode(),
                travel_direction: if ride_state.darkride().is_active() {
                    FloatOutBoyLedTravelDirection::Reversed
                } else {
                    FloatOutBoyLedTravelDirection::Normal
                },
                footpad: snapshot.footpad,
                pitch_degrees: crate::protocol::degrees(snapshot.pitch),
                distance: telemetry.signed_trip_distance().distance().as_meters(),
                battery_level: telemetry.battery_level().as_fraction(),
                duty_cycle: snapshot.duty_cycle,
                motor_current_saturation: snapshot.motor_saturation,
                battery_current_saturation: snapshot.battery_saturation,
                moving: telemetry
                    .electrical_speed()
                    .rpm()
                    .as_revolutions_per_minute()
                    .abs()
                    > 10.0,
            };
            if runtime
                .renderer
                .update_ref(&runtime.config, &frame, current_time)
                && runtime.driver.render(&runtime.renderer)
            {
                paint(&runtime.renderer);
            }
        }

        InternalLedStepOutcome {
            retry_confirmation,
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
    pub(crate) fn close_with(
        &mut self,
        teardown: impl FnOnce(crate::leds::FloatOutBoyLedPin) -> bool,
    ) -> bool {
        let closed = self
            .runtime
            .as_deref_mut()
            .is_none_or(|runtime| runtime.driver.destroy(teardown));
        if closed {
            self.runtime = None;
        }
        closed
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
    pub(crate) fn renderer_for_test(&self) -> Option<FloatOutBoyLedRenderer> {
        self.runtime.as_deref().map(|runtime| runtime.renderer)
    }

    #[cfg(test)]
    pub(crate) fn confirmation_start_for_test(&self) -> Option<f32> {
        self.runtime
            .as_deref()
            .map(|runtime| runtime.renderer.confirmation_start)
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
        if self.internal_leds.setup_complete {
            return self.internal_leds.operational;
        }
        self.serialized_config
            .led_configs()
            .is_some_and(|(hardware, _)| {
                FloatOutBoyInternalLedDriver::required_pulse_count(hardware).is_some()
            })
    }

    pub(super) fn request_internal_led_refresh(&mut self) {
        self.internal_leds.setup_complete = false;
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

    pub(in crate::package) fn take_internal_led_step(
        &mut self,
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
                // Reserve B6 while the refresh snapshot is in flight in case config
                // switches away before `finish_internal_led_step` publishes status.
                self.internal_leds.driver_uses_b6 |= self.configured_for_b6();
                LedCommand::Replace {
                    configuration: self.effective_led_config(),
                }
            }
            PendingLedUpdate::EffectsDirty => match self.effective_led_config() {
                Some((_, config)) => LedCommand::UpdateConfig(config),
                None => LedCommand::None,
            },
            PendingLedUpdate::None => LedCommand::None,
        };
        let (motor_saturation, battery_saturation) = self.current_saturations();
        InternalLedStepSnapshot {
            command,
            confirmation,
            ride_state: self.all_data_payloads.ride_state(),
            footpad: self.all_data_payloads.footpad().state(),
            pitch: self.all_data_payloads.pitch(),
            duty_cycle: self.all_data_payloads.duty_cycle().ratio().as_ratio(),
            motor_saturation,
            battery_saturation,
        }
    }

    pub(in crate::package) fn finish_internal_led_step(&mut self, outcome: InternalLedStepOutcome) {
        self.internal_leds.operational = outcome.operational;
        self.internal_leds.driver_uses_b6 = outcome.driver_uses_b6;
        if outcome.retry_refresh {
            self.internal_leds.pending_update = PendingLedUpdate::Refresh;
            self.internal_leds.setup_complete = false;
            if self.internal_leds.pending_confirmation.is_none() {
                self.internal_leds.pending_confirmation = outcome.retry_confirmation;
            }
        } else if self.internal_leds.pending_update != PendingLedUpdate::Refresh {
            self.internal_leds.setup_complete = true;
        }
    }

    #[cfg(test)]
    pub(crate) fn internal_leds_operational(&self) -> bool {
        self.internal_leds.operational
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
            .map(|timestamp| timestamp.since_wrap().as_vesc_seconds().as_seconds())
    }
}

#[cfg(test)]
mod tests;

#[cfg_attr(target_arch = "arm", inline(never))]
fn configure_runtime(
    hardware: FloatOutBoyHardwareLedsConfig,
    config: FloatOutBoyLedsConfig,
) -> Option<RuntimeAllocation> {
    if !hardware.mode.uses_internal_leds() {
        return None;
    }
    let runtime = FloatOutBoyInternalLedRuntime {
        renderer: FloatOutBoyLedRenderer::new(hardware, config, 0.0),
        config,
        driver: FloatOutBoyInternalLedDriver::new(hardware),
    };
    #[cfg(target_arch = "arm")]
    let Ok(mut runtime) = vescpkg_rs::FallibleBox::try_new(runtime) else {
        return None;
    };
    #[cfg(not(target_arch = "arm"))]
    let mut runtime = InlineAllocation(runtime);
    if !runtime.driver.open() {
        return None;
    }
    Some(runtime)
}
