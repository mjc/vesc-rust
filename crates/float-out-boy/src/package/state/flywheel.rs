use super::{FloatOutBoyBeeperAlert, FloatOutBoyRunState};
use super::{FloatOutBoyMode, FloatOutBoyPackageState, RestoreKind};
use crate::config::FloatOutBoyFlywheelConfig;
use vescpkg_rs::{Angle, Ratio, VescSeconds};

const FLYWHEEL_COMMAND_ARMED: u8 = 0x80;
const FLYWHEEL_COMMAND_MASK: u8 = 0x7f;
const FLYWHEEL_RECALIBRATE: u8 = 2;
const FLYWHEEL_RELAX_ROLL: u8 = 4;

#[derive(Debug, Default, Clone, Copy, PartialEq, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct FloatOutBoyFlywheelOffsets(Option<(Angle, Angle)>);

impl FloatOutBoyFlywheelOffsets {
    pub(in crate::package) const fn calibrated(pitch: Angle, roll: Angle) -> Self {
        Self(Some((pitch, roll)))
    }

    const fn is_calibrated(self) -> bool {
        self.0.is_some()
    }

    pub(in crate::package) fn apply(
        self,
        mode: FloatOutBoyMode,
        pitch: Angle,
        roll: Angle,
    ) -> (Angle, Angle) {
        if mode != FloatOutBoyMode::Flywheel {
            return (pitch, roll);
        }
        let Some((pitch_offset, roll_offset)) = self.0 else {
            return (pitch, roll);
        };

        let pitch = pitch_offset - pitch;
        let roll = roll - roll_offset;
        let roll = if roll < Angle::from_degrees(-200.0) {
            roll + Angle::from_degrees(360.0)
        } else if roll > Angle::from_degrees(200.0) {
            roll - Angle::from_degrees(360.0)
        } else {
            roll
        };
        (pitch, roll)
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct FloatOutBoyFlywheelRuntime {
    offsets: FloatOutBoyFlywheelOffsets,
    active: Option<FloatOutBoyFlywheelConfig>,
    abort: bool,
}

impl FloatOutBoyFlywheelRuntime {
    pub(super) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(FloatOutBoyFlywheelRuntime {
            zeroed {
                abort: vescpkg_rs::pin_init::zeroed(),
            },
            offsets: FloatOutBoyFlywheelOffsets::default(),
            active: None,
        })
    }

    pub(super) const fn offsets(self) -> FloatOutBoyFlywheelOffsets {
        self.offsets
    }

    pub(super) fn latch_abort(&mut self, abort: bool) {
        if abort && self.active.is_some() {
            self.abort = true;
        }
    }

    pub(super) const fn should_stop(self, footpad_pressed: bool) -> bool {
        footpad_pressed || (self.active.is_some() && self.abort)
    }

    pub(super) fn activate(&mut self, config: FloatOutBoyFlywheelConfig) {
        self.active = Some(config);
        self.abort = false;
    }

    fn deactivate(&mut self) {
        self.active = None;
        self.abort = false;
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum FloatOutBoyFlywheelRequest {
    Stop,
    Start {
        recalibrate: bool,
        config: FloatOutBoyFlywheelConfig,
    },
}

impl FloatOutBoyFlywheelRequest {
    pub(super) const fn konami_start() -> Self {
        Self::Start {
            recalibrate: true,
            config: FloatOutBoyFlywheelConfig {
                kp_raw: 0,
                kp2_raw: 0,
                duty_angle_raw: 0,
                duty_threshold_raw: 0,
                duty_speed_half_deg_s: 10,
                relaxed_roll: false,
            },
        }
    }

    fn from_payload(payload: &[u8]) -> Option<Self> {
        let [
            command,
            kp,
            kp2,
            duty_angle,
            duty_threshold,
            _allow_abort,
            optional @ ..,
        ] = payload
        else {
            return None;
        };
        if command & FLYWHEEL_COMMAND_ARMED == 0 {
            return None;
        }

        let command = command & FLYWHEEL_COMMAND_MASK;
        if command == 0 {
            return Some(Self::Stop);
        }

        let duty_speed_half_deg_s = optional
            .first()
            .copied()
            .filter(|speed| (2..100).contains(speed))
            .unwrap_or(10);
        Some(Self::Start {
            recalibrate: command == FLYWHEEL_RECALIBRATE,
            config: FloatOutBoyFlywheelConfig {
                kp_raw: *kp,
                kp2_raw: *kp2,
                duty_angle_raw: *duty_angle,
                duty_threshold_raw: *duty_threshold,
                duty_speed_half_deg_s,
                relaxed_roll: command & FLYWHEEL_RELAX_ROLL != 0,
            },
        })
    }
}

pub(in crate::package) fn is_armed_flywheel_payload(payload: &[u8]) -> bool {
    payload.len() >= 6
        && payload
            .first()
            .is_some_and(|b| b & FLYWHEEL_COMMAND_ARMED != 0)
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn prepare_flywheel_command(
        &mut self,
        payload: &[u8],
    ) -> super::ModeCommandOutcome {
        let Some(request) = FloatOutBoyFlywheelRequest::from_payload(payload) else {
            return super::ModeCommandOutcome::InvalidPayload;
        };
        match self.prepare_flywheel_request_at(request, None) {
            Some(kind) => super::ModeCommandOutcome::Restore(kind),
            None => super::ModeCommandOutcome::Applied,
        }
    }

    pub(super) fn prepare_flywheel_request_at(
        &mut self,
        request: FloatOutBoyFlywheelRequest,
        current_attitude: Option<(Angle, Angle)>,
    ) -> Option<RestoreKind> {
        let ride_state = self.all_data_payloads.ride_state();
        let request_allowed = match ride_state.mode() {
            FloatOutBoyMode::Normal => ride_state.run_state() == FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Flywheel => true,
            FloatOutBoyMode::Handtest => false,
        };
        if !request_allowed {
            return None;
        }
        let FloatOutBoyFlywheelRequest::Start {
            recalibrate,
            config,
        } = request
        else {
            return Some(self.stop_flywheel_command());
        };
        self.set_ride_mode(FloatOutBoyMode::Flywheel);
        if !self.flywheel.offsets.is_calibrated() || recalibrate {
            let (pitch, roll) = current_attitude.unwrap_or_else(|| {
                (
                    self.all_data_payloads.pitch(),
                    self.all_data_payloads.roll(),
                )
            });
            if pitch.abs() < Angle::from_degrees(70.0) {
                if self.flywheel.active.is_some() {
                    return Some(self.stop_flywheel_command());
                }
                let ride_state = self
                    .all_data_payloads
                    .ride_state()
                    .with_mode(FloatOutBoyMode::Normal)
                    .with_run_state(FloatOutBoyRunState::Ready)
                    .with_wheelslip(crate::protocol::FloatOutBoyWheelSlipState::None);
                self.all_data_payloads.set_ride_state(ride_state);
                return None;
            }
            self.flywheel.offsets = FloatOutBoyFlywheelOffsets::calibrated(pitch, roll);
            self.alert_beeper(FloatOutBoyBeeperAlert::Long(1));
        } else {
            self.alert_beeper(FloatOutBoyBeeperAlert::Short(3));
        }

        self.config.apply_flywheel_overrides(config);
        self.flywheel.activate(config);
        self.reconfigure_active_config();
        self.active_config_dirty = true;
        None
    }

    fn stop_flywheel_command(&mut self) -> RestoreKind {
        let ride_state = self
            .all_data_payloads
            .ride_state()
            .with_mode(FloatOutBoyMode::Normal)
            .with_run_state(FloatOutBoyRunState::Ready)
            .with_wheelslip(crate::protocol::FloatOutBoyWheelSlipState::None);
        self.all_data_payloads.set_ride_state(ride_state);
        self.prepare_flywheel_restore();
        self.active_config_dirty = true;
        RestoreKind::Flywheel
    }

    pub(super) fn prepare_flywheel_restore(&mut self) {
        self.force_beeper_on();
        self.flywheel.deactivate();
        self.refresh_runtime_balance_loop_config();
    }

    pub(super) fn runtime_duty_pushback_threshold(&self) -> Ratio {
        self.flywheel.active.map_or_else(
            || self.config.duty_pushback_threshold(),
            FloatOutBoyFlywheelConfig::duty_threshold,
        )
    }

    pub(super) fn runtime_duty_pushback_angle(&self) -> Angle {
        self.flywheel.active.map_or_else(
            || self.config.duty_pushback_angle(),
            FloatOutBoyFlywheelConfig::duty_angle,
        )
    }

    #[cfg(test)]
    pub(super) fn runtime_duty_pushback_step(&self) -> Angle {
        self.runtime_duty_pushback_step_elapsed(crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD)
    }

    pub(super) fn runtime_duty_pushback_step_elapsed(&self, elapsed: VescSeconds) -> Angle {
        let speed = self.flywheel.active.map_or_else(
            || self.config.duty_pushback_speed(),
            FloatOutBoyFlywheelConfig::duty_speed,
        );
        vesc_units::numeric::angle_step(speed, elapsed)
    }

    #[cfg(test)]
    pub(super) fn runtime_tiltback_return_step(&self) -> Angle {
        self.runtime_tiltback_return_step_elapsed(crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD)
    }

    pub(super) fn runtime_tiltback_return_step_elapsed(&self, elapsed: VescSeconds) -> Angle {
        let speed = self.flywheel.active.map_or_else(
            || self.config.tiltback_return_speed(),
            FloatOutBoyFlywheelConfig::duty_speed,
        );
        vesc_units::numeric::angle_step(speed, elapsed)
    }

    pub(super) fn refresh_runtime_balance_loop_config(&mut self) {
        let mut config = self.config.balance_loop_config();
        if let Some(flywheel) = self.flywheel.active {
            config.kp = flywheel.kp();
            config.kp2 = flywheel.kp2();
        }
        self.active_balance_loop_config = config;
        self.imu_sync_dirty |= super::IMU_SYNC_CFG_DIRTY;
    }

    pub(super) fn flywheel_attitude(
        &self,
        mode: FloatOutBoyMode,
        pitch: Angle,
        roll: Angle,
    ) -> (Angle, Angle) {
        self.flywheel.offsets.apply(mode, pitch, roll)
    }
}
