use super::{FloatOutBoyBeeperAlert, FloatOutBoyRunState};
use super::{FloatOutBoyMode, FloatOutBoyPackageState, RestoreKind};
use crate::config::FloatOutBoyFlywheelConfig;
use vescpkg_rs::{Angle, Ratio, VescSeconds};

const FLYWHEEL_COMMAND_ARMED: u8 = 0x80;
const FLYWHEEL_COMMAND_MASK: u8 = 0x7f;
const FLYWHEEL_RECALIBRATE: u8 = 2;
const FLYWHEEL_RELAX_ROLL: u8 = 4;

#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct ControlAttitude {
    pub(in crate::package) pitch: Angle,
    pub(in crate::package) roll: Angle,
    pub(in crate::package) balance_pitch: Angle,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, vescpkg_rs::SeqlockField)]
pub(in crate::package) struct FloatOutBoyFlywheelOffsets(Option<(Angle, Angle)>);

impl FloatOutBoyFlywheelOffsets {
    pub(in crate::package) const fn calibrated(pitch: Angle, roll: Angle) -> Self {
        Self(Some((pitch, roll)))
    }

    pub(in crate::package) fn apply(self, pitch: Angle, roll: Angle) -> (Angle, Angle) {
        self.0.map_or((pitch, roll), |(pitch_offset, roll_offset)| {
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
        })
    }

    /// Flywheel uses calibrated pitch directly, so it can skip evaluating the filter.
    #[inline]
    pub(in crate::package) fn select_control_attitude(
        self,
        mode: FloatOutBoyMode,
        pitch: Angle,
        roll: Angle,
        balance_pitch: impl FnOnce() -> Angle,
    ) -> ControlAttitude {
        match mode {
            FloatOutBoyMode::Flywheel => {
                let (pitch, roll) = self.apply(pitch, roll);
                ControlAttitude {
                    pitch,
                    roll,
                    balance_pitch: pitch,
                }
            }
            FloatOutBoyMode::Normal | FloatOutBoyMode::Handtest => ControlAttitude {
                pitch,
                roll,
                balance_pitch: balance_pitch(),
            },
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct ActiveFlywheelSession {
    config: FloatOutBoyFlywheelConfig,
    abort: bool,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct FloatOutBoyFlywheelRuntime {
    offsets: FloatOutBoyFlywheelOffsets,
    active: Option<ActiveFlywheelSession>,
}

impl FloatOutBoyFlywheelRuntime {
    pub(super) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(FloatOutBoyFlywheelRuntime {
            zeroed {},
            offsets: FloatOutBoyFlywheelOffsets::default(),
            active: None,
        })
    }

    pub(super) const fn offsets(self) -> FloatOutBoyFlywheelOffsets {
        self.offsets
    }

    pub(super) fn latch_abort(&mut self, abort: bool) {
        if abort && let Some(active) = &mut self.active {
            active.abort = true;
        }
    }

    pub(super) fn should_stop(self, footpad_pressed: bool) -> bool {
        footpad_pressed || self.active.is_some_and(|active| active.abort)
    }

    pub(super) fn activate(
        &mut self,
        config: FloatOutBoyFlywheelConfig,
        (pitch, roll): (Angle, Angle),
    ) {
        self.offsets = FloatOutBoyFlywheelOffsets::calibrated(pitch, roll);
        self.active = Some(ActiveFlywheelSession {
            config,
            abort: false,
        });
    }

    fn deactivate(&mut self) {
        self.active = None;
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) enum FloatOutBoyFlywheelRequest {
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

    pub(in crate::package) fn from_payload(
        [command, kp, kp2, duty_angle, duty_threshold, _]: [u8; 6],
        duty_speed: Option<u8>,
    ) -> Option<Self> {
        if command & FLYWHEEL_COMMAND_ARMED == 0 {
            return None;
        }

        let command = command & FLYWHEEL_COMMAND_MASK;
        if command == 0 {
            return Some(Self::Stop);
        }

        let duty_speed_half_deg_s = duty_speed
            .filter(|speed| (2..100).contains(speed))
            .unwrap_or(10);
        Some(Self::Start {
            recalibrate: command == FLYWHEEL_RECALIBRATE,
            config: FloatOutBoyFlywheelConfig {
                kp_raw: kp,
                kp2_raw: kp2,
                duty_angle_raw: duty_angle,
                duty_threshold_raw: duty_threshold,
                duty_speed_half_deg_s,
                relaxed_roll: command & FLYWHEEL_RELAX_ROLL != 0,
            },
        })
    }
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn prepare_flywheel_request_at(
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
        let offsets = if let Some(saved) = self.flywheel.offsets.0
            && !recalibrate
        {
            self.beeper.alert(FloatOutBoyBeeperAlert::Short(3));
            saved
        } else {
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
                self.reset_flywheel_ride_state();
                return None;
            }
            self.beeper.alert(FloatOutBoyBeeperAlert::Long(1));
            (pitch, roll)
        };

        self.set_ride_mode(FloatOutBoyMode::Flywheel);
        self.config.apply_flywheel_overrides(config);
        self.flywheel.activate(config, offsets);
        self.reconfigure_active_config();
        None
    }

    fn stop_flywheel_command(&mut self) -> RestoreKind {
        self.reset_flywheel_ride_state();
        self.prepare_flywheel_restore();
        self.active_config_dirty = true;
        RestoreKind::Flywheel
    }

    fn reset_flywheel_ride_state(&mut self) {
        let ride_state = self
            .all_data_payloads
            .ride_state()
            .with_mode(FloatOutBoyMode::Normal)
            .with_run_state(FloatOutBoyRunState::Ready)
            .with_wheelslip(crate::protocol::FloatOutBoyWheelSlipState::None);
        self.all_data_payloads.set_ride_state(ride_state);
    }

    pub(super) fn prepare_flywheel_restore(&mut self) {
        self.beeper.on(true);
        self.flywheel.deactivate();
        self.imu_cfg_ver = vescpkg_rs::SeqlockVersion::UNINITIALIZED;
    }

    pub(super) fn runtime_duty_pushback_threshold(&self) -> Ratio {
        self.flywheel.active.map_or_else(
            || self.config.duty_pushback_threshold(),
            |active| active.config.duty_threshold(),
        )
    }

    pub(super) fn runtime_duty_pushback_angle(&self) -> Angle {
        self.flywheel.active.map_or_else(
            || self.config.duty_pushback_angle(),
            |active| active.config.duty_angle(),
        )
    }

    #[cfg(test)]
    pub(super) fn runtime_duty_pushback_step(&self) -> Angle {
        self.runtime_duty_pushback_step_elapsed(crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD)
    }

    pub(super) fn runtime_duty_pushback_step_elapsed(&self, elapsed: VescSeconds) -> Angle {
        let speed = self.flywheel.active.map_or_else(
            || self.config.duty_pushback_speed(),
            |active| active.config.duty_speed(),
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
            |active| active.config.duty_speed(),
        );
        vesc_units::numeric::angle_step(speed, elapsed)
    }

    pub(super) fn runtime_balance_loop_config(&self) -> crate::balance::LoopConfig {
        let mut config = self.config.balance_loop_config();
        if let Some(flywheel) = self.flywheel.active {
            config.kp = flywheel.config.kp();
            config.kp2 = flywheel.config.kp2();
        }
        config
    }
}
