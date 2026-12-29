use super::{FloatOutBoyBeeperAlert, FloatOutBoyRunState};
use super::{FloatOutBoyMode, FloatOutBoyPackageState, PreparedConfigRestore};
use crate::config::FloatOutBoyFlywheelConfig;
use vescpkg_rs::{Angle, AngleCurrentGain, AngularVelocity, RateCurrentGain, Ratio, VescSeconds};

const FLYWHEEL_COMMAND_ARMED: u8 = 0x80;
const FLYWHEEL_COMMAND_MASK: u8 = 0x7f;
const FLYWHEEL_RECALIBRATE: u8 = 2;
const FLYWHEEL_RELAX_ROLL: u8 = 4;

#[derive(Debug, Clone, Copy, PartialEq)]
struct FlywheelRuntimeValues {
    kp: AngleCurrentGain,
    kp2: RateCurrentGain,
    duty_angle: Angle,
    duty_threshold: Ratio,
    duty_speed: AngularVelocity,
}

impl FlywheelRuntimeValues {
    fn from_command(config: FloatOutBoyFlywheelConfig) -> Self {
        Self {
            kp: config.kp(),
            kp2: config.kp2(),
            duty_angle: config.duty_angle(),
            duty_threshold: config.duty_threshold(),
            duty_speed: config.duty_speed(),
        }
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(in crate::package) enum FloatOutBoyFlywheelOffsets {
    #[default]
    Uncalibrated,
    Calibrated {
        pitch: Angle,
        roll: Angle,
    },
}

impl FloatOutBoyFlywheelOffsets {
    const fn calibrated(pitch: Angle, roll: Angle) -> Self {
        Self::Calibrated { pitch, roll }
    }

    const fn is_calibrated(self) -> bool {
        match self {
            Self::Uncalibrated => false,
            Self::Calibrated { .. } => true,
        }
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
        let Self::Calibrated {
            pitch: pitch_offset,
            roll: roll_offset,
        } = self
        else {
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
enum FloatOutBoyFlywheelPhase {
    #[default]
    Inactive,
    Active {
        runtime_values: FlywheelRuntimeValues,
        abort: FlywheelAbort,
    },
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum FlywheelAbort {
    #[default]
    Clear,
    Latched,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct FloatOutBoyFlywheelRuntime {
    offsets: FloatOutBoyFlywheelOffsets,
    phase: FloatOutBoyFlywheelPhase,
}

impl FloatOutBoyFlywheelRuntime {
    pub(super) const fn offsets(self) -> FloatOutBoyFlywheelOffsets {
        self.offsets
    }

    pub(super) fn latch_abort(&mut self, abort: bool) {
        if abort && let FloatOutBoyFlywheelPhase::Active { abort, .. } = &mut self.phase {
            *abort = FlywheelAbort::Latched;
        }
    }

    pub(super) const fn should_stop(self, footpad_pressed: bool) -> bool {
        footpad_pressed
            || match self.phase {
                FloatOutBoyFlywheelPhase::Inactive => false,
                FloatOutBoyFlywheelPhase::Active { abort, .. } => match abort {
                    FlywheelAbort::Clear => false,
                    FlywheelAbort::Latched => true,
                },
            }
    }

    const fn runtime_values(self) -> Option<FlywheelRuntimeValues> {
        match self.phase {
            FloatOutBoyFlywheelPhase::Inactive => None,
            FloatOutBoyFlywheelPhase::Active { runtime_values, .. } => Some(runtime_values),
        }
    }

    pub(super) fn activate(&mut self, config: FloatOutBoyFlywheelConfig) {
        self.phase = FloatOutBoyFlywheelPhase::Active {
            runtime_values: FlywheelRuntimeValues::from_command(config),
            abort: FlywheelAbort::Clear,
        };
    }

    fn deactivate(&mut self) {
        self.phase = FloatOutBoyFlywheelPhase::Inactive;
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

impl FloatOutBoyPackageState {
    pub(in crate::package) fn prepare_flywheel_command(
        &mut self,
        payload: &[u8],
    ) -> Option<PreparedConfigRestore> {
        let request = FloatOutBoyFlywheelRequest::from_payload(payload)?;
        self.prepare_flywheel_request(request)
    }

    pub(super) fn prepare_flywheel_request(
        &mut self,
        request: FloatOutBoyFlywheelRequest,
    ) -> Option<PreparedConfigRestore> {
        self.prepare_flywheel_request_at(request, None)
    }

    pub(super) fn prepare_flywheel_request_at(
        &mut self,
        request: FloatOutBoyFlywheelRequest,
        current_attitude: Option<(Angle, Angle)>,
    ) -> Option<PreparedConfigRestore> {
        if self.config_eeprom_operation_in_progress() {
            return None;
        }
        let ride_state = self.all_data_payloads.ride_state();
        let request_allowed = match ride_state.mode() {
            FloatOutBoyMode::Normal => ride_state.run_state() == FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Flywheel => true,
            FloatOutBoyMode::Handtest => false,
        };
        if !request_allowed {
            return Some(PreparedConfigRestore::AcceptedWithoutRead);
        }
        let FloatOutBoyFlywheelRequest::Start {
            recalibrate,
            config,
        } = request
        else {
            return self.stop_flywheel_command();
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
                if self.flywheel.runtime_values().is_some() {
                    return self.stop_flywheel_command();
                }
                let ride_state = self
                    .all_data_payloads
                    .ride_state()
                    .with_mode(FloatOutBoyMode::Normal)
                    .with_run_state(FloatOutBoyRunState::Ready)
                    .with_wheelslip(crate::protocol::FloatOutBoyWheelSlipState::None);
                self.all_data_payloads.set_ride_state(ride_state);
                return Some(PreparedConfigRestore::AcceptedWithoutRead);
            }
            self.flywheel.offsets = FloatOutBoyFlywheelOffsets::calibrated(pitch, roll);
            self.alert_beeper(FloatOutBoyBeeperAlert::Long(1));
        } else {
            self.alert_beeper(FloatOutBoyBeeperAlert::Short(3));
        }

        self.serialized_config
            .editor()
            .apply_flywheel_overrides(config);
        self.flywheel.activate(config);
        self.reconfigure_active_config();
        Some(PreparedConfigRestore::AcceptedWithoutRead)
    }

    fn stop_flywheel_command(&mut self) -> Option<PreparedConfigRestore> {
        let ride_state = self
            .all_data_payloads
            .ride_state()
            .with_mode(FloatOutBoyMode::Normal)
            .with_run_state(FloatOutBoyRunState::Ready)
            .with_wheelslip(crate::protocol::FloatOutBoyWheelSlipState::None);
        self.all_data_payloads.set_ride_state(ride_state);
        self.prepare_flywheel_restore();
        self.begin_config_eeprom_read()
            .map(PreparedConfigRestore::Read)
    }

    pub(super) fn prepare_flywheel_restore(&mut self) {
        self.force_beeper_on();
        self.flywheel.deactivate();
        self.refresh_runtime_balance_loop_config();
    }

    pub(super) fn runtime_duty_pushback_threshold(&self) -> Ratio {
        self.flywheel.runtime_values().map_or_else(
            || self.serialized_config.duty_pushback_threshold(),
            |values| values.duty_threshold,
        )
    }

    pub(super) fn runtime_duty_pushback_angle(&self) -> Angle {
        self.flywheel.runtime_values().map_or_else(
            || self.serialized_config.duty_pushback_angle(),
            |values| values.duty_angle,
        )
    }

    #[cfg(test)]
    pub(super) fn runtime_duty_pushback_step(&self) -> Angle {
        self.runtime_duty_pushback_step_elapsed(crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD)
    }

    pub(super) fn runtime_duty_pushback_step_elapsed(&self, elapsed: VescSeconds) -> Angle {
        let speed = self.flywheel.runtime_values().map_or_else(
            || self.serialized_config.duty_pushback_speed(),
            |values| values.duty_speed,
        );
        vescpkg_rs_units::numeric::angle_step(speed, elapsed)
    }

    #[cfg(test)]
    pub(super) fn runtime_tiltback_return_step(&self) -> Angle {
        self.runtime_tiltback_return_step_elapsed(crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD)
    }

    pub(super) fn runtime_tiltback_return_step_elapsed(&self, elapsed: VescSeconds) -> Angle {
        let speed = self.flywheel.runtime_values().map_or_else(
            || self.serialized_config.tiltback_return_speed(),
            |values| values.duty_speed,
        );
        vescpkg_rs_units::numeric::angle_step(speed, elapsed)
    }

    pub(super) fn refresh_runtime_balance_loop_config(&mut self) {
        let mut config = self.serialized_config.balance_loop_config();
        if let Some(flywheel) = self.flywheel.runtime_values() {
            config.kp = flywheel.kp;
            config.kp2 = flywheel.kp2;
        }
        self.active_balance_loop_config = config;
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
