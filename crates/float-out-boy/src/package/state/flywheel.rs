use super::{FloatOutBoyBeeperAlert, FloatOutBoyRunState};
use super::{FloatOutBoyMode, FloatOutBoyPackageState};
use crate::config::FloatOutBoyFlywheelConfig;
use vescpkg_rs::Angle;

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

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct FloatOutBoyFlywheelRuntime {
    offsets: FloatOutBoyFlywheelOffsets,
    abort: bool,
}

impl FloatOutBoyFlywheelRuntime {
    pub(super) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(FloatOutBoyFlywheelRuntime {
            zeroed {},
            offsets: FloatOutBoyFlywheelOffsets::default(),
            abort: false,
        })
    }

    pub(super) const fn offsets(self) -> FloatOutBoyFlywheelOffsets {
        self.offsets
    }

    pub(super) fn latch_abort(&mut self) {
        self.abort = true;
    }

    pub(super) fn should_stop(self, footpad_pressed: bool) -> bool {
        footpad_pressed || self.abort
    }

    pub(super) fn activate(&mut self, (pitch, roll): (Angle, Angle)) {
        self.offsets = FloatOutBoyFlywheelOffsets::calibrated(pitch, roll);
        self.abort = false;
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

/// Proof that flywheel was deactivated and must restore persisted settings
/// before exposing `Normal` mode.
#[derive(Debug, PartialEq, Eq)]
#[must_use = "flywheel exit must restore persisted config before exposing Normal mode"]
pub(in crate::package) struct FlywheelExit(());

impl FloatOutBoyPackageState {
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn handle_flywheel_request(
        &mut self,
        request: FloatOutBoyFlywheelRequest,
        io: &vescpkg_rs::FirmwareEffects,
        now: vescpkg_rs::SystemInstant,
    ) {
        use FloatOutBoyFlywheelRequest::{Start, Stop};
        use FloatOutBoyMode::{Flywheel, Normal};

        let ride = self.all_data_payloads.ride_state();
        let can_start = ride.mode() == Flywheel
            || (ride.mode() == Normal && ride.run_state() == FloatOutBoyRunState::Ready);
        let (recalibrate, config) = match request {
            Stop if ride.mode() == Flywheel => return self.stop_flywheel_command(io, now),
            Start {
                recalibrate,
                config,
            } if can_start => (recalibrate, config),
            _ => return,
        };
        let offsets = if let Some(saved) = self.flywheel.offsets.0
            && !recalibrate
        {
            self.beeper.alert(FloatOutBoyBeeperAlert::Short(3));
            saved
        } else {
            let pitch = self.all_data_payloads.pitch();
            let roll = self.all_data_payloads.roll();
            if pitch.abs() < Angle::from_degrees(70.0) {
                if ride.mode() == Flywheel {
                    self.stop_flywheel_command(io, now);
                }
                return;
            }
            self.beeper.alert(FloatOutBoyBeeperAlert::Long(1));
            (pitch, roll)
        };

        self.enter_flywheel(config, offsets);
    }

    pub(super) fn start_flywheel_from_konami(&mut self, (pitch, roll): (Angle, Angle)) {
        let config = FloatOutBoyFlywheelConfig {
            kp_raw: 0,
            kp2_raw: 0,
            duty_angle_raw: 0,
            duty_threshold_raw: 0,
            duty_speed_half_deg_s: 10,
            relaxed_roll: false,
        };
        self.beeper.alert(FloatOutBoyBeeperAlert::Long(1));
        self.enter_flywheel(config, (pitch, roll));
    }

    fn enter_flywheel(&mut self, config: FloatOutBoyFlywheelConfig, offsets: (Angle, Angle)) {
        self.set_ride_mode(FloatOutBoyMode::Flywheel);
        self.config.apply_flywheel_overrides(config);
        self.flywheel.activate(offsets);
        self.reconfigure_active_config();
    }

    pub(super) fn begin_flywheel_exit(&mut self) -> FlywheelExit {
        self.beeper.on(true);
        self.flywheel.abort = false;
        self.invalidate_imu_config();
        FlywheelExit(())
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn complete_flywheel_exit(
        &mut self,
        _exit: FlywheelExit,
        io: &vescpkg_rs::FirmwareEffects,
        now: vescpkg_rs::SystemInstant,
    ) {
        self.restore_special_mode_exit(io, now);
    }

    fn stop_flywheel_command(
        &mut self,
        io: &vescpkg_rs::FirmwareEffects,
        now: vescpkg_rs::SystemInstant,
    ) {
        let ride = self
            .all_data_payloads
            .ride_state()
            .with_run_state(FloatOutBoyRunState::Ready)
            .with_wheelslip(crate::protocol::FloatOutBoyWheelSlipState::None);
        self.all_data_payloads.set_ride_state(ride);
        // Main drains commands before it reads the last callback. Seed board
        // coordinates now and reject any frame from the old balance epoch.
        let attitude = io.firmware().imu().rpy();
        self.all_data_payloads.pitch = attitude.pitch();
        self.all_data_payloads.roll = attitude.roll();
        self.all_data_payloads.balance_pitch = attitude.pitch();
        self.reset_balance_loop();
        let exit = self.begin_flywheel_exit();
        self.complete_flywheel_exit(exit, io, now);
    }

    #[cfg(test)]
    pub(super) fn runtime_duty_pushback_step(&self) -> Angle {
        vesc_units::numeric::angle_step(
            self.config.duty_pushback_speed(),
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
        )
    }

    #[cfg(test)]
    pub(super) fn runtime_tiltback_return_step(&self) -> Angle {
        vesc_units::numeric::angle_step(
            self.config.tiltback_return_speed(),
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
        )
    }
}
