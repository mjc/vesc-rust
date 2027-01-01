//! Float Out Boy package motor-output request, tone, and idle-brake state.
//!
//! This models the package-level mechanism in `vedderb/vesc_pkg` root
//! `src/motor_control.c`; the package retains ownership of its run-state mapping
//! and configured parking-brake/current values.

use core::num::{NonZeroU8, NonZeroU16};
use vescpkg_rs::{BrakeCurrent, DutyCycle, FirmwareMotorOutput, MotorCurrent, WireByte};
use vescpkg_rs::{
    Current, Frequency, Rpm, SampleRate, SignedRatio, SystemInstant, TickDuration, VescSeconds,
};

const CURRENT_OFF_DELAY: VescSeconds = VescSeconds::from_seconds(0.05);
const ERPM_MOVING_THRESHOLD: Rpm = Rpm::from_revolutions_per_minute(10.0);

/// Open byte value for package parking-brake policy.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, vescpkg_rs::SeqlockField)]
#[repr(transparent)]
pub struct ParkingBrakeMode(u8);

impl ParkingBrakeMode {
    /// Keep the parking brake active whenever motor control is idle.
    pub const ALWAYS: Self = Self(0);
    /// Activate the parking brake only outside the running state.
    pub const IDLE: Self = Self(1);
    /// Never activate the parking brake.
    pub const NEVER: Self = Self(2);

    const fn policy(self) -> Option<ParkingBrakePolicy> {
        match self.0 {
            0 => Some(ParkingBrakePolicy::Always),
            1 => Some(ParkingBrakePolicy::Idle),
            2 => Some(ParkingBrakePolicy::Never),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ParkingBrakePolicy {
    Always,
    Idle,
    Never,
}

impl From<u8> for ParkingBrakeMode {
    fn from(value: u8) -> Self {
        Self(value)
    }
}

impl From<ParkingBrakeMode> for u8 {
    fn from(value: ParkingBrakeMode) -> Self {
        value.0
    }
}

/// Validated finite motor current (neither `NaN` nor `±inf`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct FiniteCurrent(MotorCurrent);

impl FiniteCurrent {
    pub(in crate::package) const ZERO: Self = Self(MotorCurrent::ZERO);

    #[must_use]
    pub(in crate::package) const fn try_new(current: MotorCurrent) -> Option<Self> {
        if current.is_finite() {
            Some(Self(current))
        } else {
            None
        }
    }

    #[must_use]
    pub(in crate::package) const fn get(self) -> MotorCurrent {
        self.0
    }
}

fn emit_current(motor: FirmwareMotorOutput, current: FiniteCurrent) -> bool {
    motor.set_current(current.get()).is_ok()
}

/// Shared idle-brake and parking-brake state machine used by both the IMU loop
/// and the dead-IMU main-loop timeout fallback.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) struct IdleBrakeState {
    brake_timer_ticks: SystemInstant,
    parking_brake_active: bool,
}

impl IdleBrakeState {
    pub(in crate::package) fn default_in_place()
    -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(IdleBrakeState {
            zeroed {
                brake_timer_ticks: vescpkg_rs::pin_init::zeroed(),
                parking_brake_active: vescpkg_rs::pin_init::zeroed(),
            }
        })
    }

    pub(in crate::package) const fn sync_from_imu(
        &mut self,
        brake_timer_ticks: SystemInstant,
        parking_brake_active: bool,
    ) {
        self.brake_timer_ticks = brake_timer_ticks;
        self.parking_brake_active = parking_brake_active;
    }

    #[must_use]
    pub(in crate::package) const fn brake_timer_ticks(self) -> SystemInstant {
        self.brake_timer_ticks
    }

    #[must_use]
    pub(in crate::package) const fn parking_brake_active(self) -> bool {
        self.parking_brake_active
    }

    fn update_parking_brake(
        &mut self,
        balancing: bool,
        abs_erpm: Rpm,
        parking_brake_mode: ParkingBrakeMode,
    ) {
        match parking_brake_mode.policy() {
            Some(ParkingBrakePolicy::Always) => self.parking_brake_active = true,
            Some(ParkingBrakePolicy::Idle)
                if !balancing && abs_erpm < Rpm::from_revolutions_per_minute(50.0) =>
            {
                self.parking_brake_active = true;
            }
            Some(ParkingBrakePolicy::Never) => self.parking_brake_active = false,
            // Unknown policies preserve the existing latch while idle.
            Some(ParkingBrakePolicy::Idle) | None => {
                if balancing {
                    self.parking_brake_active = false;
                }
            }
        }
    }

    #[must_use]
    pub(in crate::package) fn apply(
        &mut self,
        motor: FirmwareMotorOutput,
        abs_erpm: Rpm,
        parking_brake_mode: ParkingBrakeMode,
        brake_current: BrakeCurrent,
        system_time_ticks: SystemInstant,
    ) -> bool {
        self.update_parking_brake(false, abs_erpm, parking_brake_mode);
        motor.reset_timeout();
        if abs_erpm > ERPM_MOVING_THRESHOLD {
            self.brake_timer_ticks = system_time_ticks;
        }
        if system_time_ticks.wrapping_duration_since(self.brake_timer_ticks)
            > TickDuration::saturating_from_secs(1)
        {
            emit_current(motor, FiniteCurrent::ZERO)
        } else if self.parking_brake_active && abs_erpm < Rpm::from_revolutions_per_minute(2000.0) {
            motor.set_duty_cycle(DutyCycle::new(SignedRatio::from_ratio_const(0.0)));
            true
        } else {
            motor.set_brake_current(brake_current).is_ok()
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum DriveSource {
    Remote,
    Balance,
}

/// Explicit motor output authority for one IMU control tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) enum MotorCommand {
    Disabled,
    IdleBrake(BrakeCurrent),
    Drive(DriveSource, MotorCurrent),
}

/// Allocation-free Float Out Boy motor-control state.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct MotorControl {
    disabled: bool,
    idle_brake: IdleBrakeState,
    tone: ToneState,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum ToneState {
    #[default]
    Silent,
    Continuous {
        wave: ToneWave,
    },
    Click {
        wave: ToneWave,
        transitions: NonZeroU8,
    },
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct ToneWave {
    half_period: NonZeroU16,
    remaining: NonZeroU16,
    high: bool,
    intensity: MotorCurrent,
}

impl ToneWave {
    fn advance(&mut self) -> bool {
        if let Some(remaining) = NonZeroU16::new(self.remaining.get().saturating_sub(1)) {
            self.remaining = remaining;
            return false;
        }
        self.remaining = self.half_period;
        self.high = !self.high;
        true
    }
}

impl ToneState {
    fn next_current(&mut self, base: MotorCurrent) -> Option<MotorCurrent> {
        let wave = match self {
            Self::Silent => return None,
            Self::Continuous { wave } | Self::Click { wave, .. } => wave,
        };
        let requested = base.current();
        let intensity = wave.intensity.current();
        let transitioned = wave.advance();
        let mut high = wave.high;
        if transitioned && let Self::Click { transitions, .. } = self {
            if let Some(next) = NonZeroU8::new(transitions.get().saturating_sub(1)) {
                *transitions = next;
            } else {
                // The final click sample always uses the low phase.
                *self = Self::Silent;
                high = false;
            }
        }
        Some(MotorCurrent::new(if high {
            requested + intensity
        } else {
            requested - intensity
        }))
    }
}

impl MotorControl {
    /// Return the tick timestamp of the last moving sample that refreshed the idle brake timer.
    #[must_use]
    pub const fn brake_timer_ticks(&self) -> SystemInstant {
        self.idle_brake.brake_timer_ticks()
    }

    /// Return whether the idle parking brake is currently latched active.
    #[must_use]
    pub const fn parking_brake_active(&self) -> bool {
        self.idle_brake.parking_brake_active()
    }

    /// Start or update current-modulated motor tone output.
    pub fn play_tone(
        &mut self,
        frequency: Frequency,
        intensity: MotorCurrent,
        sample_rate: SampleRate,
    ) {
        let hz = frequency.as_hertz();
        let rate = sample_rate.as_hertz();
        let half_period = rate / (hz * 2.0);
        if !hz.is_finite()
            || hz <= 0.0
            || !rate.is_finite()
            || rate <= 0.0
            || !intensity.is_finite()
            || !half_period.is_finite()
        {
            self.stop_tone();
            return;
        }
        // Refloat's integer divider clamps a sub-tick half-period to one tick.
        let ticks = u16::try_from(vesc_protocol::buffer::saturating_trunc_f32_to_u32(
            half_period,
        ))
        .unwrap_or(u16::MAX);
        let half_period = NonZeroU16::new(ticks).unwrap_or(NonZeroU16::MIN);
        let (remaining, high) = match self.tone {
            ToneState::Silent => (half_period, false),
            ToneState::Continuous { wave } | ToneState::Click { wave, .. } => (
                if wave.half_period == half_period {
                    wave.remaining
                } else {
                    half_period
                },
                wave.high,
            ),
        };
        self.tone = ToneState::Continuous {
            wave: ToneWave {
                half_period,
                remaining,
                high,
                intensity,
            },
        };
    }

    /// Stop current-modulated motor tone output.
    pub fn stop_tone(&mut self) {
        self.tone = ToneState::Silent;
    }

    /// Start the standard three-transition 350 Hz package click.
    #[expect(
        clippy::inline_always,
        reason = "keeps linked ARM package images compact"
    )]
    #[inline(always)]
    pub fn play_click(&mut self, current: WireByte, sample_rate: SampleRate) {
        if current.as_u8() != 0 {
            self.play_tone(
                Frequency::from_hertz(350.0),
                MotorCurrent::new(Current::from_amps(f32::from(current.as_u8()))),
                sample_rate,
            );
            if let ToneState::Continuous { wave } = self.tone {
                self.tone = ToneState::Click {
                    wave,
                    transitions: NonZeroU8::MIN.saturating_add(2),
                };
            }
        }
    }

    /// Apply one explicit motor-output command for a single IMU control tick.
    #[must_use]
    #[inline]
    pub(in crate::package) fn apply_command(
        &mut self,
        motor: FirmwareMotorOutput,
        command: MotorCommand,
        parking_brake_mode: ParkingBrakeMode,
        abs_erpm: Rpm,
        system_time_ticks: SystemInstant,
    ) -> bool {
        let was_disabled = core::mem::take(&mut self.disabled);
        let (balancing, final_current) = match command {
            MotorCommand::Disabled => {
                self.disabled = true;
                return !was_disabled && emit_current(motor, FiniteCurrent::ZERO);
            }
            MotorCommand::Drive(source, current) => (
                source == DriveSource::Balance,
                self.tone.next_current(current).unwrap_or(current),
            ),
            MotorCommand::IdleBrake(brake_current) => {
                let Some(tone_current) = self.tone.next_current(MotorCurrent::ZERO) else {
                    return self.idle_brake.apply(
                        motor,
                        abs_erpm,
                        parking_brake_mode,
                        brake_current,
                        system_time_ticks,
                    );
                };
                (false, tone_current)
            }
        };
        self.idle_brake
            .update_parking_brake(balancing, abs_erpm, parking_brake_mode);
        motor.reset_timeout();
        if let Some(current) = FiniteCurrent::try_new(final_current) {
            motor.set_current_off_delay(CURRENT_OFF_DELAY).is_ok() && emit_current(motor, current)
        } else {
            let _ = emit_current(motor, FiniteCurrent::ZERO);
            false
        }
    }
}

#[cfg(test)]
mod tests;
