use core::num::NonZeroU32;

use super::FloatOutBoyPackageState;
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState, FloatOutBoySetpointAdjustment};
use vescpkg_rs::{AudioChannel, Frequency, Ratio, SystemInstant, Voltage};
use vescpkg_rs::{
    HapticBeatDuration, HapticPlayback, HapticPulsePattern, HapticPulsePlayer, HapticStrengthCurve,
    haptic_strength_scale,
};

const TONE_LENGTH_TICKS: u32 = 1_000;
const TONE_LENGTH: HapticBeatDuration = match HapticBeatDuration::from_ticks(TONE_LENGTH_TICKS) {
    Some(duration) => duration,
    None => panic!("VESC haptic tone length must be nonzero"),
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum HapticFeedbackType {
    DutySpeed,
    DutyContinuous,
    ErrorTemperature,
    ErrorVoltage,
    ErrorFatal,
}

impl HapticFeedbackType {
    const fn beats(self) -> u32 {
        match self {
            Self::DutySpeed => 2,
            Self::DutyContinuous => 0,
            Self::ErrorTemperature => 6,
            Self::ErrorVoltage => 8,
            Self::ErrorFatal => 10,
        }
    }

    const fn pattern(self) -> HapticPulsePattern {
        match NonZeroU32::new(self.beats()) {
            Some(beats) => HapticPulsePattern::repeating(TONE_LENGTH, beats),
            None => HapticPulsePattern::Continuous,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct HapticFeedbackState {
    player: HapticPulsePlayer<HapticFeedbackType>,
}

impl Default for HapticFeedbackState {
    fn default() -> Self {
        Self {
            player: HapticPulsePlayer::new(),
        }
    }
}

impl HapticFeedbackState {
    pub(super) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(HapticFeedbackState {
            zeroed {},
            player: HapticPulsePlayer::new(),
        })
    }

    pub(super) fn update(
        &mut self,
        requested: Option<HapticFeedbackType>,
        now: SystemInstant,
        pattern_for: impl FnOnce(HapticFeedbackType) -> HapticPulsePattern,
    ) -> HapticPlayback<HapticFeedbackType> {
        self.player.update(requested, now, pattern_for)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct HapticAudioCommand {
    frequency: Frequency,
    voltage: Voltage,
}

impl HapticAudioCommand {
    pub(in crate::package) fn apply(self, audio: vescpkg_rs::FocAudio) {
        let _ = audio.play_tone(AudioChannel::FIRST, self.frequency, self.voltage);
    }
}

impl FloatOutBoyPackageState {
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn refresh_haptic_runtime_state(
        &mut self,
        now: SystemInstant,
    ) -> Option<HapticAudioCommand> {
        let requested = self.feedback_type();
        match self
            .haptic_feedback
            .update(requested, now, HapticFeedbackType::pattern)
        {
            HapticPlayback::Silent => None,
            HapticPlayback::Stop => {
                self.enqueue_tone_command(super::super::imu_callback::ImuToneCommand::stop());
                Some(HapticAudioCommand {
                    frequency: Frequency::from_hertz(1.0),
                    voltage: Voltage::ZERO,
                })
            }
            HapticPlayback::Play(kind) => {
                let config = self.config.haptic();
                let curve = HapticStrengthCurve::try_new(
                    config.min_strength(),
                    config.max_strength_speed(),
                    config.strength_curvature(),
                )
                .unwrap_or(HapticStrengthCurve::DEFAULT);
                let strength =
                    haptic_strength_scale(self.all_data_payloads.vehicle_speed().speed(), curve)
                        .as_ratio();
                let (frequency, voltage) = match kind {
                    HapticFeedbackType::DutySpeed | HapticFeedbackType::DutyContinuous => {
                        (config.duty_frequency(), config.duty_strength())
                    }
                    HapticFeedbackType::ErrorTemperature
                    | HapticFeedbackType::ErrorVoltage
                    | HapticFeedbackType::ErrorFatal => {
                        (config.error_frequency(), config.error_strength())
                    }
                };
                let foc_audio = voltage.is_positive().then(|| HapticAudioCommand {
                    frequency,
                    voltage: Voltage::from_volts(voltage.as_volts() * strength),
                });
                let vibrate_strength = config.vibrate_strength();
                if vibrate_strength.is_positive() {
                    self.enqueue_tone_command(
                        super::super::imu_callback::ImuToneCommand::play_tone(
                            config.vibrate_frequency(),
                            vibrate_strength * strength,
                        ),
                    );
                }
                foc_audio
            }
        }
    }

    fn feedback_type(&self) -> Option<HapticFeedbackType> {
        let ride = self.all_data_payloads.ride_state();
        if ride.run_state() != FloatOutBoyRunState::Running
            || ride.mode() == FloatOutBoyMode::Handtest
        {
            return None;
        }
        if self.alert_tracker.fatal_error() {
            return Some(HapticFeedbackType::ErrorFatal);
        }
        let config = self.config.haptic();
        match ride.setpoint_adjustment() {
            FloatOutBoySetpointAdjustment::PushbackDuty => {
                let duty_cycle = self.all_data_payloads.duty_cycle().magnitude();
                let duty_solid_threshold = Ratio::clamped(
                    self.runtime_duty_pushback_threshold().as_ratio()
                        + config.duty_solid_offset().as_ratio(),
                );
                Some(if duty_cycle > duty_solid_threshold {
                    HapticFeedbackType::DutyContinuous
                } else {
                    HapticFeedbackType::DutySpeed
                })
            }
            FloatOutBoySetpointAdjustment::PushbackSpeed => Some(HapticFeedbackType::DutySpeed),
            FloatOutBoySetpointAdjustment::PushbackTemperature => {
                Some(HapticFeedbackType::ErrorTemperature)
            }
            FloatOutBoySetpointAdjustment::PushbackLowVoltage
            | FloatOutBoySetpointAdjustment::PushbackHighVoltage
            | FloatOutBoySetpointAdjustment::PushbackError => {
                Some(HapticFeedbackType::ErrorVoltage)
            }
            FloatOutBoySetpointAdjustment::None
            | FloatOutBoySetpointAdjustment::Centering
            | FloatOutBoySetpointAdjustment::ReverseStop => {
                let threshold = config.current_threshold();
                if threshold.is_zero() {
                    return None;
                }
                let (motor, battery) = self.all_data_payloads.current_saturations(
                    self.motor_config.motor_current_limits,
                    self.motor_config.battery_current_limits,
                );
                (motor.max(battery) > threshold.as_ratio())
                    .then_some(HapticFeedbackType::DutyContinuous)
            }
        }
    }
}

#[cfg(test)]
mod tests;
