use vescpkg_rs::Frequency;

// The 8 Hz formula needs 221 samples at 4 kHz. Main starts at 500 Hz,
// but subsequently uses an observed rate that is independent of the IMU
// configuration; there is no enforced upper bound on that observation.
// Preserve the existing capacity until a tighter bound is established.
const MAX_WINDOW: usize = 222;
const ABS_ERPM_CUTOFF: Frequency = Frequency::from_hertz(10.0);
const ACCELERATION_CUTOFF: Frequency = Frequency::from_hertz(8.0);
const MOTOR_DATA_EMA_CUTOFF: Frequency = Frequency::from_hertz(1.0);

const MOTOR_KINEMATICS_CONFIG: vescpkg_rs::MotorKinematicsConfig =
    vescpkg_rs::MotorKinematicsConfig::new(ABS_ERPM_CUTOFF, ACCELERATION_CUTOFF);

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct MotorKinematicsTracker {
    pub(super) motion: vescpkg_rs::MotorKinematics<MAX_WINDOW>,
    pub(super) smoothing: f32,
}

#[cfg(target_arch = "arm")]
const _: [(); 916] = [(); core::mem::size_of::<MotorKinematicsTracker>()];

impl MotorKinematicsTracker {
    pub(super) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(MotorKinematicsTracker {
            zeroed {
                motion: vescpkg_rs::MotorKinematics::default_in_place(),
                smoothing: vescpkg_rs::pin_init::zeroed(),
            }
        })
    }

    pub(super) fn configure(&mut self, sample_rate: vescpkg_rs::SampleRate) {
        MOTOR_KINEMATICS_CONFIG.configure(&mut self.motion, sample_rate);
        self.smoothing = vesc_units::numeric::ema_alpha(MOTOR_DATA_EMA_CUTOFF, sample_rate);
    }
}

#[cfg(test)]
mod tests;
