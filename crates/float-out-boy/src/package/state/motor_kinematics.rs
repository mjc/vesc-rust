use vescpkg_rs::Frequency;
use vescpkg_rs::pin_init;

// The package schema caps loop frequency at 4 kHz; the 8 Hz source formula
// needs 221 samples there. One spare slot keeps the fixed storage bounded
// without importing the branch's full u8 address space into package state.
const MAX_WINDOW: usize = 222;
const ABS_ERPM_CUTOFF: Frequency = Frequency::from_hertz(10.0);
const ACCELERATION_CUTOFF: Frequency = Frequency::from_hertz(8.0);
const MOTOR_DATA_EMA_CUTOFF: Frequency = Frequency::from_hertz(1.0);

const MOTOR_KINEMATICS_CONFIG: vescpkg_rs::MotorKinematicsConfig =
    vescpkg_rs::MotorKinematicsConfig::new(ABS_ERPM_CUTOFF, ACCELERATION_CUTOFF);

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct MotorKinematicsTracker {
    pub(super) motion: vescpkg_rs::MotorKinematics<MAX_WINDOW>,
    pub(super) smoothing: f32,
}

#[cfg(target_arch = "arm")]
const _: [(); 916] = [(); core::mem::size_of::<MotorKinematicsTracker>()];

#[cfg(test)]
impl Default for MotorKinematicsTracker {
    fn default() -> Self {
        let mut tracker = Self {
            motion: vescpkg_rs::MotorKinematics::default(),
            smoothing: 0.0,
        };
        tracker.configure(crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE);
        tracker
    }
}

impl MotorKinematicsTracker {
    pub(super) fn default_in_place() -> impl pin_init::Init<Self, core::convert::Infallible> {
        pin_init::init_from_closure(|state| {
            let mut state = state.init(vescpkg_rs::init_in_place!(MotorKinematicsTracker {
                motion: vescpkg_rs::MotorKinematics::default_in_place(),
                smoothing: 0.0,
            }))?;
            state
                .as_mut()
                .get_mut()
                .configure(crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE);
            Ok(state)
        })
    }

    pub(super) fn configure(&mut self, sample_rate: vescpkg_rs::SampleRate) {
        MOTOR_KINEMATICS_CONFIG.configure(&mut self.motion, sample_rate);
        self.smoothing = vescpkg_rs::ema_alpha(MOTOR_DATA_EMA_CUTOFF, sample_rate);
    }
}

#[cfg(test)]
mod tests;
