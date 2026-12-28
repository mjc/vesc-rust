//! Only a new, deliberate hold while continuously parked can drop PA2.
use lcm_core::Telemetry;

/// Number of consecutive fresh parked samples required after button release.
const SHUTDOWN_HOLD_SAMPLES: u8 = 31;

/// Armed/disarmed state of the guarded shutdown hold counter.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum ShutdownHold {
    /// Hold canceled or not yet armed by observing a released button.
    #[default]
    Disarmed,
    /// Released button observed; counting consecutive parked-and-pressed samples.
    Armed { held_samples: u8 },
}

/// Sample at intervals of at least 50 ms. Missing telemetry cancels the hold.
#[derive(Default)]
pub struct Shutdown {
    hold: ShutdownHold,
}

impl Shutdown {
    /// Require a released button followed by 31 fresh parked samples.
    pub fn sample_parked(&mut self, pressed: bool, parked: bool) -> bool {
        if !pressed {
            self.hold = ShutdownHold::Armed { held_samples: 0 };
            return false;
        }
        if !parked {
            self.hold = ShutdownHold::Disarmed;
            return false;
        }
        match self.hold {
            ShutdownHold::Disarmed => false,
            ShutdownHold::Armed { held_samples } => {
                let next = held_samples + 1;
                if next >= SHUTDOWN_HOLD_SAMPLES {
                    return true;
                }
                self.hold = ShutdownHold::Armed { held_samples: next };
                false
            }
        }
    }

    /// Require a released button followed by 31 fresh parked samples.
    pub fn sample(&mut self, pressed: bool, t: Option<&Telemetry>) -> bool {
        self.sample_parked(
            pressed,
            t.is_some_and(Telemetry::is_safe_parked_for_shutdown),
        )
    }
}

#[cfg(test)]
mod tests;
