//! Only a new, deliberate hold while continuously parked can drop PA2.

#![forbid(unsafe_code)]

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

/// Classification of the current tick's telemetry for guarded shutdown.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShutdownEvidence {
    /// Fresh, idle Refloat telemetry qualifying for guarded shutdown.
    Parked,
    /// Fresh telemetry that does not qualify (riding, charging, pads, handtest, motion, or VESC fallback).
    Unsafe,
    /// No telemetry received this tick (missed poll, decode error, or disabled Refloat module).
    Missing,
}

/// Sample at intervals of at least 50 ms. Missing telemetry cancels the hold.
#[derive(Default)]
pub struct Shutdown {
    hold: ShutdownHold,
}

impl Shutdown {
    /// Require a released button followed by 31 qualifying samples.
    ///
    /// When `BENCH_OTA` is `true`, [`ShutdownEvidence::Missing`] is permitted to
    /// advance the hold counter so bench builds without Refloat can shut down
    /// cleanly. Production builds (`BENCH_OTA == false`) strictly require
    /// [`ShutdownEvidence::Parked`].
    pub fn update<const BENCH_OTA: bool>(
        &mut self,
        pressed: bool,
        evidence: ShutdownEvidence,
    ) -> bool {
        let qualifies = match evidence {
            ShutdownEvidence::Parked => true,
            ShutdownEvidence::Unsafe => false,
            ShutdownEvidence::Missing => BENCH_OTA,
        };
        self.sample_parked(pressed, qualifies)
    }

    /// Require a released button followed by 31 fresh parked samples.
    pub fn sample_parked(&mut self, pressed: bool, parked: bool) -> bool {
        match (self.hold, pressed, parked) {
            (_, false, _) => {
                self.hold = ShutdownHold::Armed { held_samples: 0 };
                false
            }
            (_, true, false) => {
                self.hold = ShutdownHold::Disarmed;
                false
            }
            (ShutdownHold::Disarmed, true, true) => false,
            (ShutdownHold::Armed { held_samples }, true, true) => {
                let next = held_samples + 1;
                if next >= SHUTDOWN_HOLD_SAMPLES {
                    true
                } else {
                    self.hold = ShutdownHold::Armed { held_samples: next };
                    false
                }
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
