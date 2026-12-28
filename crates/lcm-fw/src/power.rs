//! Only a new, deliberate hold while continuously parked can drop PA2.
use lcm_core::{Source, Telemetry, refloat_state};

/// Sample at intervals of at least 50 ms. Missing telemetry cancels the hold.
#[derive(Default)]
pub struct Shutdown {
    // Zero disarms the hold. States 1..=31 count the next qualifying sample.
    state: u8,
}
impl Shutdown {
    /// Require a released button followed by 31 fresh parked samples.
    pub fn sample_parked(&mut self, pressed: bool, parked: bool) -> bool {
        if !pressed {
            self.state = 1;
        } else if !parked {
            self.state = 0;
        } else if self.state != 0 {
            if self.state >= 31 {
                return true;
            }
            self.state += 1;
        }
        false
    }

    /// Require a released button followed by 31 fresh parked samples.
    pub fn sample(&mut self, pressed: bool, t: Option<&Telemetry>) -> bool {
        let parked = t.is_some_and(|s| {
            s.source == Source::Refloat
                && matches!(s.motion, lcm_core::Motion::Parked { .. })
                && s.state.is_some_and(refloat_state::is_parked_shutdown_state)
                && s.pads == 0
                && !s.handtest
                && s.erpm.unsigned_abs() <= 10
                && s.input_centiamps.unsigned_abs() <= 100
        });
        self.sample_parked(pressed, parked)
    }
}

#[cfg(test)]
mod tests;
