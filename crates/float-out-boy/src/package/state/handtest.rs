use super::FloatOutBoyPackageState;
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
use vescpkg_rs::{FirmwareEffects, SystemInstant};

impl FloatOutBoyPackageState {
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn handle_handtest_command(
        &mut self,
        on: bool,
        io: &FirmwareEffects,
        now: SystemInstant,
    ) {
        use FloatOutBoyMode::{Handtest, Normal};
        let ride = self.all_data_payloads.ride_state();
        match (ride.run_state(), ride.mode(), on) {
            (FloatOutBoyRunState::Ready, Normal, true) => {
                self.set_ride_mode(Handtest);
                self.control_config_mut().apply_handtest_safety_overrides();
            }
            (FloatOutBoyRunState::Ready, Handtest, false) => {
                self.restore_special_mode_exit(io, now);
            }
            _ => {}
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn set_ride_mode(&mut self, mode: FloatOutBoyMode) {
        // HANDTEST changes only `state.mode` in C at `third_party/float-out-boy/src/main.c:1430`;
        // preserve the rest of the packed Rust ride state while swapping mode.
        let ride_state = self.all_data_payloads.ride_state().with_mode(mode);
        self.all_data_payloads.set_ride_state(ride_state);
    }
}

#[cfg(test)]
mod tests;
