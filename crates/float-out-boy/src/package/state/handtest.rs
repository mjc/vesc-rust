use super::{FloatOutBoyPackageState, PreparedConfigRestore};
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};

impl FloatOutBoyPackageState {
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn prepare_handtest_command(
        &mut self,
        payload: &[u8],
    ) -> Option<PreparedConfigRestore> {
        // QML sends `[101, COMMAND_HANDTEST, on]` from `ui.qml.in:764-768`;
        // Float Out Boy C dispatches it at `third_party/float-out-boy/src/main.c:2226-2228`
        // and applies READY/NORMAL/HANDTEST gates at `third_party/float-out-boy/src/main.c:1421-1430`.
        let on = *payload.first()? != 0;
        if self.config_eeprom_operation_in_progress() {
            return None;
        }
        let ride = self.all_data_payloads.ride_state();
        if ride.run_state() != FloatOutBoyRunState::Ready
            || ride.mode() == FloatOutBoyMode::Flywheel
        {
            return Some(PreparedConfigRestore::AcceptedWithoutRead);
        }
        if on {
            self.set_ride_mode(FloatOutBoyMode::Handtest);
            self.serialized_config
                .editor()
                .apply_handtest_safety_overrides();
            self.refresh_runtime_balance_loop_config();
            Some(PreparedConfigRestore::AcceptedWithoutRead)
        } else {
            self.set_ride_mode(FloatOutBoyMode::Normal);
            self.begin_config_eeprom_read()
                .map(PreparedConfigRestore::Read)
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn set_ride_mode(&mut self, mode: FloatOutBoyMode) {
        // HANDTEST changes only `state.mode` in C at `third_party/float-out-boy/src/main.c:1430`;
        // preserve the rest of the packed Rust ride state while swapping mode.
        let ride_state = self.all_data_payloads.ride_state().with_mode(mode);
        self.all_data_payloads.set_ride_state(ride_state);
    }

    pub(in crate::package) fn commit_handtest_restore(
        &mut self,
        config: &crate::config::FloatOutBoyConfigImage,
        outcome: super::FloatOutBoyConfigLoadOutcome,
        now: vescpkg_rs::SystemInstant,
    ) -> bool {
        let ride_state = self.all_data_payloads.ride_state();
        if ride_state.run_state() != FloatOutBoyRunState::Ready
            || ride_state.mode() != FloatOutBoyMode::Normal
        {
            return false;
        }
        self.begin_restore_persisted_config(config, outcome, now);
        true
    }
}

#[cfg(test)]
mod tests;
