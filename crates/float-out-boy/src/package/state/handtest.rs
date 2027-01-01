use super::{FloatOutBoyPackageState, RestoreKind};
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};

pub(super) struct HandtestRestoreTarget<'a>(&'a mut FloatOutBoyPackageState);

impl FloatOutBoyPackageState {
    pub(super) fn checked_handtest_restore_target(&mut self) -> Option<HandtestRestoreTarget<'_>> {
        let ride = self.all_data_payloads.ride_state();
        if ride.run_state() == FloatOutBoyRunState::Ready && ride.mode() == FloatOutBoyMode::Normal
        {
            Some(HandtestRestoreTarget(self))
        } else {
            None
        }
    }
}

impl HandtestRestoreTarget<'_> {
    pub(super) fn commit(
        self,
        config: &crate::config::FloatOutBoyConfig,
        outcome: super::FloatOutBoyConfigLoadOutcome,
        now: vescpkg_rs::SystemInstant,
    ) {
        self.0.begin_restore_persisted_config(config, outcome, now);
    }
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn prepare_handtest_command(&mut self, on: bool) -> Option<RestoreKind> {
        // QML sends `[101, COMMAND_HANDTEST, on]` from `ui.qml.in:764-768`;
        // Float Out Boy C dispatches it at `third_party/float-out-boy/src/main.c:2226-2228`
        // and applies READY/NORMAL/HANDTEST gates at `third_party/float-out-boy/src/main.c:1421-1430`.
        let ride = self.all_data_payloads.ride_state();
        if ride.run_state() != FloatOutBoyRunState::Ready
            || ride.mode() == FloatOutBoyMode::Flywheel
        {
            return None;
        }
        if on {
            self.set_ride_mode(FloatOutBoyMode::Handtest);
            self.config.apply_handtest_safety_overrides();
            self.imu_cfg_ver = vescpkg_rs::SeqlockVersion::UNINITIALIZED;
            self.active_config_dirty = true;
            None
        } else {
            self.set_ride_mode(FloatOutBoyMode::Normal);
            Some(RestoreKind::Handtest)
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
