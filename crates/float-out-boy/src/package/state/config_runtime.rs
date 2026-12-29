use super::FloatOutBoyPackageState;
use crate::protocol::FloatOutBoyRunState;

pub(super) fn apply_config(state: &mut FloatOutBoyPackageState) {
    state
        .beeper
        .set_enabled(state.serialized_config.beeper_enabled());
    state
        .bms
        .configure(state.serialized_config.bms().monitoring_config());
    refresh_disabled_state(state);
}

pub(super) fn refresh_disabled_state(state: &mut FloatOutBoyPackageState) {
    let ride_state = state.all_data_payloads.ride_state();
    let disabled = state.serialized_config.metadata().disabled();
    let run_state = match (ride_state.run_state(), disabled) {
        // C map: Float Out Boy applies `float_conf.disabled` from `configure(d)` at
        // `third_party/float-out-boy/src/main.c:184-190`; `state_set_disabled`
        // keeps RUNNING alive and toggles DISABLED/STARTUP at
        // `third_party/float-out-boy/src/state.c:41-47`.
        (FloatOutBoyRunState::Running, true) => FloatOutBoyRunState::Running,
        (FloatOutBoyRunState::Disabled, false) => FloatOutBoyRunState::Startup,
        (_, true) => FloatOutBoyRunState::Disabled,
        (run_state, false) => run_state,
    };
    if run_state == ride_state.run_state() {
        return;
    }

    state
        .all_data_payloads
        .set_ride_state(ride_state.with_run_state(run_state));
}

fn refresh_external_leds(state: &mut FloatOutBoyPackageState) {
    state
        .lcm
        .configure(&state.serialized_config, state.led_runtime_status());
}

pub(super) fn refresh_leds(state: &mut FloatOutBoyPackageState) {
    let mode = state.serialized_config.hardware_led_mode();
    state.lcm.set_hardware_mode(mode);
    if mode.uses_external_leds() {
        refresh_external_leds(state);
    }
    state.request_internal_led_refresh();
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn refresh_led_effects(state: &mut FloatOutBoyPackageState) {
    let mode = state.serialized_config.hardware_led_mode();
    if mode.uses_external_leds() {
        refresh_external_leds(state);
    }
    if mode.uses_internal_leds() {
        state.mark_internal_led_effects_dirty();
    }
}
