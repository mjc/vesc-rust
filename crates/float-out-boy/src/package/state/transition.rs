//! Float Out Boy run-state transition decisions.
//!
//! Source map: upstream `check_faults` stops in
//! `third_party/float-out-boy/src/main.c:357-509`; READY engage checks run in
//! `third_party/float-out-boy/src/main.c:957-1067`; `state_stop` and `state_engage`
//! write the shared state fields in `third_party/float-out-boy/src/state.c:29-39`.

use crate::protocol::{
    FloatOutBoyMode, FloatOutBoyRideState, FloatOutBoyRunState, FloatOutBoySetpointAdjustment,
    FloatOutBoyStopCondition, FloatOutBoyWheelSlipState,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum FloatOutBoyStateTransition {
    None,
    RestoreFlywheel,
    Stop(FloatOutBoyStopCondition),
    FlywheelFootpadStop,
    Engage,
}

/// Apply Float Out Boy's run-state writes after fault and engage decisions.
///
/// Source map: `state_stop` sets READY, stop condition, and clears wheelslip at
/// `third_party/float-out-boy/src/state.c:29-33`; `state_engage` sets RUNNING,
/// `SAT_CENTERING`, and `STOP_NONE` at `third_party/float-out-boy/src/state.c:36-39`;
/// READY flywheel abort returns to NORMAL before startup checks at
/// `third_party/float-out-boy/src/main.c:957-963` via `third_party/float-out-boy/src/main.c:1869-1873`.
#[inline]
pub(crate) fn apply_float_out_boy_transition(
    previous: FloatOutBoyRideState,
    run_state: FloatOutBoyRunState,
    transition: FloatOutBoyStateTransition,
) -> FloatOutBoyRideState {
    let ride = previous.with_run_state(run_state);
    match transition {
        FloatOutBoyStateTransition::None => ride,
        FloatOutBoyStateTransition::RestoreFlywheel => ride.with_mode(FloatOutBoyMode::Normal),
        FloatOutBoyStateTransition::Stop(condition) => ride
            .with_run_state(FloatOutBoyRunState::Ready)
            .with_stop_condition(condition)
            .with_wheelslip(FloatOutBoyWheelSlipState::None),
        FloatOutBoyStateTransition::FlywheelFootpadStop => ride
            .with_run_state(FloatOutBoyRunState::Ready)
            .with_wheelslip(FloatOutBoyWheelSlipState::None),
        FloatOutBoyStateTransition::Engage => ride
            .with_run_state(FloatOutBoyRunState::Running)
            .with_setpoint_adjustment(FloatOutBoySetpointAdjustment::Centering)
            .with_stop_condition(FloatOutBoyStopCondition::None),
    }
}

#[cfg(test)]
mod tests;
