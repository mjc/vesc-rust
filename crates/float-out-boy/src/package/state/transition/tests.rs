use super::*;
use crate::protocol::FloatOutBoyChargingState;

fn running_normal() -> FloatOutBoyRideState {
    FloatOutBoyRideState::new(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyStopCondition::None,
    )
}

fn transition(
    previous: FloatOutBoyRideState,
    decision: FloatOutBoyStateTransition,
) -> FloatOutBoyRideState {
    apply_float_out_boy_transition(previous, previous.run_state(), decision)
}

#[test]
fn state_transition_stop_action_sets_ready_and_clears_wheelslip() {
    let previous = running_normal().with_wheelslip(FloatOutBoyWheelSlipState::Detected);
    let output = transition(
        previous,
        FloatOutBoyStateTransition::Stop(FloatOutBoyStopCondition::Quickstop),
    );

    // Upstream `state_stop` writes READY and clears wheelslip at
    // `third_party/float-out-boy/src/state.c:29-33`; this takes precedence over
    // engage in the caller's ordered loop.
    assert_eq!(output.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(output.stop_condition(), FloatOutBoyStopCondition::Quickstop);
    assert_eq!(
        output.setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::None
    );
    assert_eq!(output.wheelslip(), FloatOutBoyWheelSlipState::None);
}

#[test]
fn state_transition_flywheel_footpad_stop_preserves_stop_reason() {
    let previous = running_normal()
        .with_stop_condition(FloatOutBoyStopCondition::Pitch)
        .with_wheelslip(FloatOutBoyWheelSlipState::Detected);
    let output = transition(previous, FloatOutBoyStateTransition::FlywheelFootpadStop);

    assert_eq!(output.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(output.stop_condition(), FloatOutBoyStopCondition::Pitch);
    assert_eq!(output.wheelslip(), FloatOutBoyWheelSlipState::None);
}

#[test]
fn state_transition_engage_sets_running_centering_and_clears_stop_like_float_out_boy() {
    let previous = FloatOutBoyRideState::new(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyStopCondition::Pitch,
    )
    .with_charging(FloatOutBoyChargingState::NotCharging);
    let output = transition(previous, FloatOutBoyStateTransition::Engage);

    // Upstream `state_engage` writes RUNNING, SAT_CENTERING, and STOP_NONE
    // at `third_party/float-out-boy/src/state.c:36-39`.
    assert_eq!(output.run_state(), FloatOutBoyRunState::Running);
    assert_eq!(
        output.setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::Centering
    );
    assert_eq!(output.stop_condition(), FloatOutBoyStopCondition::None);
}

#[test]
fn state_transition_ready_flywheel_stop_returns_to_normal_like_float_out_boy_ready_loop() {
    let previous = FloatOutBoyRideState::new(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Flywheel,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyStopCondition::None,
    );
    let output = transition(previous, FloatOutBoyStateTransition::RestoreFlywheel);

    // Upstream READY stops FLYWHEEL before startup checks at
    // `third_party/float-out-boy/src/main.c:957-963`.
    assert_eq!(output.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(output.mode(), FloatOutBoyMode::Normal);
}

#[test]
fn state_transition_preserves_pushback_without_stop_or_engage() {
    let previous =
        running_normal().with_setpoint_adjustment(FloatOutBoySetpointAdjustment::PushbackDuty);

    let output = transition(previous, FloatOutBoyStateTransition::None);

    assert_eq!(
        output.setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackDuty,
    );
    assert_eq!(output.wheelslip(), FloatOutBoyWheelSlipState::None);
}

#[test]
fn state_transition_records_requested_stop_conditions_as_ready() {
    for condition in [
        FloatOutBoyStopCondition::SwitchFull,
        FloatOutBoyStopCondition::SwitchHalf,
        FloatOutBoyStopCondition::Quickstop,
        FloatOutBoyStopCondition::Pitch,
        FloatOutBoyStopCondition::Roll,
        FloatOutBoyStopCondition::ReverseStop,
    ] {
        let output = transition(
            running_normal(),
            FloatOutBoyStateTransition::Stop(condition),
        );

        assert_eq!(output.run_state(), FloatOutBoyRunState::Ready);
        assert_eq!(output.stop_condition(), condition);
    }
}
