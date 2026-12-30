// Inlined into `imu_runtime.rs`. Kept as a forwarding shim until `state.rs` removes `mod transition;`.
pub(crate) use super::imu_runtime::{FloatOutBoyStateTransition, apply_float_out_boy_transition};

#[cfg(test)]
use crate::protocol::{
    FloatOutBoyMode, FloatOutBoyRideState, FloatOutBoyRunState, FloatOutBoySetpointAdjustment,
    FloatOutBoyStopCondition, FloatOutBoyWheelSlipState,
};

#[cfg(test)]
mod tests;
