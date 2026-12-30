use vescpkg_rs::Ratio;

pub(super) mod traction_loss {
    use super::Ratio;

    // Retained solely for `motor_runtime.rs` until `state.rs` removes `mod limits;`.
    pub(in crate::package::state) const DUTY_MARGIN: Ratio = Ratio::from_ratio_const(0.05);
}
