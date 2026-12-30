//! Keel's direct-drive wheel and deck measurements, independent of firmware I/O.
#![no_std]
#![deny(warnings)]
#![forbid(unsafe_code)]
#![forbid(unused_extern_crates)]
#![cfg_attr(
    not(test),
    deny(
        clippy::allow_attributes,
        clippy::allow_attributes_without_reason,
        clippy::arithmetic_side_effects,
        clippy::as_conversions,
        clippy::expect_used,
        clippy::indexing_slicing,
        clippy::mem_forget,
        clippy::missing_safety_doc,
        clippy::multiple_unsafe_ops_per_block,
        clippy::panic,
        clippy::todo,
        clippy::undocumented_unsafe_blocks,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used,
    )
)]

#[inline]
pub(crate) fn clamp_f32(x: f32, lo: f32, hi: f32) -> f32 {
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

pub mod balance;
pub mod lifecycle;
pub mod ride;

pub use lifecycle::engagement::{
    BoardFootpadPolicy, EngagementPolicy, EngagementStatus, EucEngagement, EucEngagementPolicy,
    EucLiftSwitch, EucModeSwitch, VehicleFrame, VehicleLifecycle,
};
pub use ride::{ControlAllocation, RawVehicleProfile, VehicleProfile};
pub use vesc_units::{SystemInstant, TickDuration};

/// Local first move in amps for a fresh predictive solve about upright.
/// Pitch and pitch rate are nose-down positive in rad and rad/s. The third
/// input is measured Iq in amps. No queued command, surge or disturbance
/// estimate is assumed. This diagnostic never predicts its own actuation.
#[must_use]
pub fn first_move(pitch: f32, rate: f32, iq: f32) -> Option<f32> {
    // Diagnostic domain only. Outside it the quartic cost and constraints
    // can change the solution substantially.
    if pitch.abs() <= 0.05 && rate.abs() <= 0.5 && iq.abs() <= 10. {
        // Derivatives of Predictive::command at zero, 0.00001 increments
        // in each independent input, with the 2 ms nominal model step.
        Some(219.432_72 * pitch + 37.086_98 * rate - 0.097_788_14 * iq)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn preview_rejects_invalid_inputs_and_mirrors_all_three_axes() {
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 11., -11.] {
            assert_eq!(first_move(bad, 0., 0.), None);
            assert_eq!(first_move(0., bad, 0.), None);
            assert_eq!(first_move(0., 0., bad), None);
        }
        assert_eq!(first_move(0.051, 0., 0.), None);
        assert_eq!(first_move(0., -0.501, 0.), None);
        for i in -50_i16..=50 {
            for j in -50_i16..=50 {
                for iq in [-10., 0., 10.] {
                    let p = f32::from(i) / 1000.;
                    let r = f32::from(j) / 100.;
                    let amps = first_move(p, r, iq).unwrap();
                    assert!(amps.abs() < 31.);
                    assert_eq!(first_move(-p, -r, -iq), Some(-amps));
                }
            }
        }
    }
}
