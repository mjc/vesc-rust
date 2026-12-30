//! Host-only coupled rider, deck, and wheel mechanics simulation for Keel.
//!
//! All physical quantities use strongly typed SI units from [`units`] with
//! IEEE-754 double precision (`f64`) and angles in radians.

#![forbid(unsafe_code)]

pub mod contact;
pub mod dynamics;
pub mod euc;
pub mod integrator;
pub mod recording;
pub mod state;
pub mod terrain;
pub mod timing;
pub mod vehicle;

pub use contact::{ContactMode, ContactState};
pub use dynamics::PhysicsError;
pub use state::{
    AppliedLoads, AxleObservation, ENVELOPE_ANGLE_LIMIT, EnvelopeExit, FrictionLimit, PlantState,
    Response, StateDerivative, StateError, TimeStep,
};
pub use terrain::{
    GradeAngle, GradeEntry, GradeExit, GradeProfile, GradeTransition, SurfaceFeature, TerrainError,
    TerrainProfile, TrackSample,
};
pub use timing::{
    CurrentAuthority, Delivered, Drive, FiniteCurrent, MotorLag, Reading, Sensor, TimingError,
};
pub use vehicle::{BoardMechanics, GRAVITY, Plant, RiderMechanics, VehicleError};
pub use vesc_units::mechanics as units;

pub(crate) fn require_positive<E>(value: f64, error: E) -> Result<(), E> {
    if value.is_finite() && value > 0.0 {
        Ok(())
    } else {
        Err(error)
    }
}

pub(crate) fn require_non_negative<E>(value: f64, error: E) -> Result<(), E> {
    if value.is_finite() && value >= 0.0 {
        Ok(())
    } else {
        Err(error)
    }
}

pub(crate) fn require_finite<E>(value: f64, error: E) -> Result<(), E> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(error)
    }
}
