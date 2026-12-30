//! Float Out Boy balance math.
//!
//! Source map: upstream reads balance pitch through the Mahony filter in
//! `third_party/float-out-boy/src/balance_filter.c`, then executes the RUNNING
//! balance-current path from `float_out_boy_thd` at
//! `third_party/float-out-boy/src/main.c:918-956`.

mod loop_io;

mod booster;
mod pid;
mod step;

pub(crate) use loop_io::{LoopConfig, LoopInput, LoopState, PidState};
pub(crate) use pid::pitch_rate;
/// Reusable axis-weighted Mahony state; Float Out Boy owns its gains and confidence policy.
pub(crate) use vescpkg_rs::AxisMahony as BalanceFilter;

fn ema_alpha(cutoff_hertz: f32, elapsed: vescpkg_rs::VescSeconds) -> vescpkg_rs::Ratio {
    vescpkg_rs::Ratio::clamped(vescpkg_rs_units::numeric::ema_alpha_elapsed(
        vescpkg_rs::Frequency::from_hertz(cutoff_hertz),
        elapsed,
    ))
}
