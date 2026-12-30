use core::time::Duration;

use super::Firmware;
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
use super::FirmwareThreads;

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
pub(crate) const MIN_WORKER_SLEEP: Duration = crate::TickDuration::RESOLUTION;

/// A firmware worker with a package-specific shared view and startup seed.
pub trait Worker<S: Send + Sync + 'static>: Sized + 'static {
    /// Value transferred to the firmware thread when it starts.
    type Seed: Send + 'static;

    /// Construct the worker, or return `None` to exit before its first step.
    fn start(
        shared: &S,
        seed: Self::Seed,
        fw: &Firmware,
        io: &mut crate::FirmwareEffects,
    ) -> Option<Self>;

    /// Return the delay before the first step.
    fn initial_sleep(&self) -> Duration {
        Duration::ZERO
    }

    /// Perform one bounded step and return the delay before the next one.
    fn step(
        &mut self,
        shared: &S,
        fw: &Firmware,
        io: &mut crate::FirmwareEffects,
    ) -> Option<Duration>;
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
pub(crate) fn run_worker<S: Send + Sync + 'static, W: Worker<S>>(
    shared: &S,
    seed: W::Seed,
    fw: Firmware,
    io: &mut crate::FirmwareEffects,
) {
    let Some(mut worker) = W::start(shared, seed, &fw, io) else {
        return;
    };
    let mut next_sleep = worker.initial_sleep();
    while !fw.threads().should_terminate() {
        if !next_sleep.is_zero() {
            fw.threads().sleep_for(next_sleep);
            if fw.threads().should_terminate() {
                break;
            }
        }
        match worker.step(shared, &fw, io) {
            Some(sleep) => next_sleep = sleep.max(MIN_WORKER_SLEEP),
            None => break,
        }
    }
}
