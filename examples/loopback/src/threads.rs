//! Usage-shaped port of the official VESC thread example.
//!
//! The C example allocates a state record and retains a raw thread handle in
//! `lib_info`. `PackageStartContext::spawn_worker` provides the same lifetime
//! and shutdown behavior without exposing those pointers: the runtime runs the
//! worker loop and terminates it with the package.
//! Source: VESC's official
//! [`c_libs/examples/thread`](https://github.com/vedderb/vesc_pkg/blob/ddf1e162d5b7d01d848263af317cc7f8f14c0d14/c_libs/examples/thread/code.c)
//! example.

use core::time::Duration;
use vescpkg_rs::prelude::*;

struct LoopbackWorker;

impl Worker<()> for LoopbackWorker {
    type Seed = ();

    fn start(_shared: &(), (): (), _fw: &Firmware, _io: &mut FirmwareEffects) -> Option<Self> {
        Some(Self)
    }

    fn step(
        &mut self,
        _shared: &(),
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Option<Duration> {
        Some(Duration::from_secs(1))
    }
}

/// Start the official-example-shaped worker under the package runtime.
///
/// # Errors
///
/// Returns an error when the working area is invalid or the firmware cannot
/// spawn the worker.
pub fn register<P: VescPackage<Shared = ()>>(
    ctx: &mut PackageStartContext<'_, P>,
) -> Result<(), PackageStartError> {
    const STACK_BYTES: usize = 1_024;
    ctx.spawn_worker::<LoopbackWorker, STACK_BYTES>(vescpkg_rs::thread_name!("Loopback Worker"), ())
}
