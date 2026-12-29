//! Usage-shaped RAII synchronization for package code.

use vescpkg_rs::prelude::*;

/// Run a package operation while holding a package-owned mutex.
///
/// The caller's effects token is the lock token, so the operation cannot
/// perform slow firmware I/O while the mutex is held.
pub fn with_probe_lock<R>(io: &mut FirmwareEffects, operation: impl FnOnce() -> R) -> R {
    let mutex = PackageMutex::new(());
    mutex.with_lock(io, |()| operation())
}

/// Run a package operation after a bounded firmware-semaphore wait.
pub fn after_probe_signal<R>(operation: impl FnOnce() -> R) -> Option<R> {
    let semaphore = FirmwareSemaphore::new()?;
    semaphore.signal();
    match semaphore.wait_timeout(TickDuration::from_ticks(1)) {
        SemaphoreWaitOutcome::Signaled => Some(operation()),
        SemaphoreWaitOutcome::TimedOut => None,
    }
}

#[cfg(all(test, feature = "test-support"))]
mod tests {
    use super::{after_probe_signal, with_probe_lock};
    use vescpkg_rs::test_support::FirmwareTest;
    use vescpkg_rs::{FirmwareEffects, PackageMutex};

    #[test]
    fn package_sync_operation_uses_a_scoped_firmware_mutex() {
        let _firmware = FirmwareTest::new();
        let mut effects = FirmwareEffects::new_for_test();
        assert_eq!(with_probe_lock(&mut effects, || 42), 42);
    }

    #[test]
    fn package_sync_operation_uses_a_bounded_firmware_semaphore_wait() {
        let _firmware = FirmwareTest::new();
        assert_eq!(after_probe_signal(|| 42), Some(42));
    }

    #[test]
    fn package_mutex_guard_unlocks_on_panic() {
        let _firmware = FirmwareTest::new();
        let mutex = PackageMutex::new(7_u32);
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let mut effects = FirmwareEffects::new_for_test();
            mutex.with_lock(&mut effects, |_| panic!("probe panic"));
        }));

        assert!(result.is_err());
        let mut effects = FirmwareEffects::new_for_test();
        assert_eq!(mutex.with_lock(&mut effects, |value| *value), 7);
    }

    #[test]
    fn package_semaphore_timeout_fails_closed_and_frees() {
        let firmware = FirmwareTest::new();
        firmware.fail_semaphore_timeout();

        assert_eq!(after_probe_signal(|| 42), None);
        assert_eq!(firmware.semaphore_free_count(), 1);
    }
}
