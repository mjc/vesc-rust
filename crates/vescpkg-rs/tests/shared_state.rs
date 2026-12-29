#![cfg(feature = "test-support")]

//! Integration tests for opt-in lock-free `SharedPackageRuntimeState` access
//! with an independent `FirmwareMutex<u32>` domain.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::thread;

use vescpkg_rs::test_support::{FirmwareTest, TestPackage};
use vescpkg_rs::{
    FirmwareMutex, PackageRuntimeState, PackageStart, PackageStateStore, PackageStopDisposition,
    SharedPackageRuntimeState, VescPackage,
};

struct SplitState {
    value: u32,
}

struct SplitShared {
    mutex: FirmwareMutex<u32>,
}

static SPLIT_STORE: PackageStateStore<SplitState> = PackageStateStore::new();
static STATE_DROPS: AtomicUsize = AtomicUsize::new(0);
static SHARED_DROPS: AtomicUsize = AtomicUsize::new(0);

impl Drop for SplitState {
    fn drop(&mut self) {
        STATE_DROPS.fetch_add(1, Ordering::AcqRel);
    }
}

impl Drop for SplitShared {
    fn drop(&mut self) {
        SHARED_DROPS.fetch_add(1, Ordering::AcqRel);
    }
}

impl PackageRuntimeState for SplitState {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &SPLIT_STORE
    }

    fn stop(&mut self) -> PackageStopDisposition {
        PackageStopDisposition::Drop
    }
}

impl SharedPackageRuntimeState for SplitState {
    type Shared = SplitShared;
}

struct SplitPackage;

impl VescPackage for SplitPackage {
    type State = SplitState;

    fn start(
        start: PackageStart<'_>,
    ) -> Result<vescpkg_rs::StatefulPackageStart<'_, Self::State>, vescpkg_rs::PackageStartError>
    {
        let mutex = FirmwareMutex::try_new(10_u32)
            .ok_or(vescpkg_rs::PackageStartError::AllocationFailed)?;
        start.install_runtime_state_with_shared(SplitState { value: 1 }, SplitShared { mutex })
    }
}

#[test]
fn firmware_mutex_inside_shared_state_locks_while_state_lock_is_held() {
    let firmware = FirmwareTest::new();
    let package = TestPackage::<SplitPackage>::start().expect("start split package");

    let locked = Arc::new(AtomicBool::new(false));
    let worker_done = Arc::new(AtomicBool::new(false));
    let locked_bg = Arc::clone(&locked);
    let worker_done_bg = Arc::clone(&worker_done);

    let worker = thread::spawn(move || {
        while !locked_bg.load(Ordering::Acquire) {
            thread::yield_now();
        }
        let updated = SPLIT_STORE.with_shared_state(|shared| {
            shared.mutex.with_lock(|count| {
                *count += 32;
                *count
            })
        });
        worker_done_bg.store(true, Ordering::Release);
        updated
    });

    // Hold `state_lock` on the main thread until the worker has borrowed
    // `Shared` and locked/unlocked the independent `FirmwareMutex<u32>`.
    let new_state = package.with_state_mut(|state| {
        state.value += 1;
        locked.store(true, Ordering::Release);
        while !worker_done.load(Ordering::Acquire) {
            thread::yield_now();
        }
        state.value
    });
    assert_eq!(new_state, Some(2));
    assert_eq!(worker.join().expect("worker exited"), Some(42));
    assert_eq!(firmware.mutex_lock_count(), 1);
    assert_eq!(firmware.mutex_unlock_count(), 1);

    assert!(package.stop());
    assert!(SPLIT_STORE.with_shared_state(|_| ()).is_none());
    assert_eq!(STATE_DROPS.load(Ordering::Acquire), 1);
    assert_eq!(SHARED_DROPS.load(Ordering::Acquire), 1);
    assert_eq!(firmware.mutex_free_count(), 1);
}
