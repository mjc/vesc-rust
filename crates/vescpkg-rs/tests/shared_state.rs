#![cfg(feature = "test-support")]

//! Integration tests for package `Shared` domains that contain a `PackageMutex`.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::thread;

use vescpkg_rs::sync::{NoSlowIo, PackageMutex};
use vescpkg_rs::test_support::{FirmwareTest, TestPackage};
use vescpkg_rs::{
    Firmware, FirmwareEffects, NoAppDataReply, PackageStartContext, PackageStartError,
    PackageStopDisposition, PayloadInit, VescPackage,
};

struct SplitShared {
    count: PackageMutex<u32>,
}

static SHARED_DROPS: AtomicUsize = AtomicUsize::new(0);

impl Drop for SplitShared {
    fn drop(&mut self) {
        SHARED_DROPS.fetch_add(1, Ordering::AcqRel);
    }
}

struct SplitPackage;

impl VescPackage for SplitPackage {
    type Shared = SplitShared;
    type Imu = ();
    type AppData = ();
    type AppDataReply = NoAppDataReply;
    type CustomConfig = ();
    type StartTokens = ();

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Result<(), PackageStartError> {
        payload.write_shared(SplitShared {
            count: PackageMutex::new(10),
        });
        Ok(())
    }

    fn start(_ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        Ok(())
    }
}

vescpkg_rs::vesc_package!(SplitPackage, library);

#[test]
fn package_mutex_inside_shared_domain_serializes_concurrent_callers() {
    let fw = FirmwareTest::new();
    let pkg = TestPackage::<SplitPackage>::start(&fw).expect("start split package");
    let shared = pkg.shared();
    let mut effects = FirmwareEffects::new_for_test();

    thread::scope(|scope| {
        scope.spawn(|| {
            let mut token = NoSlowIo::new_for_test();
            shared.count.with_lock(&mut token, |count| *count += 32);
        });
        shared.count.with_lock(&mut effects, |count| *count += 1);
    });

    assert_eq!(shared.count.with_lock(&mut effects, |count| *count), 43);
    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    assert_eq!(SHARED_DROPS.load(Ordering::Acquire), 1);
}
