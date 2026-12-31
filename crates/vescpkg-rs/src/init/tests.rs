use super::{
    PackageStartContext, PackageStartError, PackageTrampolines, PayloadInit, VescPackage,
    run_package_init,
};
use crate::NoAppDataReply;
use crate::runtime::{
    FirmwareRuntimeHeader, enter_header, header_from_raw_arg, reset_host_slot_registry_for_test,
};
use core::ffi::c_void;
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};
use std::boxed::Box;
use std::sync::{Mutex, MutexGuard, PoisonError};
use vescpkg_rs_sys::LibInfo;

static INIT_TEST_LOCK: Mutex<()> = Mutex::new(());
static SHARED_DROPS: AtomicUsize = AtomicUsize::new(0);
static IMU_DROPS: AtomicUsize = AtomicUsize::new(0);
static APP_DROPS: AtomicUsize = AtomicUsize::new(0);
static START_CALLS: AtomicUsize = AtomicUsize::new(0);
static STOP_CALLS: AtomicUsize = AtomicUsize::new(0);
static STARTED_VALUE: AtomicU32 = AtomicU32::new(0);
static STARTED_TOKEN: AtomicU32 = AtomicU32::new(0);

fn lock_and_reset() -> MutexGuard<'static, ()> {
    let guard = INIT_TEST_LOCK
        .lock()
        .unwrap_or_else(PoisonError::into_inner);
    for counter in [
        &SHARED_DROPS,
        &IMU_DROPS,
        &APP_DROPS,
        &START_CALLS,
        &STOP_CALLS,
    ] {
        counter.store(0, Ordering::SeqCst);
    }
    STARTED_VALUE.store(0, Ordering::SeqCst);
    STARTED_TOKEN.store(0, Ordering::SeqCst);
    reset_host_slot_registry_for_test();
    guard
}

fn drop_counts() -> [usize; 3] {
    [
        SHARED_DROPS.load(Ordering::SeqCst),
        IMU_DROPS.load(Ordering::SeqCst),
        APP_DROPS.load(Ordering::SeqCst),
    ]
}

fn empty_loader() -> LibInfo {
    LibInfo {
        stop_fun: None,
        arg: core::ptr::null_mut(),
        base_addr: 0,
    }
}

fn no_callbacks() -> PackageTrampolines {
    PackageTrampolines {
        imu_read: None,
        app_data: None,
        custom_config_get: None,
        custom_config_set: None,
        custom_config_xml: None,
    }
}

fn start_package<P: VescPackage>(info: &mut LibInfo) -> bool {
    start_package_with::<P>(info, no_callbacks())
}

fn start_package_with<P: VescPackage>(info: &mut LibInfo, trampolines: PackageTrampolines) -> bool {
    // SAFETY: `info` is live, exclusively borrowed loader metadata for this startup.
    unsafe { run_package_init::<P>(core::ptr::from_mut(info).cast(), trampolines) }
}

unsafe extern "C" fn stop_stub(_arg: *mut c_void) {}

struct Tracked {
    value: u32,
    drops: &'static AtomicUsize,
}

impl Drop for Tracked {
    fn drop(&mut self) {
        self.drops.fetch_add(1, Ordering::AcqRel);
    }
}

fn tracked_shared(value: u32) -> Tracked {
    Tracked {
        value,
        drops: &SHARED_DROPS,
    }
}

struct TrackedImu {
    drops: &'static AtomicUsize,
}

impl Drop for TrackedImu {
    fn drop(&mut self) {
        self.drops.fetch_add(1, Ordering::AcqRel);
    }
}

impl crate::ImuReadHandler<Tracked> for TrackedImu {
    fn read(
        &mut self,
        _shared: &Tracked,
        _sample: crate::ImuReadSample,
        _fw: &crate::Firmware,
        _lock: &mut crate::NoSlowIo,
    ) {
    }
}

struct TrackedApp {
    drops: &'static AtomicUsize,
}

impl Drop for TrackedApp {
    fn drop(&mut self) {
        self.drops.fetch_add(1, Ordering::AcqRel);
    }
}

impl crate::AppDataHandler<Tracked> for TrackedApp {
    fn handle(
        &mut self,
        _shared: &Tracked,
        _packet: crate::AppDataPacket<'_>,
        _reply: &mut crate::AppDataReply<'_>,
        _fw: &crate::Firmware,
        _io: &mut crate::FirmwareEffects,
    ) {
    }
}

struct SizedDisabledImu {
    _pad: u32,
}

impl crate::ImuReadHandler<Tracked> for SizedDisabledImu {
    const ENABLED: bool = false;

    fn read(
        &mut self,
        _shared: &Tracked,
        _sample: crate::ImuReadSample,
        _fw: &crate::Firmware,
        _lock: &mut crate::NoSlowIo,
    ) {
    }
}

struct FullPackage;

impl VescPackage for FullPackage {
    type Shared = Tracked;
    type Imu = TrackedImu;
    type AppData = TrackedApp;
    type AppDataReply = NoAppDataReply;
    type CustomConfig = ();
    type StartTokens = ();

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &crate::Firmware,
        _io: &mut crate::FirmwareEffects,
    ) -> Result<(), PackageStartError> {
        payload.write_shared(tracked_shared(1));
        payload.write_imu(TrackedImu { drops: &IMU_DROPS });
        payload.write_app_data(TrackedApp { drops: &APP_DROPS });
        Ok(())
    }

    fn start(_ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        START_CALLS.fetch_add(1, Ordering::SeqCst);
        Ok(())
    }
}

struct DisabledPackage;

impl VescPackage for DisabledPackage {
    type Shared = Tracked;
    type Imu = ();
    type AppData = ();
    type AppDataReply = NoAppDataReply;
    type CustomConfig = ();
    type StartTokens = u32;

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &crate::Firmware,
        _io: &mut crate::FirmwareEffects,
    ) -> Result<u32, PackageStartError> {
        payload.write_shared(tracked_shared(99));
        Ok(7)
    }

    fn start(ctx: &mut PackageStartContext<'_, Self>, token: u32) -> Result<(), PackageStartError> {
        START_CALLS.fetch_add(1, Ordering::SeqCst);
        STARTED_VALUE.store(ctx.shared().value, Ordering::SeqCst);
        STARTED_TOKEN.store(token, Ordering::SeqCst);
        Ok(())
    }

    fn stop(
        _shared: &mut Tracked,
        _imu: &mut (),
        _app_data: &mut (),
    ) -> crate::PackageStopDisposition {
        STOP_CALLS.fetch_add(1, Ordering::SeqCst);
        crate::PackageStopDisposition::Drop
    }
}

struct RetainPackage;

impl VescPackage for RetainPackage {
    type Shared = Tracked;
    type Imu = ();
    type AppData = ();
    type AppDataReply = NoAppDataReply;
    type CustomConfig = ();
    type StartTokens = ();

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &crate::Firmware,
        _io: &mut crate::FirmwareEffects,
    ) -> Result<(), PackageStartError> {
        payload.write_shared(tracked_shared(5));
        Ok(())
    }

    fn start(_ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        START_CALLS.fetch_add(1, Ordering::SeqCst);
        Ok(())
    }

    fn stop(
        _shared: &mut Tracked,
        _imu: &mut (),
        _app_data: &mut (),
    ) -> crate::PackageStopDisposition {
        STOP_CALLS.fetch_add(1, Ordering::SeqCst);
        crate::PackageStopDisposition::Retain
    }
}

struct SizedPackage;

impl VescPackage for SizedPackage {
    type Shared = Tracked;
    type Imu = SizedDisabledImu;
    type AppData = ();
    type AppDataReply = NoAppDataReply;
    type CustomConfig = ();
    type StartTokens = ();

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &crate::Firmware,
        _io: &mut crate::FirmwareEffects,
    ) -> Result<(), PackageStartError> {
        payload.write_shared(tracked_shared(6));
        Ok(())
    }

    fn start(_ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        Ok(())
    }
}

struct IncompletePackage;

impl VescPackage for IncompletePackage {
    type Shared = Tracked;
    type Imu = TrackedImu;
    type AppData = ();
    type AppDataReply = NoAppDataReply;
    type CustomConfig = ();
    type StartTokens = ();

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &crate::Firmware,
        _io: &mut crate::FirmwareEffects,
    ) -> Result<(), PackageStartError> {
        payload.write_shared(tracked_shared(8));
        Ok(())
    }

    fn start(_ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        START_CALLS.fetch_add(1, Ordering::SeqCst);
        Ok(())
    }
}

struct FailingInitPackage;

impl VescPackage for FailingInitPackage {
    type Shared = Tracked;
    type Imu = ();
    type AppData = ();
    type AppDataReply = NoAppDataReply;
    type CustomConfig = ();
    type StartTokens = ();

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &crate::Firmware,
        _io: &mut crate::FirmwareEffects,
    ) -> Result<(), PackageStartError> {
        payload.write_shared(tracked_shared(9));
        Err(PackageStartError::AllocationFailed)
    }

    fn start(_ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        START_CALLS.fetch_add(1, Ordering::SeqCst);
        Ok(())
    }
}

struct FailingStartPackage;

impl VescPackage for FailingStartPackage {
    type Shared = Tracked;
    type Imu = TrackedImu;
    type AppData = TrackedApp;
    type AppDataReply = NoAppDataReply;
    type CustomConfig = ();
    type StartTokens = ();

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &crate::Firmware,
        _io: &mut crate::FirmwareEffects,
    ) -> Result<(), PackageStartError> {
        payload.write_shared(tracked_shared(10));
        payload.write_imu(TrackedImu { drops: &IMU_DROPS });
        payload.write_app_data(TrackedApp { drops: &APP_DROPS });
        Ok(())
    }

    fn start(_ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        START_CALLS.fetch_add(1, Ordering::SeqCst);
        Err(PackageStartError::ThreadSpawnFailed)
    }
}

#[test]
fn payload_init_drop_releases_every_initialized_domain_exactly_once() {
    let _guard = lock_and_reset();
    let mut shared = MaybeUninit::<Tracked>::uninit();
    let mut imu = MaybeUninit::<TrackedImu>::uninit();
    let mut app = MaybeUninit::<TrackedApp>::uninit();

    let mut init = PayloadInit::<FullPackage>::new(&mut shared, &mut imu, &mut app);
    init.write_shared(tracked_shared(1));
    init.write_imu(TrackedImu { drops: &IMU_DROPS });
    init.write_app_data(TrackedApp { drops: &APP_DROPS });
    assert_eq!(drop_counts(), [0, 0, 0]);

    drop(init);
    assert_eq!(drop_counts(), [1, 1, 1]);
}

#[test]
fn payload_init_drop_before_commit_releases_only_written_domains() {
    let _guard = lock_and_reset();
    let mut shared = MaybeUninit::<Tracked>::uninit();
    let mut imu = MaybeUninit::<TrackedImu>::uninit();
    let mut app = MaybeUninit::<TrackedApp>::uninit();

    let mut init = PayloadInit::<FullPackage>::new(&mut shared, &mut imu, &mut app);
    init.write_shared(tracked_shared(2));
    drop(init);

    assert_eq!(drop_counts(), [1, 0, 0]);
}

#[test]
fn payload_init_rewrite_releases_the_previous_value_before_storing_the_new_one() {
    let _guard = lock_and_reset();
    let mut shared = MaybeUninit::<Tracked>::uninit();
    let mut imu = MaybeUninit::<TrackedImu>::uninit();
    let mut app = MaybeUninit::<TrackedApp>::uninit();

    let mut init = PayloadInit::<FullPackage>::new(&mut shared, &mut imu, &mut app);
    init.write_shared(tracked_shared(1));
    init.write_shared(tracked_shared(2));
    assert_eq!(drop_counts(), [1, 0, 0]);

    drop(init);
    assert_eq!(drop_counts(), [2, 0, 0]);
}

#[test]
fn payload_init_finalize_reports_incomplete_payload_and_drop_rolls_back() {
    let _guard = lock_and_reset();
    let mut shared = MaybeUninit::<Tracked>::uninit();
    let mut imu = MaybeUninit::<TrackedImu>::uninit();
    let mut app = MaybeUninit::<TrackedApp>::uninit();

    let mut init = PayloadInit::<FullPackage>::new(&mut shared, &mut imu, &mut app);
    assert_eq!(
        init.finalize_and_disarm(),
        Err(PackageStartError::PayloadIncomplete)
    );

    init.write_shared(tracked_shared(3));
    assert_eq!(
        init.finalize_and_disarm(),
        Err(PackageStartError::PayloadIncomplete)
    );

    drop(init);
    assert_eq!(drop_counts(), [1, 0, 0]);
}

#[test]
fn payload_init_finalize_zero_fills_disabled_zero_sized_handlers_and_commits_shared() {
    let _guard = lock_and_reset();
    let mut shared = MaybeUninit::<Tracked>::uninit();
    let mut imu = MaybeUninit::<()>::uninit();
    let mut app = MaybeUninit::<()>::uninit();

    let mut init = PayloadInit::<DisabledPackage>::new(&mut shared, &mut imu, &mut app);
    init.write_shared(tracked_shared(4));
    assert_eq!(init.finalize_and_disarm(), Ok(()));

    drop(init);
    assert_eq!(drop_counts(), [0, 0, 0]);

    // SAFETY: finalization committed `shared`, so this test now owns and releases it once.
    unsafe { shared.assume_init_drop() };
    assert_eq!(drop_counts(), [1, 0, 0]);
}

#[test]
fn payload_init_rejects_missing_disabled_handler_storage_that_is_not_zero_sized() {
    let _guard = lock_and_reset();
    let mut shared = MaybeUninit::<Tracked>::uninit();
    let mut imu = MaybeUninit::<SizedDisabledImu>::uninit();
    let mut app = MaybeUninit::<()>::uninit();

    let mut init = PayloadInit::<SizedPackage>::new(&mut shared, &mut imu, &mut app);
    init.write_shared(tracked_shared(5));
    assert_eq!(
        init.finalize_and_disarm(),
        Err(PackageStartError::PayloadIncomplete)
    );

    drop(init);
    assert_eq!(drop_counts(), [1, 0, 0]);
}

#[test]
fn package_start_context_take_data_recorder_buffer_is_available_once_per_startup() {
    let _guard = lock_and_reset();
    let header: &'static FirmwareRuntimeHeader = Box::leak(Box::new(
        FirmwareRuntimeHeader::new_installing(core::ptr::null_mut()),
    ));
    let shared = tracked_shared(11);
    let mut io = crate::FirmwareEffects::new();
    let mut ctx = PackageStartContext::<DisabledPackage> {
        info: core::ptr::null_mut(),
        header,
        shared: &shared,
        io: &mut io,
        threads: None,
        data_recorder_taken: false,
        extension_image_pinned: false,
    };

    crate::data_recorder::set_host_buffer_len(Some(64));
    assert!(ctx.take_data_recorder_buffer().is_some());
    assert!(ctx.take_data_recorder_buffer().is_none());
    assert!(ctx.take_data_recorder_buffer().is_none());
    crate::data_recorder::reset_host_buffer();
}

#[test]
fn run_package_init_publishes_the_running_package_and_stop_drops_its_payload() {
    let _guard = lock_and_reset();
    let mut info = empty_loader();

    assert!(start_package::<DisabledPackage>(&mut info));
    assert_eq!(START_CALLS.load(Ordering::SeqCst), 1);
    assert_eq!(STARTED_VALUE.load(Ordering::SeqCst), 99);
    assert_eq!(STARTED_TOKEN.load(Ordering::SeqCst), 7);
    assert!(!info.arg.is_null());

    let header = header_from_raw_arg(info.arg).expect("running header is retained");
    assert!(enter_header(header).is_some());

    let stop = info.stop_fun.expect("stop hook installed");
    // SAFETY: `stop` and `arg` were published by `run_package_init` for this package.
    unsafe { stop(info.arg) };

    assert_eq!(STOP_CALLS.load(Ordering::SeqCst), 1);
    assert_eq!(drop_counts(), [1, 0, 0]);
    assert!(enter_header(header).is_none());
}

#[test]
fn package_stop_retain_disposition_keeps_the_payload_allocated() {
    let _guard = lock_and_reset();
    let mut info = empty_loader();

    assert!(start_package::<RetainPackage>(&mut info));
    let header = header_from_raw_arg(info.arg).expect("running header");
    assert!(header.gpio_leases.try_claim(1));
    let stop = info.stop_fun.expect("stop hook installed");
    // SAFETY: `stop` and `arg` were published by `run_package_init` for this package.
    unsafe { stop(info.arg) };

    assert_eq!(STOP_CALLS.load(Ordering::SeqCst), 1);
    assert_eq!(
        header.gpio_leases.bits(),
        1,
        "retained hardware still owns the pad"
    );
    assert_eq!(
        drop_counts(),
        [0, 0, 0],
        "retained payloads may still be referenced by hardware"
    );
}

#[test]
fn package_stop_ignores_repeat_calls_after_the_first_stop() {
    let _guard = lock_and_reset();
    let mut info = empty_loader();

    assert!(start_package::<DisabledPackage>(&mut info));
    let stop = info.stop_fun.expect("stop hook installed");
    // SAFETY: `stop` and `arg` were published by `run_package_init` for this package.
    unsafe {
        stop(info.arg);
        stop(info.arg);
    }

    assert_eq!(STOP_CALLS.load(Ordering::SeqCst), 1);
    assert_eq!(drop_counts(), [1, 0, 0]);
}

#[test]
fn run_package_init_rejects_loader_metadata_that_already_has_a_stop_hook() {
    let _guard = lock_and_reset();
    let mut info = empty_loader();
    info.stop_fun = Some(stop_stub);

    assert!(!start_package::<DisabledPackage>(&mut info));
    assert_eq!(START_CALLS.load(Ordering::SeqCst), 0);
    assert_eq!(drop_counts(), [0, 0, 0]);
}

#[test]
fn run_package_init_rolls_back_an_incomplete_payload_without_starting() {
    let _guard = lock_and_reset();
    let mut info = empty_loader();

    assert!(!start_package::<IncompletePackage>(&mut info));

    assert!(info.stop_fun.is_none());
    assert_eq!(START_CALLS.load(Ordering::SeqCst), 0);
    assert_eq!(drop_counts(), [1, 0, 0]);
}

#[test]
fn run_package_init_rolls_back_partial_payload_when_init_fails() {
    let _guard = lock_and_reset();
    let mut info = empty_loader();

    assert!(!start_package::<FailingInitPackage>(&mut info));

    assert!(info.stop_fun.is_none());
    assert_eq!(START_CALLS.load(Ordering::SeqCst), 0);
    assert_eq!(drop_counts(), [1, 0, 0]);
}

#[test]
fn start_failure_rolls_back_payload_without_registering_enabled_callbacks() {
    let _guard = lock_and_reset();
    let mut info = empty_loader();
    let imu_read = crate::test_support::stubs::imu_read_callback as *const () as usize;
    let app_data = crate::test_support::stubs::app_data_handler as *const () as usize;
    let trampolines = PackageTrampolines {
        imu_read: Some(imu_read),
        app_data: Some(app_data),
        custom_config_get: None,
        custom_config_set: None,
        custom_config_xml: None,
    };

    assert!(!start_package_with::<FailingStartPackage>(
        &mut info,
        trampolines
    ));

    assert_eq!(START_CALLS.load(Ordering::SeqCst), 1);
    assert!(info.stop_fun.is_none());
    assert_eq!(drop_counts(), [1, 1, 1]);
    let header = header_from_raw_arg(info.arg).expect("failed start keeps a stopped tombstone");
    assert!(enter_header(header).is_none());
}
