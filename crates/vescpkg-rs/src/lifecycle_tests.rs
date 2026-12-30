use crate::bindings::LbmBindings;
use crate::extension::{ExtensionDescriptor, ExtensionRegistrationError};
use crate::init::{PackageTrampolines, run_package_init};
use crate::lifecycle_core::{LbmApi, PackageLifecycle};
use crate::runtime::{enter_header, header_from_raw_arg, with_package_shared};
use crate::test_support::{FakeBindings, stubs};
use crate::types::{FirmwareFault, FirmwareFaultId};
use crate::{
    Firmware, FirmwareEffects, NoAppDataReply, PackageStartContext, PackageStartError, PayloadInit,
    VescPackage,
};
use core::ffi::c_void;
use core::sync::atomic::{AtomicUsize, Ordering};
use rstest::rstest;
use std::sync::{Mutex, PoisonError};
use std::time::Duration;
use vescpkg_rs_sys::{ExtensionHandler, LbmValue, LibInfo, NativeImage};

static LIFECYCLE_TEST_LOCK: Mutex<()> = Mutex::new(());
static LIFECYCLE_SHARED_DROPS: AtomicUsize = AtomicUsize::new(0);

unsafe extern "C" fn stub_handler(_args: *mut u32, _count: u32) -> u32 {
    0
}

struct NumericBindings {
    encoded: LbmValue,
    decoded: i32,
    decoded_float: f32,
}

impl LbmBindings for NumericBindings {
    unsafe fn add_extension(
        &self,
        _name: *const core::ffi::c_char,
        _handler: ExtensionHandler,
    ) -> bool {
        unreachable!("numeric conversion does not register extensions")
    }

    unsafe fn is_number(&self, value: LbmValue) -> bool {
        value == self.encoded
    }

    unsafe fn decode_i32(&self, value: LbmValue) -> i32 {
        assert_eq!(value, self.encoded);
        self.decoded
    }

    unsafe fn decode_f32(&self, value: LbmValue) -> f32 {
        assert_eq!(value, self.encoded);
        self.decoded_float
    }
}

const EXT_HOST_TEST_PROBE_NAME: crate::ExtensionName = crate::extension_name!("ext-c-probe-v12");

fn handler_at_offset(offset: usize) -> ExtensionHandler {
    // SAFETY: host test synthesizes a non-zero synthetic offset for `NativeImage`
    // resolution tests and never invokes the resulting function pointer.
    unsafe { core::mem::transmute(offset) }
}

#[derive(Clone, Copy)]
enum RegistrationMode {
    Accept,
    Reject,
}

#[rstest]
#[case::firmware_reject(
    crate::extension_name!("ext-rust-reject"),
    RegistrationMode::Reject,
    1_usize
)]
#[case::success(
    crate::extension_name!("ext-rust-ok"),
    RegistrationMode::Accept,
    1_usize
)]
fn register_extension_reports_outcome(
    #[case] name: crate::ExtensionName,
    #[case] mode: RegistrationMode,
    #[case] expected_add_calls: usize,
) {
    let bindings = match mode {
        RegistrationMode::Reject => FakeBindings::rejecting(),
        RegistrationMode::Accept => FakeBindings::new(),
    };
    let lifecycle = PackageLifecycle::new(&bindings);
    let descriptor = ExtensionDescriptor::from_handler(name, stub_handler);

    let result = lifecycle.register_extension(descriptor);

    match mode {
        RegistrationMode::Reject => {
            assert_eq!(result, Err(ExtensionRegistrationError::FirmwareRejected));
        }
        RegistrationMode::Accept => assert_eq!(result, Ok(())),
    }
    assert_eq!(bindings.add_calls.get(), expected_add_calls);
}

#[rstest]
#[case::resolve_handler_offset(
    crate::extension_name!("ext-test"),
    0x31_usize,
    0x2000_u32,
    RegistrationMode::Accept,
    true,
    0x2031_usize
)]
#[case::preserve_loaded_handler(
    crate::extension_name!("ext-loaded"),
    0x2031_usize,
    0x2000_u32,
    RegistrationMode::Accept,
    true,
    0x2031_usize
)]
#[case::firmware_reject(
    crate::extension_name!("ext-c-probe-v12"),
    0_usize,
    0x2000_u32,
    RegistrationMode::Reject,
    false,
    0_usize
)]
fn register_extension_from_image_reports_outcome(
    #[case] name: crate::ExtensionName,
    #[case] handler_address: usize,
    #[case] base_addr: u32,
    #[case] mode: RegistrationMode,
    #[case] check_registered_pointers: bool,
    #[case] expected_last_handler: usize,
) {
    let bindings = match mode {
        RegistrationMode::Reject => FakeBindings::rejecting(),
        RegistrationMode::Accept => FakeBindings::new(),
    };
    let lifecycle = PackageLifecycle::new(&bindings);
    let handler = if handler_address == 0 {
        stubs::extension_handler
    } else {
        handler_at_offset(handler_address)
    };
    let descriptor = ExtensionDescriptor::from_handler(name, handler);
    let info = LibInfo {
        stop_fun: None,
        arg: core::ptr::null_mut(),
        base_addr,
    };

    let image = NativeImage::from_info(&info);
    // SAFETY: test metadata models a loaded image that owns the extension handler.
    let result = unsafe { lifecycle.register_extension_from_image(image, descriptor) };

    match mode {
        RegistrationMode::Accept => assert_eq!(result, Ok(())),
        RegistrationMode::Reject => {
            assert_eq!(result, Err(ExtensionRegistrationError::FirmwareRejected));
            assert_eq!(bindings.add_calls.get(), 1);
        }
    }
    if check_registered_pointers {
        assert_eq!(bindings.last_name.get(), name.as_cstr().as_ptr() as usize);
        assert_eq!(bindings.last_handler.get(), expected_last_handler);
    }
}

#[test]
fn lbm_api_registers_extensions_through_bindings() {
    let api = LbmApi::new(FakeBindings::new());

    assert_eq!(
        api.register_extension(crate::extension_name!("ext-rust-add"), stub_handler),
        Ok(())
    );
}

#[test]
fn lbm_api_converts_only_firmware_numeric_values_to_i32() {
    let encoded = LbmValue(0x2800_0001);
    let api = LbmApi::new(NumericBindings {
        encoded,
        decoded: i32::MAX,
        decoded_float: 4.25,
    });

    assert_eq!(api.decode_number_as_i32(encoded), Some(i32::MAX));
    assert_eq!(api.decode_number_as_i32(LbmValue(0)), None);
    assert_eq!(api.decode_number_as_i32(LbmValue(1)), None);
}

#[test]
fn lbm_api_converts_only_firmware_numeric_values_to_f32() {
    let encoded = LbmValue(0x2800_0001);
    let api = LbmApi::new(NumericBindings {
        encoded,
        decoded: i32::MAX,
        decoded_float: 4.25,
    });

    assert_eq!(api.decode_number_as_f32(encoded), Some(4.25));
    assert_eq!(api.decode_number_as_f32(LbmValue(0)), None);
    assert_eq!(api.decode_number_as_f32(LbmValue(1)), None);
}

#[test]
fn firmware_fault_maps_known_none_and_unknown_raw_values() {
    assert_eq!(FirmwareFault::from_raw_code(0), FirmwareFault::None);
    assert_eq!(
        FirmwareFault::from_raw_code(5),
        FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet)
    );
    assert_eq!(
        FirmwareFaultId::OverTemperatureFet.wire_code().wire_code(),
        5
    );
    assert_eq!(FirmwareFault::from_raw_code(-1), FirmwareFault::Unknown);
    for (code, fault) in [
        (28, FirmwareFaultId::EncoderFault),
        (29, FirmwareFaultId::LowVoltageOutputFault),
        (30, FirmwareFaultId::EncoderSlip),
        (31, FirmwareFaultId::Overspeed),
        (32, FirmwareFaultId::Underspeed),
        (33, FirmwareFaultId::AbsoluteOverspeed),
    ] {
        assert_eq!(
            FirmwareFault::from_raw_code(code),
            FirmwareFault::Active(fault)
        );
        assert_eq!(fault.wire_code().wire_code(), code as u8);
    }
    assert_eq!(FirmwareFault::from_raw_code(256), FirmwareFault::Unknown);
}

#[test]
fn register_extensions_from_image_registers_each_descriptor() {
    let bindings = FakeBindings::new();
    let lifecycle = PackageLifecycle::new(&bindings);
    let image = NativeImage::new(0x2000);
    let first =
        ExtensionDescriptor::from_handler(crate::extension_name!("ext-rust-a"), stub_handler);
    let second =
        ExtensionDescriptor::from_handler(crate::extension_name!("ext-rust-b"), stub_handler);

    assert_eq!(
        // SAFETY: `FakeBindings` records resolved addresses without invoking them.
        unsafe { lifecycle.register_extensions_from_image(image, [first, second]) },
        crate::ExtensionRegistration::new(2, 2)
    );
    assert_eq!(bindings.add_calls.get(), 2);
}

#[test]
fn extension_batch_reports_partial_registration_without_short_circuiting() {
    let bindings = FakeBindings::with_add_results([true, false]);
    let lifecycle = PackageLifecycle::new(&bindings);
    let image = NativeImage::new(0x2000);
    let first =
        ExtensionDescriptor::from_handler(crate::extension_name!("ext-rust-a"), stub_handler);
    let second =
        ExtensionDescriptor::from_handler(crate::extension_name!("ext-rust-b"), stub_handler);

    // SAFETY: `FakeBindings` records resolved addresses without invoking them.
    let registration = unsafe { lifecycle.register_extensions_from_image(image, [first, second]) };

    assert_eq!(registration, crate::ExtensionRegistration::new(2, 1));
    assert_eq!(bindings.add_calls.get(), 2);
}

#[test]
fn registers_an_extension_through_the_lifecycle_helper() {
    let bindings = FakeBindings::new();
    let lifecycle = PackageLifecycle::new(&bindings);
    let descriptor =
        ExtensionDescriptor::from_handler(EXT_HOST_TEST_PROBE_NAME, stubs::extension_handler);
    let info = LibInfo {
        stop_fun: None,
        arg: core::ptr::null_mut(),
        base_addr: 0x2000,
    };

    let image = NativeImage::from_info(&info);
    assert_eq!(
        // SAFETY: `FakeBindings` records the resolved handler without invoking it.
        unsafe { lifecycle.register_extension_from_image(image, descriptor) },
        Ok(())
    );
    assert_eq!(bindings.add_calls.get(), 1);
    assert_eq!(
        EXT_HOST_TEST_PROBE_NAME.as_cstr().to_bytes_with_nul(),
        b"ext-c-probe-v12\0"
    );
}

struct LifecycleShared {
    value: u32,
}

impl Drop for LifecycleShared {
    fn drop(&mut self) {
        LIFECYCLE_SHARED_DROPS.fetch_add(1, Ordering::AcqRel);
    }
}

struct LifecyclePackage;

impl VescPackage for LifecyclePackage {
    type Shared = LifecycleShared;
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
        payload.write_shared(LifecycleShared { value: 42 });
        Ok(())
    }

    fn start(_ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        Ok(())
    }
}

struct FailingStartPackage;

impl VescPackage for FailingStartPackage {
    type Shared = LifecycleShared;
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
        payload.write_shared(LifecycleShared { value: 7 });
        Ok(())
    }

    fn start(_ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        Err(PackageStartError::LoaderUnavailable)
    }
}

fn empty_loader() -> LibInfo {
    LibInfo {
        stop_fun: None,
        arg: core::ptr::null_mut(),
        base_addr: 0,
    }
}

fn start_lifecycle_package<P: VescPackage>(info: &mut LibInfo) -> bool {
    // SAFETY: `info` is live, exclusively borrowed loader metadata for this startup.
    unsafe {
        run_package_init::<P>(
            core::ptr::from_mut(info).cast(),
            PackageTrampolines {
                imu_read: None,
                app_data: None,
                custom_config_get: None,
                custom_config_set: None,
                custom_config_xml: None,
            },
        )
    }
}

#[test]
fn stop_waits_for_admitted_callers_and_rejects_new_ones_while_draining() {
    let _lock = LIFECYCLE_TEST_LOCK
        .lock()
        .unwrap_or_else(PoisonError::into_inner);
    crate::runtime::reset_host_slot_registry_for_test();
    LIFECYCLE_SHARED_DROPS.store(0, Ordering::SeqCst);
    let mut info = empty_loader();
    assert!(start_lifecycle_package::<LifecyclePackage>(&mut info));

    let header = header_from_raw_arg(info.arg).expect("running header is retained");
    assert_eq!(
        with_package_shared::<LifecyclePackage, _>(header, |shared, _| shared.value),
        Some(42)
    );

    let entry = enter_header(header).expect("running package admits callers");
    let stop = info.stop_fun.expect("stop hook installed");
    let arg = info.arg.expose_provenance();
    let stopper = std::thread::spawn(move || {
        // SAFETY: `stop` and `arg` were published by `run_package_init` for this package.
        unsafe { stop(core::ptr::with_exposed_provenance_mut::<c_void>(arg)) };
    });

    std::thread::sleep(Duration::from_millis(20));
    assert!(
        !stopper.is_finished(),
        "stop must drain the admitted caller before taking the payload"
    );
    assert!(enter_header(header).is_none());
    assert!(with_package_shared::<LifecyclePackage, _>(header, |_, _| ()).is_none());
    assert_eq!(LIFECYCLE_SHARED_DROPS.load(Ordering::SeqCst), 0);

    drop(entry);
    stopper
        .join()
        .expect("stop completes after the admitted caller leaves");
    assert_eq!(LIFECYCLE_SHARED_DROPS.load(Ordering::SeqCst), 1);
    assert!(enter_header(header).is_none());
}

#[test]
fn repeated_stop_after_the_first_completes_is_a_no_op() {
    let _lock = LIFECYCLE_TEST_LOCK
        .lock()
        .unwrap_or_else(PoisonError::into_inner);
    crate::runtime::reset_host_slot_registry_for_test();
    LIFECYCLE_SHARED_DROPS.store(0, Ordering::SeqCst);
    let mut info = empty_loader();
    assert!(start_lifecycle_package::<LifecyclePackage>(&mut info));

    let stop = info.stop_fun.expect("stop hook installed");
    // SAFETY: `stop` and `arg` were published by `run_package_init` for this package.
    unsafe {
        stop(info.arg);
        stop(info.arg);
    }

    assert_eq!(LIFECYCLE_SHARED_DROPS.load(Ordering::SeqCst), 1);
}

#[test]
fn failed_start_leaves_a_stopped_tombstone_and_no_stop_hook() {
    let _lock = LIFECYCLE_TEST_LOCK
        .lock()
        .unwrap_or_else(PoisonError::into_inner);
    crate::runtime::reset_host_slot_registry_for_test();
    LIFECYCLE_SHARED_DROPS.store(0, Ordering::SeqCst);
    let mut info = empty_loader();

    assert!(!start_lifecycle_package::<FailingStartPackage>(&mut info));

    assert!(info.stop_fun.is_none());
    assert_eq!(LIFECYCLE_SHARED_DROPS.load(Ordering::SeqCst), 1);
    let header = header_from_raw_arg(info.arg).expect("failed start keeps a stopped tombstone");
    assert!(enter_header(header).is_none());
    assert!(with_package_shared::<FailingStartPackage, _>(header, |_, _| ()).is_none());
}
