use core::ffi::c_void;
use core::ptr;
use core::ptr::NonNull;

use vescpkg_rs_sys::LibInfo;

use super::app_data::*;
use super::custom_config::*;
use super::*;

#[test]
fn native_handler_resolution_accepts_offsets_and_loaded_addresses() {
    let info = LibInfo {
        stop_fun: None,
        arg: ptr::null_mut(),
        base_addr: 0x2000,
    };

    assert_eq!(resolve_native_handler_addr(&info, 0xb1), 0x20b1);
    assert_eq!(resolve_native_handler_addr(&info, 0x20b1), 0x20b1);
}

#[test]
fn package_state_returns_none_without_firmware_arg() {
    struct State;

    let bindings = crate::test_support::FakeAppDataBindings::new();
    let prog_addr = crate::PackageProgramAddress::new(0x2000);

    assert!(
        // SAFETY: `FakeAppDataBindings` returns `None` for unset ARG slots.
        unsafe { crate::bindings::AppDataBindings::arg_state_ptr::<State>(&bindings, prog_addr) }
            .is_none()
    );
}

#[test]
fn package_state_mutates_firmware_arg_state() {
    #[derive(Debug, PartialEq, Eq)]
    struct State {
        value: u32,
    }

    let bindings = crate::test_support::FakeAppDataBindings::new();
    let prog_addr = crate::PackageProgramAddress::new(0x2000);
    let mut state = State { value: 7 };
    bindings
        .app_data_arg
        .set(ptr::from_mut(&mut state).cast::<c_void>() as usize);

    // SAFETY: `app_data_arg` points to the live local `state` for this test.
    let mut state_ptr =
        unsafe { crate::bindings::AppDataBindings::arg_state_ptr::<State>(&bindings, prog_addr) }
            .expect("state");
    // SAFETY: `state` is exclusively owned by this test and not aliased here.
    unsafe { state_ptr.as_mut() }.value = 9;

    assert_eq!(state, State { value: 9 });
}

#[test]
fn package_arg_contract_matches_vesc_prog_addr_lookup() {
    #[derive(Debug, PartialEq, Eq)]
    struct State {
        value: u32,
    }

    struct FirmwareArgLookup {
        loaded_prog_addr: crate::PackageProgramAddress,
        arg: core::cell::Cell<usize>,
    }

    impl crate::bindings::AppDataBindings for FirmwareArgLookup {
        unsafe fn set_app_data_handler(&self, _handler: vescpkg_rs_sys::AppDataHandler) -> bool {
            true
        }

        unsafe fn clear_app_data_handler(&self) -> bool {
            true
        }

        fn system_time_ticks(&self) -> u32 {
            0
        }

        fn system_time_seconds(&self) -> f32 {
            0.0
        }

        fn timestamp_age_seconds(&self, _timestamp: u32) -> f32 {
            0.0
        }

        fn timer_time_now(&self) -> u32 {
            0
        }

        fn timer_seconds_elapsed_since(&self, _timestamp: u32) -> f32 {
            0.0
        }

        fn arg(&self, prog_addr: crate::PackageProgramAddress) -> Option<crate::PackageArgument> {
            // C map: firmware's `lib_get_arg` searches loaded libraries by
            // `base_addr == prog_addr` and returns the matching `arg` slot at
            // `third_party/vesc/lispBM/lispif_c_lib.c:152-158`.
            (prog_addr == self.loaded_prog_addr)
                .then_some(self.arg.get() as *mut c_void)
                .and_then(core::ptr::NonNull::new)
                .map(crate::PackageArgument::new)
        }

        unsafe fn send_app_data(&self, _data: *const u8, _len: u32) {}
    }

    // C map: native package startup is called with `loaded_libs[i]`, whose
    // `base_addr` was set from the package image address at
    // `third_party/vesc/lispBM/lispif_c_lib.c:1093-1100`.
    let program = crate::PackageProgramAddress::new(0x2000);
    let mut info = LibInfo {
        stop_fun: None,
        arg: ptr::null_mut(),
        base_addr: program.get(),
    };
    let mut state = State { value: 7 };

    info.arg = core::ptr::from_mut(&mut state).cast();

    let bindings = FirmwareArgLookup {
        loaded_prog_addr: crate::PackageProgramAddress::new(info.base_addr),
        arg: core::cell::Cell::new(info.arg as usize),
    };

    // C map: `PROG_ADDR` is `((uint32_t)&prog_ptr)` and `ARG` is
    // `*VESC_IF->get_arg(PROG_ADDR)` at
    // `third_party/vesc_pkg_lib/vesc_c_if.h:697-700`. The Rust SDK keeps
    // that address/pointer plumbing typed as `PackageProgramAddress`,
    // `PackageArgument`, and finally package-owned `State`.
    assert!(
        // SAFETY: mismatched `prog_addr` returns `None` from `FirmwareArgLookup`.
        unsafe {
            crate::bindings::AppDataBindings::arg_state_ptr::<State>(
                &bindings,
                crate::PackageProgramAddress::new(0x2004),
            )
        }
        .is_none()
    );
    // SAFETY: `FirmwareArgLookup` returns the live local `state` pointer for `program`.
    let mut state_ptr =
        unsafe { crate::bindings::AppDataBindings::arg_state_ptr::<State>(&bindings, program) }
            .expect("package ARG state");
    // SAFETY: `state` is exclusively owned by this test and not aliased here.
    unsafe { state_ptr.as_mut() }.value = 9;

    assert_eq!(state, State { value: 9 });
}

#[test]
fn custom_config_get_buffer_writes_payload_bytes() {
    let mut buffer = [0_u8; 3];
    // SAFETY: `buffer` is an exclusively owned 3-byte array live for `output`.
    let mut output = unsafe { CustomConfigGetBuffer::new(buffer.as_mut_ptr(), buffer.len()) }
        .expect("config output");

    assert_eq!(output.write(b"abc"), 3);
    assert_eq!(&buffer, b"abc");
    // SAFETY: null pointer is explicitly rejected without dereferencing.
    assert!(unsafe { CustomConfigGetBuffer::new(ptr::null_mut(), 3) }.is_none());
}

#[test]
fn firmware_packet_and_array_helpers_reject_null() {
    // SAFETY: zero-length `lbm_args` returns an empty slice without dereferencing null.
    assert_eq!(unsafe { lbm_args(ptr::null_mut(), 0) }, Some(&[][..]));
    // SAFETY: null non-empty `lbm_args` returns `None` without dereferencing.
    assert!(unsafe { lbm_args(ptr::null_mut(), 1) }.is_none());
    // SAFETY: null `firmware_array` returns `None` without dereferencing.
    assert!(unsafe { firmware_array::<f32, 3>(ptr::null()) }.is_none());

    let values = [1.0_f32, 2.0, 3.0];
    assert_eq!(
        // SAFETY: `values` points to 3 initialized `f32` elements.
        unsafe { firmware_array::<f32, 3>(values.as_ptr()) },
        Some(values)
    );
}

#[test]
fn app_data_packet_accepts_empty_packet() {
    // SAFETY: zero-length packet returns an empty slice without dereferencing null.
    let packet = unsafe { app_data_packet(ptr::null_mut(), 0) }.expect("empty packet is valid");

    assert_eq!(packet.as_bytes(), []);
}

#[test]
fn app_data_packet_accepts_nonempty_packet() {
    let mut bytes = [3_u8, 1, 4];
    // SAFETY: `bytes` points to 3 readable bytes live for `packet`.
    let packet = unsafe {
        app_data_packet(
            bytes.as_mut_ptr(),
            u32::try_from(bytes.len()).unwrap_or(u32::MAX),
        )
    }
    .expect("valid packet");

    assert_eq!(packet.as_bytes(), &[3, 1, 4]);
}

#[test]
fn app_data_packet_rejects_null_nonempty_packet() {
    // SAFETY: null non-empty packet returns `None` without dereferencing.
    assert!(unsafe { app_data_packet(ptr::null_mut(), 3) }.is_none());
}

fn initialized_buffer<const CAP: usize>() -> AppDataReplyBuffer<CAP> {
    let mut slot = core::mem::MaybeUninit::<AppDataReplyBuffer<CAP>>::uninit();
    // SAFETY: `slot` is valid, aligned, writable storage for one `AppDataReplyBuffer<CAP>`.
    unsafe { AppDataReplyBuffer::<CAP>::init_in_place(slot.as_mut_ptr()) };
    // SAFETY: `init_in_place` initialized every field of `slot`.
    unsafe { slot.assume_init() }
}

#[test]
fn no_app_data_reply_is_zero_sized_and_never_stages() {
    let mut storage = NoAppDataReply;

    assert_eq!(core::mem::size_of::<NoAppDataReply>(), 0);
    assert_eq!(NoAppDataReply::CAPACITY, 0);
    assert_eq!(storage.as_mut_slice(), []);
    storage.set_staged_len(0);
    assert_eq!(storage.staged_len(), None);
    assert!(storage.staged_bytes().is_none());
    assert_eq!(run_app_data(&mut EchoHandler, &(), &[1], &mut []), None);
}

#[test]
fn app_data_reply_buffer_starts_zeroed_and_stages_within_capacity() {
    let mut storage = initialized_buffer::<64>();

    assert_eq!(AppDataReplyBuffer::<64>::CAPACITY, 64);
    assert!(storage.as_mut_slice().iter().all(|byte| *byte == 0));
    assert!(storage.staged_bytes().is_none());
    {
        let mut reply = AppDataReply::new(storage.as_mut_slice());
        assert_eq!(reply.capacity(), 64);
        assert_eq!(reply.write_bytes(&[101, 31, 4, 2]), Ok(()));
        assert_eq!(reply.staged_bytes(), Some(&[101, 31, 4, 2][..]));
        assert_eq!(
            reply.write_bytes(&[0; 65]),
            Err(AppDataReplyError::PayloadTooLarge)
        );
        assert_eq!(reply.staged_bytes(), None);
    }
    storage.set_staged_len(4);
    assert_eq!(storage.staged_len(), Some(4));
    assert_eq!(storage.staged_bytes(), Some(&[101, 31, 4, 2][..]));
    storage.clear();
    assert!(storage.staged_bytes().is_none());
}

#[test]
fn app_data_reply_buffer_accepts_the_full_vesc_payload() {
    let mut storage = initialized_buffer::<MAX_APP_DATA_PAYLOAD_LEN>();
    assert_eq!(
        AppDataReplyBuffer::<MAX_APP_DATA_PAYLOAD_LEN>::CAPACITY,
        MAX_APP_DATA_PAYLOAD_LEN
    );

    let mut reply = AppDataReply::new(storage.as_mut_slice());
    assert_eq!(reply.write_bytes(&[7; MAX_APP_DATA_PAYLOAD_LEN]), Ok(()));
    assert_eq!(reply.staged_bytes().map(<[u8]>::len), Some(511));
    assert_eq!(
        reply.write_bytes(&[0; 512]),
        Err(AppDataReplyError::PayloadTooLarge)
    );
}

#[test]
fn app_data_reply_copies_callback_local_bytes() {
    let mut out = [0_u8; 8];
    let mut callback_local = [101, 31, 4, 2];

    {
        let mut reply = AppDataReply::new(&mut out);
        assert_eq!(reply.write_bytes(&callback_local), Ok(()));
    }
    callback_local.fill(0);

    assert_eq!(&out[..4], &[101, 31, 4, 2]);
}

#[test]
fn app_data_reply_enforces_its_capacity() {
    let mut out = [0_u8; 4];
    let mut reply = AppDataReply::new(&mut out);

    assert_eq!(reply.capacity(), 4);
    assert_eq!(reply.write_bytes(&[1, 2, 3, 4]), Ok(()));
    assert_eq!(
        reply.write_bytes(&[0; 5]),
        Err(AppDataReplyError::PayloadTooLarge)
    );
    assert_eq!(reply.staged_bytes(), None);
}

#[test]
fn app_data_reply_write_with_scratch_stages_bounded_lengths() {
    let mut out = [0_u8; 4];
    let mut reply = AppDataReply::new(&mut out);

    assert_eq!(reply.write_with_scratch(|_| Ok(0)), Ok(()));
    assert_eq!(reply.staged_bytes(), Some(&[][..]));
    assert_eq!(
        reply.write_with_scratch(|_| Err(AppDataReplyError::PayloadTooLarge)),
        Err(AppDataReplyError::PayloadTooLarge)
    );
    assert_eq!(reply.staged_bytes(), None);
    assert_eq!(
        reply.write_with_scratch(|_| Ok(5)),
        Err(AppDataReplyError::SliceOutOfBounds)
    );
    assert_eq!(
        reply.write_with_scratch(|scratch| {
            scratch[..3].copy_from_slice(&[7, 8, 9]);
            Ok(3)
        }),
        Ok(())
    );
    assert_eq!(reply.staged_bytes(), Some(&[7, 8, 9][..]));
}

#[test]
fn app_data_reply_write_with_packet_writer_stages_and_detects_overflow() {
    let mut out = [0_u8; 16];
    let mut reply = AppDataReply::new(&mut out);

    assert_eq!(
        reply.write_with(|writer| {
            assert!(writer.push_u8(101));
            let count_idx = writer.len();
            assert!(writer.push_u8(0));
            assert!(writer.push_u32_be(0x0102_0304));
            assert!(writer.set_u8(count_idx, 9));
        }),
        Ok(())
    );
    assert_eq!(reply.staged_bytes(), Some(&[101, 9, 1, 2, 3, 4][..]));

    assert_eq!(
        reply.write_with(|writer| {
            assert!(writer.extend_from_slice(&[1; 16]));
            assert!(!writer.push_u8(2));
        }),
        Err(AppDataReplyError::PayloadTooLarge)
    );
    assert_eq!(reply.staged_bytes(), None);
}

struct EchoHandler;

impl<S: Send + Sync + 'static> AppDataHandler<S> for EchoHandler {
    fn handle(
        &mut self,
        _shared: &S,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
        _fw: &crate::Firmware,
        _io: &mut crate::FirmwareEffects,
    ) {
        let _ = reply.write_bytes(packet.as_bytes());
    }
}

struct PrefixHandler;

impl AppDataHandler<[u8; 2]> for PrefixHandler {
    fn handle(
        &mut self,
        shared: &[u8; 2],
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
        _fw: &crate::Firmware,
        _io: &mut crate::FirmwareEffects,
    ) {
        let _ = reply.write_with(|writer| {
            writer.extend_from_slice(shared);
            writer.extend_from_slice(packet.as_bytes());
        });
    }
}

fn run_app_data<S, H>(handler: &mut H, shared: &S, packet: &[u8], out: &mut [u8]) -> Option<usize>
where
    S: Send + Sync + 'static,
    H: AppDataHandler<S>,
{
    let fw = crate::Firmware::from_gpio_leases(None);
    let mut io = crate::FirmwareEffects::new();
    let mut reply = AppDataReply::new(out);
    handler.handle(
        shared,
        AppDataPacket::from_bytes(packet),
        &mut reply,
        &fw,
        &mut io,
    );
    reply.staged_bytes().map(<[u8]>::len)
}

#[test]
fn unit_app_data_handler_is_disabled_and_stages_nothing() {
    const { assert!(!<() as AppDataHandler<()>>::ENABLED) };
    assert_eq!(run_app_data(&mut (), &(), &[1, 2], &mut [0_u8; 8]), None);
}

#[test]
fn app_data_handler_stages_packet_bytes_within_capacity() {
    let mut out = [0_u8; 8];

    assert_eq!(
        run_app_data(&mut EchoHandler, &(), &[1, 2, 3], &mut out),
        Some(3)
    );
    assert_eq!(&out[..3], &[1, 2, 3]);
    assert_eq!(run_app_data(&mut EchoHandler, &(), &[9; 9], &mut out), None);
}

#[test]
fn app_data_handler_reads_lock_free_shared_state() {
    let mut out = [0_u8; 8];

    assert_eq!(
        run_app_data(&mut PrefixHandler, &[7, 8], &[1], &mut out),
        Some(3)
    );
    assert_eq!(&out[..3], &[7, 8, 1]);
}

struct TestConfig;

impl CustomConfigHandler<[u8; 5]> for TestConfig {
    const LEN: usize = 5;
    type Error = ();

    fn default_config() -> &'static [u8] {
        &[1, 2, 3, 4, 0]
    }

    fn write_current_config(
        shared: &[u8; 5],
        out: &mut [u8],
        _fw: &crate::Firmware,
        _lock: &mut crate::sync::NoSlowIo,
    ) -> usize {
        out.get_mut(..shared.len()).map_or(0, |dst| {
            dst.copy_from_slice(shared);
            shared.len()
        })
    }

    fn set_config(
        _shared: &[u8; 5],
        bytes: &[u8],
        _fw: &crate::Firmware,
        _io: &mut crate::FirmwareEffects,
    ) -> Result<(), Self::Error> {
        match bytes.first() {
            Some(0) | None => Err(()),
            Some(_) => Ok(()),
        }
    }

    fn config_xml() -> ConfigXml<'static> {
        ConfigXml::new(b"<test/>")
    }
}

#[test]
fn custom_config_handler_writes_defaults_and_current_config() {
    let shared = [1_u8, 2, 3, 4, 9];
    let fw = crate::Firmware::from_gpio_leases(None);
    let mut lock = crate::sync::NoSlowIo::new_for_test();
    let mut out = [0_u8; 5];

    assert_eq!(
        <TestConfig as CustomConfigHandler<[u8; 5]>>::default_config(),
        &[1, 2, 3, 4, 0]
    );
    assert_eq!(
        <TestConfig as CustomConfigHandler<[u8; 5]>>::write_current_config(
            &shared, &mut out, &fw, &mut lock,
        ),
        5
    );
    assert_eq!(out, [1, 2, 3, 4, 9]);
    assert_eq!(
        <TestConfig as CustomConfigHandler<[u8; 5]>>::config_xml().as_bytes(),
        b"<test/>"
    );
}

#[test]
fn custom_config_handler_validates_incoming_bytes_against_shared_state() {
    let shared = [1_u8, 2, 3, 4, 9];
    let fw = crate::Firmware::from_gpio_leases(None);
    let mut io = crate::FirmwareEffects::new();

    assert_eq!(
        <TestConfig as CustomConfigHandler<[u8; 5]>>::set_config(
            &shared,
            &[1, 2, 3, 4, 7],
            &fw,
            &mut io,
        ),
        Ok(())
    );
    assert_eq!(
        <TestConfig as CustomConfigHandler<[u8; 5]>>::set_config(
            &shared,
            &[0, 2, 3, 4, 7],
            &fw,
            &mut io,
        ),
        Err(())
    );
    assert_eq!(
        <TestConfig as CustomConfigHandler<[u8; 5]>>::set_config(&shared, &[], &fw, &mut io),
        Err(())
    );
}

#[test]
fn unit_custom_config_handler_is_disabled_and_empty() {
    let fw = crate::Firmware::from_gpio_leases(None);
    let mut lock = crate::sync::NoSlowIo::new_for_test();
    let mut io = crate::FirmwareEffects::new();

    const { assert!(!<() as CustomConfigHandler<()>>::ENABLED) };
    assert_eq!(<() as CustomConfigHandler<()>>::LEN, 0);
    assert_eq!(<() as CustomConfigHandler<()>>::default_config(), []);
    assert_eq!(
        <() as CustomConfigHandler<()>>::write_current_config(&(), &mut [], &fw, &mut lock),
        0
    );
    assert_eq!(
        <() as CustomConfigHandler<()>>::set_config(&(), &[], &fw, &mut io),
        Ok(())
    );
    assert_eq!(<() as CustomConfigHandler<()>>::config_xml().as_bytes(), []);
}

#[test]
fn borrowed_slice_rejects_lengths_larger_than_isize() {
    let data = NonNull::<u8>::dangling().as_ptr();

    // SAFETY: `len = usize::MAX` is rejected before creating any slice from `data`.
    assert!(unsafe { borrowed_slice(data, usize::MAX) }.is_none());
    // SAFETY: `len = usize::MAX` is rejected before creating any mutable slice.
    assert!(unsafe { mutable_bytes(NonNull::<u8>::dangling().as_ptr(), usize::MAX) }.is_none());
}

#[test]
fn custom_config_xml_out_writes_pointer_and_len() {
    let xml = b"<xml/>";
    let mut out = ptr::null_mut();
    let output = CustomConfigXmlOut::new(&raw mut out).expect("xml output");

    assert_eq!(output.return_xml(ConfigXml::new(xml)), 6);
    assert_eq!(out, xml.as_ptr().cast_mut());
    assert!(CustomConfigXmlOut::new(ptr::null_mut()).is_none());
}
