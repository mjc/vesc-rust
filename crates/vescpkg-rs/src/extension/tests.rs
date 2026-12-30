use super::{LispArgs, LispValue};
use core::sync::atomic::{AtomicU32, Ordering};

#[derive(Debug, Default)]
struct Shared {
    calls: AtomicU32,
}

struct TestExtension;

struct IntegerExtension;

struct EchoIntegerExtension;

impl super::LbmExtension<Shared> for TestExtension {
    fn call(shared: &Shared, args: LispArgs<'_>, lock: &mut crate::NoSlowIo) -> LispValue {
        let _ = (args, lock);
        shared.calls.fetch_add(1, Ordering::Relaxed);
        LispValue::true_value()
    }
}

impl super::LbmExtension for IntegerExtension {
    fn call(_shared: &(), _args: LispArgs<'_>, _lock: &mut crate::NoSlowIo) -> LispValue {
        LispValue::try_from(42).unwrap()
    }
}

impl super::LbmExtension for EchoIntegerExtension {
    fn call(_shared: &(), args: LispArgs<'_>, _lock: &mut crate::NoSlowIo) -> LispValue {
        args.get(0)
            .and_then(LispValue::decode_i32_exact)
            .and_then(|value| LispValue::try_from(value).ok())
            .unwrap_or_else(LispValue::nil)
    }
}

#[test]
fn lock_free_lbm_extension_reads_shared_state_by_reference() {
    let shared = Shared::default();
    let mut lock = crate::NoSlowIo::new();

    assert_eq!(
        <TestExtension as super::LbmExtension<Shared>>::call(&shared, LispArgs::empty(), &mut lock),
        LispValue::true_value()
    );
    assert_eq!(
        <TestExtension as super::LbmExtension<Shared>>::call(&shared, LispArgs::empty(), &mut lock),
        LispValue::true_value()
    );
    assert_eq!(shared.calls.load(Ordering::Relaxed), 2);
}

#[test]
fn typed_lisp_integer_keeps_device_encoding_inside_the_sdk() {
    assert_eq!(
        // SAFETY: `arg_count == 0` so the handler does not dereference null `args`.
        unsafe { super::lbm_extension_handler::<IntegerExtension>(core::ptr::null_mut(), 0) },
        super::encode_integer(42),
    );
}

#[test]
fn typed_lisp_integer_rejects_values_outside_the_immediate_payload() {
    assert!(LispValue::try_from(super::LBM_INT_MIN).is_ok());
    assert!(LispValue::try_from(super::LBM_INT_MAX).is_ok());
    assert!(LispValue::try_from(super::LBM_INT_MIN - 1).is_err());
    assert!(LispValue::try_from(super::LBM_INT_MAX + 1).is_err());
}

#[test]
fn typed_lisp_args_decode_device_integer_encoding() {
    let mut args = [super::encode_integer(37)];
    assert_eq!(
        // SAFETY: `args` points to `args.len()` live `u32` values for this call.
        unsafe {
            super::lbm_extension_handler::<EchoIntegerExtension>(
                args.as_mut_ptr().cast(),
                u32::try_from(args.len()).unwrap_or(u32::MAX),
            )
        },
        super::encode_integer(37),
    );
}

#[test]
fn typed_lisp_args_reject_non_integer_values() {
    let mut values = [0_u32];
    let args = super::LispArgs::from_raw(
        values.as_mut_ptr(),
        u32::try_from(values.len()).unwrap_or(u32::MAX),
    )
    .expect("valid arguments");

    assert_eq!(args.get(0).and_then(LispValue::decode_i32_exact), None);
}

#[test]
fn typed_lisp_args_iterate_without_exposing_firmware_storage() {
    let mut values = [super::encode_integer(7), super::encode_integer(-3)];
    let args = super::LispArgs::from_raw(values.as_mut_ptr(), values.len() as u32)
        .expect("valid arguments");

    let mut iter = args.iter().map(LispValue::decode_i32_exact);
    assert_eq!(iter.next(), Some(Some(7)));
    assert_eq!(iter.next(), Some(Some(-3)));
    assert_eq!(iter.next(), None);
}

#[test]
fn extension_handlers_return_canonical_nil_for_invalid_arguments() {
    let nil = LispValue::nil().raw().0;

    assert_eq!(
        // SAFETY: `lbm_extension_handler` rejects null non-empty `args` without dereferencing.
        unsafe { super::lbm_extension_handler::<EchoIntegerExtension>(core::ptr::null_mut(), 1) },
        nil
    );
}

#[test]
fn stateless_extension_descriptor_invokes_plain_function_and_closure() {
    fn add_one(args: LispArgs<'_>) -> LispValue {
        args.get(0)
            .and_then(LispValue::decode_i32_exact)
            .and_then(|value| value.checked_add(1))
            .and_then(|value| LispValue::try_from(value).ok())
            .unwrap_or_else(LispValue::error_value)
    }

    let fn_desc: super::ExtensionDescriptor =
        super::ExtensionDescriptor::stateless(crate::extension_name!("ext-fn"), add_one);
    let closure_desc: super::ExtensionDescriptor =
        super::ExtensionDescriptor::stateless(crate::extension_name!("ext-closure"), |args| {
            if args.is_empty() {
                LispValue::true_value()
            } else {
                LispValue::nil()
            }
        });

    let mut arg = [super::encode_integer(41)];
    assert_eq!(
        // SAFETY: `arg` points to 1 live `u32` value for this call.
        unsafe { (fn_desc.handler())(arg.as_mut_ptr(), 1) },
        super::encode_integer(42)
    );
    assert_eq!(
        // SAFETY: the handler rejects null non-empty `args` without dereferencing.
        unsafe { (fn_desc.handler())(core::ptr::null_mut(), 1) },
        LispValue::nil().raw().0
    );
    assert_eq!(
        // SAFETY: `arg_count == 0` so the handler does not dereference null `args`.
        unsafe { (closure_desc.handler())(core::ptr::null_mut(), 0) },
        super::LBM_TRUE
    );
}

#[test]
fn extension_name_exposes_rust_text_without_abi_terminator() {
    let name = crate::extension_name!("ext-example");

    assert_eq!(name.as_str(), "ext-example");
    assert_eq!(
        super::ExtensionName::__from_terminated("ext-example\0").map(super::ExtensionName::as_str),
        Some("ext-example")
    );
    assert!(super::ExtensionName::__from_terminated("ext-example").is_none());
    assert!(super::ExtensionName::__from_terminated("ext\0-example\0").is_none());
}

#[test]
fn infallible_conversions_and_tuple_codecs_round_trip() {
    assert_eq!(LispValue::from(true), LispValue::true_value());
    assert_eq!(LispValue::from(false), LispValue::nil());
    assert_eq!(LispValue::from(-320_i16).decode_i32_exact(), Some(-320));
    assert_eq!(LispValue::from(65_000_u16).decode_u32_exact(), Some(65_000));
    assert_eq!(
        LispValue::try_from_immediate_i28(42),
        Ok(LispValue::from(42_i16))
    );
    assert!(LispValue::try_from_immediate_i28(super::LBM_INT_MAX + 1).is_err());

    let mut raw = [
        super::LBM_TRUE,
        0_u32,
        super::LBM_TRUE,
        0_u32,
        super::LBM_TRUE,
        0_u32,
        super::LBM_TRUE,
    ];
    let args = super::LispArgs::from_raw(raw.as_mut_ptr(), raw.len() as u32).unwrap();
    assert_eq!(args.extract::<(bool, bool)>(), None);
    assert_eq!(
        args.extract_prefix::<(bool, bool, bool, bool, bool, bool)>(),
        Some((true, false, true, false, true, false))
    );
    assert_eq!(
        args.extract::<(bool, bool, bool, bool, bool, bool, LispValue)>(),
        Some((
            true,
            false,
            true,
            false,
            true,
            false,
            LispValue::true_value()
        ))
    );
    assert_eq!(LispArgs::empty().extract::<()>(), Some(()));
    assert_eq!(args.extract_prefix::<()>(), Some(()));
}

#[test]
fn lock_free_shared_closure_reads_shared_state_without_locking() {
    fn bump(shared: &Shared, args: LispArgs<'_>, lock: &mut crate::NoSlowIo) -> LispValue {
        let _ = lock;
        let delta = args
            .extract::<(LispValue,)>()
            .and_then(|(value,)| value.decode_u32_exact())
            .unwrap_or(1);
        let calls = shared.calls.fetch_add(delta, Ordering::Relaxed) + delta;
        LispValue::from(u16::try_from(calls).unwrap_or(u16::MAX))
    }

    let shared = Shared::default();
    let mut lock = crate::NoSlowIo::new();
    let mut arg = [super::encode_integer(4)];
    let args = LispArgs::from_raw(arg.as_mut_ptr(), 1).expect("valid arguments");

    assert_eq!(bump(&shared, args, &mut lock), LispValue::from(4_u16));
    assert_eq!(shared.calls.load(Ordering::Relaxed), 4);
}
