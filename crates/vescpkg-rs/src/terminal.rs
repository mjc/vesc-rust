//! Exclusive terminal command registration with scoped argument views.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use core::ffi::{CStr, c_char};
use core::marker::PhantomData;
#[cfg(not(target_arch = "arm"))]
use core::sync::atomic::{AtomicBool, Ordering};

#[cfg(target_arch = "arm")]
use crate::runtime::flag_bits;

#[cfg(not(target_arch = "arm"))]
static TERMINAL_OWNED: AtomicBool = AtomicBool::new(false);
#[cfg(not(target_arch = "arm"))]
static TERMINAL_ACTIVE: AtomicBool = AtomicBool::new(false);

#[cfg(not(target_arch = "arm"))]
#[cfg_attr(test, allow(dead_code))]
pub(crate) fn disable_callback_dispatch() {
    TERMINAL_ACTIVE.store(false, Ordering::Release);
}

#[cfg(not(target_arch = "arm"))]
fn is_terminal_active() -> bool {
    TERMINAL_ACTIVE.load(Ordering::Acquire)
}

#[cfg(target_arch = "arm")]
fn is_terminal_active() -> bool {
    crate::runtime::current_callback_flags()
        .is_some_and(|flags| flags.is_set(flag_bits::TERMINAL_ACTIVE))
}

fn resolved_callback<H: TerminalHandler>() -> unsafe extern "C" fn(i32, *mut *const c_char) {
    #[cfg(all(not(test), target_arch = "arm"))]
    {
        crate::__vescpkg_sym_image_offset!(callback::<H>);
        let raw_address = callback::<H> as *const () as usize;
        let resolved = crate::runtime::current_native_image().resolve_addr(raw_address);
        // SAFETY: `resolved` is the relocated address of `callback::<H>` in this
        // loaded package image and retains its exact C ABI.
        unsafe {
            core::mem::transmute::<usize, unsafe extern "C" fn(i32, *mut *const c_char)>(resolved)
        }
    }
    #[cfg(not(all(not(test), target_arch = "arm")))]
    {
        callback::<H>
    }
}

fn resolved_stateful_callback<P: crate::VescPackage, H: StatefulTerminalHandler<P::Shared>>()
-> unsafe extern "C" fn(i32, *mut *const c_char) {
    #[cfg(all(not(test), target_arch = "arm"))]
    {
        crate::__vescpkg_sym_image_offset!(stateful_callback::<P, H>);
        let raw_address = stateful_callback::<P, H> as *const () as usize;
        let resolved = crate::runtime::current_native_image().resolve_addr(raw_address);
        // SAFETY: this is the relocated address of the exact terminal ABI trampoline.
        unsafe {
            core::mem::transmute::<usize, unsafe extern "C" fn(i32, *mut *const c_char)>(resolved)
        }
    }
    #[cfg(not(all(not(test), target_arch = "arm")))]
    {
        stateful_callback::<P, H>
    }
}

/// Failure returned by terminal registration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum TerminalError {
    /// The terminal callback slots are unavailable.
    Unavailable,
    /// Another package currently owns the terminal callback.
    Busy,
}

impl_error!(TerminalError {
    Unavailable => "terminal callback slot is unavailable",
    Busy => "terminal callback slot is already owned",
});

/// Safe callback behavior for one terminal command.
pub trait TerminalHandler {
    /// Handle the command's scoped argument iterator.
    fn run(args: TerminalArgs<'_>);
}

/// Safe terminal callback behavior with access to shared package state and effects.
pub trait StatefulTerminalHandler<S: Send + Sync + 'static> {
    /// Handle the command's scoped argument iterator.
    fn run(
        shared: &S,
        args: TerminalArgs<'_>,
        fw: &crate::Firmware,
        io: &mut crate::FirmwareEffects,
    );
}

/// Scoped terminal argument iterator.
pub struct TerminalArgs<'a> {
    argv: *const *const c_char,
    index: usize,
    length: usize,
    _lifetime: PhantomData<&'a CStr>,
}

impl<'a> Iterator for TerminalArgs<'a> {
    type Item = &'a CStr;

    fn next(&mut self) -> Option<Self::Item> {
        if self.index >= self.length || self.argv.is_null() {
            return None;
        }
        // SAFETY: `callback` constructs `TerminalArgs` from firmware's `argv`
        // array of length `self.length`, and `self.index < self.length`.
        let pointer = unsafe { *self.argv.add(self.index) };
        self.index += 1;
        if pointer.is_null() {
            return None;
        }
        // SAFETY: non-null `argv` entries supplied by firmware are NUL-terminated
        // C strings valid for the duration of the terminal callback.
        Some(unsafe { CStr::from_ptr(pointer) })
    }
}

/// Optional terminal capability handle.
#[derive(Debug, Clone, Copy)]
pub struct Terminal {
    _private: (),
}

/// Exclusive terminal callback registration.
#[must_use = "dropping TerminalRegistration immediately unregisters the terminal command"]
pub struct TerminalRegistration<H: TerminalHandler> {
    #[cfg(target_arch = "arm")]
    flags: &'static crate::runtime::CallbackFlags,
    _handler: PhantomData<H>,
}

/// Stateful exclusive terminal callback registration.
#[must_use = "dropping StatefulTerminalRegistration immediately unregisters the terminal command"]
pub struct StatefulTerminalRegistration<
    P: crate::VescPackage,
    H: StatefulTerminalHandler<P::Shared>,
> {
    #[cfg(target_arch = "arm")]
    flags: &'static crate::runtime::CallbackFlags,
    _handler: PhantomData<(P, H)>,
}

impl Terminal {
    pub(crate) const fn new() -> Self {
        Self { _private: () }
    }

    /// Register one command with static metadata and an owned callback handle.
    ///
    /// Requiring `'static` metadata prevents dangling firmware pointers if the
    /// registration is forgotten or if unregistration fails on drop.
    pub fn register<H: TerminalHandler + 'static>(
        &self,
        command: &'static CStr,
        help: &'static CStr,
        arg_names: &'static CStr,
    ) -> Result<TerminalRegistration<H>, TerminalError> {
        #[cfg(target_arch = "arm")]
        let flags = crate::runtime::current_callback_flags().ok_or(TerminalError::Unavailable)?;
        #[cfg(target_arch = "arm")]
        let claimed = flags.try_claim(flag_bits::TERMINAL_OWNED);
        #[cfg(not(target_arch = "arm"))]
        let claimed = TERMINAL_OWNED
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_ok();
        if !claimed {
            return Err(TerminalError::Busy);
        }
        #[cfg(target_arch = "arm")]
        flags.set(flag_bits::TERMINAL_ACTIVE);
        #[cfg(not(target_arch = "arm"))]
        TERMINAL_ACTIVE.store(true, Ordering::Release);
        // SAFETY: `command`, `help`, and `arg_names` are `'static` NUL-terminated
        // C strings, and `resolved_callback::<H>()` is a relocated static C ABI trampoline.
        let registered = unsafe {
            crate::ffi::terminal_register_command_callback(
                command.as_ptr(),
                help.as_ptr(),
                arg_names.as_ptr(),
                resolved_callback::<H>(),
            )
        };
        if registered.is_none() {
            #[cfg(target_arch = "arm")]
            {
                flags.clear(flag_bits::TERMINAL_ACTIVE);
                flags.clear(flag_bits::TERMINAL_OWNED);
            }
            #[cfg(not(target_arch = "arm"))]
            {
                TERMINAL_ACTIVE.store(false, Ordering::Release);
                TERMINAL_OWNED.store(false, Ordering::Release);
            }
            return Err(TerminalError::Unavailable);
        }
        Ok(TerminalRegistration {
            #[cfg(target_arch = "arm")]
            flags,
            _handler: PhantomData,
        })
    }

    /// Register one stateful command with static metadata and an owned callback handle.
    pub fn register_stateful<
        P: crate::VescPackage + 'static,
        H: StatefulTerminalHandler<P::Shared> + 'static,
    >(
        &self,
        command: &'static CStr,
        help: &'static CStr,
        arg_names: &'static CStr,
    ) -> Result<StatefulTerminalRegistration<P, H>, TerminalError> {
        #[cfg(target_arch = "arm")]
        let flags = crate::runtime::current_callback_flags().ok_or(TerminalError::Unavailable)?;
        #[cfg(target_arch = "arm")]
        let claimed = flags.try_claim(flag_bits::TERMINAL_OWNED);
        #[cfg(not(target_arch = "arm"))]
        let claimed = TERMINAL_OWNED
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_ok();
        if !claimed {
            return Err(TerminalError::Busy);
        }
        #[cfg(target_arch = "arm")]
        flags.set(flag_bits::TERMINAL_ACTIVE);
        #[cfg(not(target_arch = "arm"))]
        TERMINAL_ACTIVE.store(true, Ordering::Release);
        // SAFETY: metadata is static and the trampoline has the firmware terminal ABI.
        let registered = unsafe {
            crate::ffi::terminal_register_command_callback(
                command.as_ptr(),
                help.as_ptr(),
                arg_names.as_ptr(),
                resolved_stateful_callback::<P, H>(),
            )
        };
        if registered.is_none() {
            #[cfg(target_arch = "arm")]
            {
                flags.clear(flag_bits::TERMINAL_ACTIVE);
                flags.clear(flag_bits::TERMINAL_OWNED);
            }
            #[cfg(not(target_arch = "arm"))]
            {
                TERMINAL_ACTIVE.store(false, Ordering::Release);
                TERMINAL_OWNED.store(false, Ordering::Release);
            }
            return Err(TerminalError::Unavailable);
        }
        Ok(StatefulTerminalRegistration {
            #[cfg(target_arch = "arm")]
            flags,
            _handler: PhantomData,
        })
    }
}

impl<H: TerminalHandler> Drop for TerminalRegistration<H> {
    fn drop(&mut self) {
        #[cfg(target_arch = "arm")]
        self.flags.clear(flag_bits::TERMINAL_ACTIVE);
        #[cfg(not(target_arch = "arm"))]
        TERMINAL_ACTIVE.store(false, Ordering::Release);
        // A failed unregister leaves the provider callback live, so fail closed
        // instead of allowing a later registration to replace it.
        // SAFETY: `resolved_callback::<H>()` matches the function pointer
        // previously registered with firmware.
        if unsafe { crate::ffi::terminal_unregister_callback(resolved_callback::<H>()) }.is_some() {
            #[cfg(target_arch = "arm")]
            self.flags.clear(flag_bits::TERMINAL_OWNED);
            #[cfg(not(target_arch = "arm"))]
            TERMINAL_OWNED.store(false, Ordering::Release);
        }
    }
}

impl<P: crate::VescPackage, H: StatefulTerminalHandler<P::Shared>> Drop
    for StatefulTerminalRegistration<P, H>
{
    fn drop(&mut self) {
        #[cfg(target_arch = "arm")]
        self.flags.clear(flag_bits::TERMINAL_ACTIVE);
        #[cfg(not(target_arch = "arm"))]
        TERMINAL_ACTIVE.store(false, Ordering::Release);
        let callback = resolved_stateful_callback::<P, H>();
        // SAFETY: matches the callback previously registered for this guard.
        let unregistered = unsafe { crate::ffi::terminal_unregister_callback(callback) };
        if unregistered.is_some() {
            #[cfg(target_arch = "arm")]
            self.flags.clear(flag_bits::TERMINAL_OWNED);
            #[cfg(not(target_arch = "arm"))]
            TERMINAL_OWNED.store(false, Ordering::Release);
        }
    }
}

#[cfg(all(not(target_arch = "arm"), feature = "test-support", not(test)))]
pub(crate) fn reset_registration() {
    TERMINAL_ACTIVE.store(false, Ordering::Release);
    TERMINAL_OWNED.store(false, Ordering::Release);
}

#[inline(never)]
unsafe extern "C" fn callback<H: TerminalHandler>(arg_count: i32, argv: *mut *const c_char) {
    if !is_terminal_active() {
        return;
    }
    if arg_count < 0 {
        return;
    }
    H::run(TerminalArgs {
        argv: argv.cast_const(),
        index: 0,
        length: usize::try_from(arg_count).unwrap_or(0),
        _lifetime: PhantomData,
    });
}

#[inline(never)]
unsafe extern "C" fn stateful_callback<
    P: crate::VescPackage,
    H: StatefulTerminalHandler<P::Shared>,
>(
    arg_count: i32,
    argv: *mut *const c_char,
) {
    if !is_terminal_active() || arg_count < 0 {
        return;
    }
    run_stateful::<P, H>(TerminalArgs {
        argv: argv.cast_const(),
        index: 0,
        length: usize::try_from(arg_count).unwrap_or(0),
        _lifetime: PhantomData,
    });
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
fn run_stateful<P: crate::VescPackage, H: StatefulTerminalHandler<P::Shared>>(
    args: TerminalArgs<'_>,
) {
    #[cfg(target_arch = "arm")]
    let program = crate::firmware_package_program_address!(stateful_callback::<P, H>);
    #[cfg(not(target_arch = "arm"))]
    let program = crate::PackageProgramAddress::new(0);
    let Some(header) = crate::runtime::header_from_program_address_for::<P>(program) else {
        return;
    };
    let _ = crate::runtime::with_package_shared::<P, _>(header, |shared, _header| {
        let mut effects =
            crate::FirmwareEffects::new_with_gpio_leases(crate::runtime::current_gpio_leases());
        let firmware = effects.firmware();
        H::run(shared, args, &firmware, &mut effects);
    });
}

/// Host builds without the test runtime have no installed package header, so
/// stateful terminal callbacks have no shared state to run against.
#[cfg(not(any(test, feature = "test-support", target_arch = "arm")))]
fn run_stateful<P: crate::VescPackage, H: StatefulTerminalHandler<P::Shared>>(
    _args: TerminalArgs<'_>,
) {
}

impl crate::Firmware {
    /// Return the optional terminal capability handle.
    #[must_use]
    pub fn terminal(&self) -> Terminal {
        Terminal::new()
    }
}

#[cfg(all(feature = "test-support", not(test)))]
impl crate::test_support::FirmwareTest {
    /// Return the optional terminal capability handle.
    #[must_use]
    pub fn terminal(&self) -> Terminal {
        Terminal::new()
    }
}

#[cfg(test)]
mod tests {
    use super::{
        StatefulTerminalHandler, TERMINAL_ACTIVE, TerminalArgs, TerminalHandler, callback,
    };
    use core::marker::PhantomData;
    use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

    static CALLS: AtomicUsize = AtomicUsize::new(0);
    static TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

    struct Handler;

    impl TerminalHandler for Handler {
        fn run(_args: TerminalArgs<'_>) {
            CALLS.fetch_add(1, Ordering::Relaxed);
        }
    }

    #[test]
    fn late_terminal_callback_after_drop_fails_closed() {
        let _guard = TEST_LOCK.lock().unwrap();
        CALLS.store(0, Ordering::Relaxed);
        TERMINAL_ACTIVE.store(true, Ordering::Release);
        // SAFETY: `arg_count == 0` so `callback` never dereferences the null `argv`.
        unsafe { callback::<Handler>(0, core::ptr::null_mut()) };
        TERMINAL_ACTIVE.store(false, Ordering::Release);
        // SAFETY: `callback` fails closed when inactive and `arg_count == 0`.
        unsafe { callback::<Handler>(0, core::ptr::null_mut()) };
        assert_eq!(CALLS.load(Ordering::Relaxed), 1);
    }

    struct StatefulShared {
        value: u32,
    }

    static STATEFUL_CALLS: AtomicUsize = AtomicUsize::new(0);
    static STATEFUL_VALUE: AtomicU32 = AtomicU32::new(0);

    struct StatefulHandler;

    impl StatefulTerminalHandler<StatefulShared> for StatefulHandler {
        fn run(
            shared: &StatefulShared,
            _args: TerminalArgs<'_>,
            _fw: &crate::Firmware,
            io: &mut crate::FirmwareEffects,
        ) {
            STATEFUL_VALUE.store(shared.value, Ordering::Relaxed);
            let mut log = crate::FirmwareLog::<32>::new();
            log.write_bytes(b"stateful terminal");
            let _ = (io, log.as_bytes());
            STATEFUL_CALLS.fetch_add(1, Ordering::Relaxed);
        }
    }

    #[test]
    fn stateful_terminal_handler_reads_shared_state_and_effects() {
        let _guard = TEST_LOCK.lock().unwrap();
        STATEFUL_CALLS.store(0, Ordering::Relaxed);
        STATEFUL_VALUE.store(0, Ordering::Relaxed);
        let shared = StatefulShared { value: 37 };
        let mut effects = crate::FirmwareEffects::new_for_test();
        let firmware = effects.firmware();
        StatefulHandler::run(
            &shared,
            TerminalArgs {
                argv: core::ptr::null(),
                index: 0,
                length: 0,
                _lifetime: PhantomData,
            },
            &firmware,
            &mut effects,
        );
        assert_eq!(STATEFUL_CALLS.load(Ordering::Relaxed), 1);
        assert_eq!(STATEFUL_VALUE.load(Ordering::Relaxed), 37);
    }
}
