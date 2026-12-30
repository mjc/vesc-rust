//! Declarative VESC native package lifecycle helpers.

use core::ffi::c_void;
use core::mem::MaybeUninit;
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
use core::ptr::NonNull;

use crate::ffi;

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
const MAX_CUSTOM_CONFIG_LEN: usize = 510;

/// Failure while preparing package startup against firmware loader metadata.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum PackageStartError {
    /// The firmware did not provide loader metadata for this package.
    LoaderUnavailable,
    /// Firmware could not allocate the requested package state.
    AllocationFailed,
    /// Package startup already installed runtime state.
    StateAlreadyInstalled,
    /// [`VescPackage::init_payload`] returned `Ok` without initializing every required domain.
    PayloadIncomplete,
    /// Firmware could not start every requested package thread.
    ThreadSpawnFailed,
    /// Package startup already installed its firmware thread group.
    ThreadsAlreadyInstalled,
    /// Firmware rejected the package app-data handler.
    AppDataHandlerRejected,
    /// Another package already owns the app-data callback slot.
    AppDataHandlerAlreadyRegistered,
    /// Another package already owns the custom-config callback slots.
    CustomConfigHandlerAlreadyRegistered,
    /// Serialized custom config cannot fit in the firmware packet buffer.
    CustomConfigTooLarge,
    /// Extension registration requires a retained package image.
    PackageNotRetained,
    /// Firmware rejected at least one required `LispBM` extension.
    ExtensionRegistrationIncomplete,
    /// Host loader slot reached [`crate::MAX_RETAINED_TOMBSTONE_GENERATIONS`] in this session.
    ///
    /// Host fixtures track per-slot reload generations in trusted host-owned
    /// metadata and fail closed at [`crate::MAX_RETAINED_TOMBSTONE_GENERATIONS`].
    /// On ARM firmware, `VESC_IF` exposes no loader-side slot provenance or
    /// callback-drain barrier, so ARM `init` checks `stop_fun == NULL` without
    /// dereferencing stale `LibInfo.arg`.
    ReloadTombstoneLimitReached,
}

impl core::fmt::Display for PackageStartError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::LoaderUnavailable => "package loader metadata is unavailable",
            Self::AllocationFailed => "firmware could not allocate package state",
            Self::StateAlreadyInstalled => "package state is already installed",
            Self::PayloadIncomplete => {
                "package payload initialization did not initialize every required domain"
            }
            Self::ThreadSpawnFailed => "firmware could not spawn a package thread",
            Self::ThreadsAlreadyInstalled => "package threads are already installed",
            Self::AppDataHandlerRejected => "firmware rejected the app-data handler",
            Self::AppDataHandlerAlreadyRegistered => {
                "another package already owns the app-data handler"
            }
            Self::CustomConfigHandlerAlreadyRegistered => {
                "another package already owns the custom-config handlers"
            }
            Self::CustomConfigTooLarge => "custom config exceeds the firmware packet limit",
            Self::PackageNotRetained => "package image is not retained",
            Self::ExtensionRegistrationIncomplete => {
                "firmware rejected a required LispBM extension"
            }
            Self::ReloadTombstoneLimitReached => {
                "loader slot reached the in-session reload tombstone limit"
            }
        })
    }
}

impl core::error::Error for PackageStartError {}

impl From<crate::ThreadWorkingAreaSizeError> for PackageStartError {
    fn from(_: crate::ThreadWorkingAreaSizeError) -> Self {
        Self::ThreadSpawnFailed
    }
}

/// Explicit startup outcome for an optional package resource or handler.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ServiceStatus<T, E> {
    /// The optional service was acquired or registered and is active.
    Active(T),
    /// Firmware or package configuration does not expose this optional service.
    Unavailable,
    /// Startup attempted the optional service and firmware or allocation failed.
    Failed(E),
}

impl<T, E> ServiceStatus<T, E> {
    /// Return whether the optional service is active.
    #[must_use]
    pub const fn is_active(&self) -> bool {
        match self {
            Self::Active(_) => true,
            Self::Unavailable | Self::Failed(_) => false,
        }
    }

    /// Return whether the optional service was unavailable on this firmware.
    #[must_use]
    pub const fn is_unavailable(&self) -> bool {
        match self {
            Self::Unavailable => true,
            Self::Active(_) | Self::Failed(_) => false,
        }
    }

    /// Return whether starting the optional service failed with an error.
    #[must_use]
    pub const fn is_failed(&self) -> bool {
        match self {
            Self::Failed(_) => true,
            Self::Active(_) | Self::Unavailable => false,
        }
    }

    /// Extract the active value when the optional service succeeded.
    #[must_use]
    pub fn active(self) -> Option<T> {
        match self {
            Self::Active(value) => Some(value),
            Self::Unavailable | Self::Failed(_) => None,
        }
    }

    /// Extract the startup error when the optional service failed.
    #[must_use]
    pub fn error(self) -> Option<E> {
        match self {
            Self::Failed(error) => Some(error),
            Self::Active(_) | Self::Unavailable => None,
        }
    }

    /// Borrow the active value or startup error by reference.
    #[must_use]
    pub const fn as_ref(&self) -> ServiceStatus<&T, &E> {
        match self {
            Self::Active(value) => ServiceStatus::Active(value),
            Self::Unavailable => ServiceStatus::Unavailable,
            Self::Failed(error) => ServiceStatus::Failed(error),
        }
    }

    /// Transform the active value while preserving `Unavailable` and `Failed`.
    pub fn map<U>(self, f: impl FnOnce(T) -> U) -> ServiceStatus<U, E> {
        match self {
            Self::Active(value) => ServiceStatus::Active(f(value)),
            Self::Unavailable => ServiceStatus::Unavailable,
            Self::Failed(error) => ServiceStatus::Failed(error),
        }
    }

    /// Transform the failure value while preserving `Active` and `Unavailable`.
    pub fn map_err<F>(self, f: impl FnOnce(E) -> F) -> ServiceStatus<T, F> {
        match self {
            Self::Active(value) => ServiceStatus::Active(value),
            Self::Unavailable => ServiceStatus::Unavailable,
            Self::Failed(error) => ServiceStatus::Failed(f(error)),
        }
    }

    /// Chain a fallible optional-service step on an active value.
    pub fn and_then<U>(self, f: impl FnOnce(T) -> ServiceStatus<U, E>) -> ServiceStatus<U, E> {
        match self {
            Self::Active(value) => f(value),
            Self::Unavailable => ServiceStatus::Unavailable,
            Self::Failed(error) => ServiceStatus::Failed(error),
        }
    }

    /// Convert an optional capability into `Active` or `Unavailable`.
    #[must_use]
    pub fn from_option(value: Option<T>) -> Self {
        match value {
            Some(value) => Self::Active(value),
            None => Self::Unavailable,
        }
    }

    /// Convert a fallible startup result into `Active` or `Failed`.
    #[must_use]
    pub fn from_result(result: Result<T, E>) -> Self {
        match result {
            Ok(value) => Self::Active(value),
            Err(error) => Self::Failed(error),
        }
    }

    /// Convert an optional fallible startup result into `Active`, `Unavailable`, or `Failed`.
    #[must_use]
    pub fn from_optional_result(result: Option<Result<T, E>>) -> Self {
        match result {
            Some(Ok(value)) => Self::Active(value),
            Some(Err(error)) => Self::Failed(error),
            None => Self::Unavailable,
        }
    }

    /// Promote this optional service outcome into a required `Result`.
    ///
    /// # Errors
    ///
    /// Returns the original error on `Failed`, or `unavailable()` on `Unavailable`.
    pub fn into_result(self, unavailable: impl FnOnce() -> E) -> Result<T, E> {
        match self {
            Self::Active(value) => Ok(value),
            Self::Unavailable => Err(unavailable()),
            Self::Failed(error) => Err(error),
        }
    }
}

/// Declarative lifecycle entrypoint implemented by a VESC native package type.
pub trait VescPackage: Sized + 'static {
    /// Immutable lock-free shared domain owned for the package lifetime.
    type Shared: Send + Sync + 'static;
    /// Optional IMU read-callback handler domain (use `()` to disable).
    type Imu: crate::ImuReadHandler<Self::Shared>;
    /// Optional app-data callback handler domain (use `()` to disable).
    type AppData: crate::AppDataHandler<Self::Shared>;
    /// Storage for app-data replies (use `()` when no reply buffer is needed).
    type AppDataReply: crate::AppDataReplyStorage;
    /// Optional custom-config callback handler domain (use `()` to disable).
    type CustomConfig: crate::CustomConfigHandler<Self::Shared>;
    /// Startup tokens passed from [`Self::init_payload`] to [`Self::start`].
    type StartTokens: Send + 'static;

    /// Initialize package-owned payload domains directly in final heap storage.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when payload initialization fails.
    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        fw: &crate::Firmware,
        io: &mut crate::FirmwareEffects,
    ) -> Result<Self::StartTokens, PackageStartError>;

    /// Spawn workers and register extensions using the initialized shared domain.
    ///
    /// Enabled callbacks (`CustomConfig`, `AppData`, and `Imu`) are registered
    /// automatically in deterministic order strictly after this function returns
    /// `Ok(())`.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] to roll back threads, callbacks, and payload.
    fn start(
        ctx: &mut PackageStartContext<'_, Self>,
        tokens: Self::StartTokens,
    ) -> Result<(), PackageStartError>;

    /// Stop package-owned resources after callbacks and threads have stopped.
    ///
    /// Return [`crate::PackageStopDisposition::Retain`] if external hardware may
    /// still reference memory owned by the payload.
    fn stop(
        shared: &mut Self::Shared,
        imu: &mut Self::Imu,
        app_data: &mut Self::AppData,
    ) -> crate::PackageStopDisposition {
        let _ = (shared, imu, app_data);
        crate::PackageStopDisposition::Drop
    }
}

/// Scoped initializer for a package's heap-allocated payload domains.
///
/// `Shared` must always be initialized. `Imu` and `AppData` must be initialized
/// when their `ENABLED` constant is `true`; disabled zero-sized handlers (such
/// as `()`) are zero-initialized automatically if omitted.
///
/// Dropping `PayloadInit` before it is committed drops every field that has
/// already been initialized so partial initialization failures never leak.
pub struct PayloadInit<'a, P: VescPackage> {
    shared: &'a mut MaybeUninit<P::Shared>,
    imu: &'a mut MaybeUninit<P::Imu>,
    app_data: &'a mut MaybeUninit<P::AppData>,
    shared_init: bool,
    imu_init: bool,
    app_data_init: bool,
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
impl<'a, P: VescPackage> PayloadInit<'a, P> {
    pub(crate) fn new(
        shared: &'a mut MaybeUninit<P::Shared>,
        imu: &'a mut MaybeUninit<P::Imu>,
        app_data: &'a mut MaybeUninit<P::AppData>,
    ) -> Self {
        Self {
            shared,
            imu,
            app_data,
            shared_init: false,
            imu_init: false,
            app_data_init: false,
        }
    }
}

impl<P: VescPackage> PayloadInit<'_, P> {
    /// Write the initialized `P::Shared` value into payload storage.
    pub fn write_shared(&mut self, value: P::Shared) {
        if self.shared_init {
            self.shared_init = false;
            // SAFETY: `self.shared_init` was true, so `self.shared` holds an initialized value.
            unsafe { self.shared.assume_init_drop() };
        }
        self.shared.write(value);
        self.shared_init = true;
    }

    /// Initialize `P::Shared` directly in final heap storage via [`pin_init::Init`].
    #[cfg(feature = "in-place-init")]
    pub fn init_shared_in_place<I>(&mut self, init: I)
    where
        P::Shared: Unpin,
        I: pin_init::Init<P::Shared, core::convert::Infallible>,
    {
        if self.shared_init {
            self.shared_init = false;
            // SAFETY: `self.shared_init` was true, so `self.shared` holds an initialized value.
            unsafe { self.shared.assume_init_drop() };
        }
        // SAFETY: `PayloadInit` keeps this heap slot stable until dropped
        // or committed, and `P::Shared: Unpin` ends the temporary pin.
        let slot = unsafe { pin_init::PinUninit::new(&mut *self.shared) };
        match slot.init(init) {
            Ok(ready) => {
                let _ = core::pin::Pin::into_inner(ready.into_inner());
                self.shared_init = true;
            }
            Err(err) => match err.into_inner() {},
        }
    }

    /// Write the initialized `P::Imu` handler into payload storage.
    pub fn write_imu(&mut self, value: P::Imu) {
        if self.imu_init {
            self.imu_init = false;
            // SAFETY: `self.imu_init` was true, so `self.imu` holds an initialized value.
            unsafe { self.imu.assume_init_drop() };
        }
        self.imu.write(value);
        self.imu_init = true;
    }

    /// Initialize `P::Imu` directly in final heap storage via [`pin_init::Init`].
    #[cfg(feature = "in-place-init")]
    pub fn init_imu_in_place<I>(&mut self, init: I)
    where
        P::Imu: Unpin,
        I: pin_init::Init<P::Imu, core::convert::Infallible>,
    {
        if self.imu_init {
            self.imu_init = false;
            // SAFETY: `self.imu_init` was true, so `self.imu` holds an initialized value.
            unsafe { self.imu.assume_init_drop() };
        }
        // SAFETY: `PayloadInit` keeps this heap slot stable until dropped
        // or committed, and `P::Imu: Unpin` ends the temporary pin.
        let slot = unsafe { pin_init::PinUninit::new(&mut *self.imu) };
        match slot.init(init) {
            Ok(ready) => {
                let _ = core::pin::Pin::into_inner(ready.into_inner());
                self.imu_init = true;
            }
            Err(err) => match err.into_inner() {},
        }
    }

    /// Write the initialized `P::AppData` handler into payload storage.
    pub fn write_app_data(&mut self, value: P::AppData) {
        if self.app_data_init {
            self.app_data_init = false;
            // SAFETY: `self.app_data_init` was true, so `self.app_data` holds an initialized value.
            unsafe { self.app_data.assume_init_drop() };
        }
        self.app_data.write(value);
        self.app_data_init = true;
    }

    /// Initialize `P::AppData` directly in final heap storage via [`pin_init::Init`].
    #[cfg(feature = "in-place-init")]
    pub fn init_app_data_in_place<I>(&mut self, init: I)
    where
        P::AppData: Unpin,
        I: pin_init::Init<P::AppData, core::convert::Infallible>,
    {
        if self.app_data_init {
            self.app_data_init = false;
            // SAFETY: `self.app_data_init` was true, so `self.app_data` holds an initialized value.
            unsafe { self.app_data.assume_init_drop() };
        }
        // SAFETY: `PayloadInit` keeps this heap slot stable until dropped
        // or committed, and `P::AppData: Unpin` ends the temporary pin.
        let slot = unsafe { pin_init::PinUninit::new(&mut *self.app_data) };
        match slot.init(init) {
            Ok(ready) => {
                let _ = core::pin::Pin::into_inner(ready.into_inner());
                self.app_data_init = true;
            }
            Err(err) => match err.into_inner() {},
        }
    }

    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    fn finalize_and_disarm(&mut self) -> Result<(), PackageStartError> {
        if !self.shared_init {
            return Err(PackageStartError::PayloadIncomplete);
        }
        if !self.imu_init {
            if !<P::Imu as crate::ImuReadHandler<P::Shared>>::ENABLED
                && let Some(value) =
                    <P::Imu as crate::ImuReadHandler<P::Shared>>::disabled_instance()
            {
                self.imu.write(value);
                self.imu_init = true;
            } else {
                return Err(PackageStartError::PayloadIncomplete);
            }
        }
        if !self.app_data_init {
            if !<P::AppData as crate::AppDataHandler<P::Shared>>::ENABLED
                && let Some(value) =
                    <P::AppData as crate::AppDataHandler<P::Shared>>::disabled_instance()
            {
                self.app_data.write(value);
                self.app_data_init = true;
            } else {
                return Err(PackageStartError::PayloadIncomplete);
            }
        }
        self.disarm();
        Ok(())
    }

    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    fn disarm(&mut self) {
        self.shared_init = false;
        self.imu_init = false;
        self.app_data_init = false;
    }
}

impl<P: VescPackage> Drop for PayloadInit<'_, P> {
    fn drop(&mut self) {
        if self.app_data_init {
            // SAFETY: `app_data_init` is true only while `self.app_data` owns an initialized value.
            unsafe { self.app_data.assume_init_drop() };
        }
        if self.imu_init {
            // SAFETY: `imu_init` is true only while `self.imu` owns an initialized value.
            unsafe { self.imu.assume_init_drop() };
        }
        if self.shared_init {
            // SAFETY: `shared_init` is true only while `self.shared` owns an initialized value.
            unsafe { self.shared.assume_init_drop() };
        }
    }
}

/// Startup context passed to [`VescPackage::start`].
///
/// Holds an immutable borrow of `P::Shared`, firmware capabilities and effects,
/// the spawned worker thread group, and stack-local startup flags that consume
/// zero bytes in the retained runtime tombstone header.
pub struct PackageStartContext<'a, P: VescPackage> {
    info: *mut crate::LoaderInfo,
    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    header: &'static crate::runtime::FirmwareRuntimeHeader,
    shared: &'a P::Shared,
    io: &'a mut crate::FirmwareEffects,
    threads: Option<crate::thread::ThreadGroup>,
    data_recorder_taken: bool,
    extension_image_pinned: bool,
    #[cfg(not(any(test, feature = "test-support", target_arch = "arm")))]
    unreachable: core::convert::Infallible,
}

impl<'a, P: VescPackage> PackageStartContext<'a, P> {
    /// Borrow the package's immutable lock-free shared domain.
    #[must_use]
    pub fn shared(&self) -> &'a P::Shared {
        self.shared
    }

    /// Access firmware capabilities during package startup.
    #[must_use]
    pub fn firmware(&self) -> crate::Firmware {
        #[cfg(target_arch = "arm")]
        {
            crate::Firmware::from_gpio_leases(Some(&self.header.gpio_leases))
        }
        #[cfg(not(target_arch = "arm"))]
        {
            crate::Firmware::new()
        }
    }

    /// Access slow or potentially re-entrant firmware effects during startup.
    pub fn effects(&mut self) -> &mut crate::FirmwareEffects {
        self.io
    }

    /// Spawn a bounded worker bound to `P::Shared` and retain it for stop/rollback.
    ///
    /// Emits a `.vescpkg.stack_audit` record on ARM. Zero-sized `W::Seed`
    /// types take a zero-allocation fast path; non-ZST seeds are boxed for
    /// transfer to the worker thread and freed immediately upon thread entry
    /// (or on spawn failure).
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError::AllocationFailed`] when boxing a non-ZST
    /// seed fails, or [`PackageStartError::ThreadSpawnFailed`] when firmware
    /// rejects the thread spawn or the package thread table is full.
    pub fn spawn_worker<W, const WORKING_AREA_BYTES: usize>(
        &mut self,
        name: crate::ThreadName,
        seed: W::Seed,
    ) -> Result<(), PackageStartError>
    where
        W: crate::Worker<P::Shared>,
    {
        #[cfg(not(any(test, feature = "test-support", target_arch = "arm")))]
        {
            let _ = (name, seed);
            match self.unreachable {}
        }

        #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
        {
            let group = self
                .threads
                .get_or_insert_with(crate::thread::ThreadGroup::new);
            if group.is_full() {
                return Err(PackageStartError::ThreadSpawnFailed);
            }
            let handle = crate::thread::spawn_package_worker::<P, W, WORKING_AREA_BYTES>(
                self.header,
                name,
                seed,
                &crate::thread::RealThreadBindings,
            )?;
            if !group.push(handle) {
                return Err(PackageStartError::ThreadSpawnFailed);
            }
            Ok(())
        }
    }

    /// Register a `LispBM` extension type bound to `P::Shared`.
    ///
    /// Once accepted by firmware, this native image remains pinned until the
    /// package-wide Lisp restart because `VESC_IF` cannot remove extensions.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when loader metadata is unavailable, the
    /// package image is not retained, or firmware rejects the extension.
    pub fn register_extension<E: crate::LbmExtension<P::Shared>>(
        &mut self,
        name: crate::ExtensionName,
    ) -> Result<(), PackageStartError> {
        self.register_extension_raw(name, extension_entry::<P, E>)
    }

    /// Register a zero-sized `LispBM` extension function bound to `P::Shared`.
    ///
    /// Pass a zero-sized `Send + Sync` function item or non-capturing closure;
    /// capturing closures and non-thread-safe tokens are rejected at compile time.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when loader metadata is unavailable, the
    /// package image is not retained, or firmware rejects the extension.
    pub fn register_extension_fn<F>(
        &mut self,
        name: crate::ExtensionName,
        func: F,
    ) -> Result<(), PackageStartError>
    where
        F: Fn(&P::Shared, crate::LispArgs<'_>, &mut crate::NoSlowIo) -> crate::LispValue
            + Copy
            + Send
            + Sync
            + 'static,
    {
        const {
            assert!(
                core::mem::size_of::<F>() == 0,
                "extension callback must be a zero-sized function item or non-capturing closure"
            );
        }
        let _ = func;
        self.register_extension_raw(name, extension_fn_entry::<P, F>)
    }

    fn register_extension_raw(
        &mut self,
        name: crate::ExtensionName,
        handler: vescpkg_rs_sys::ExtensionHandler,
    ) -> Result<(), PackageStartError> {
        // SAFETY: `PackageStartContext` owns the loader borrow for this startup call.
        let info = unsafe { crate::loader_info_mut(self.info.cast()) }
            .ok_or(PackageStartError::LoaderUnavailable)?;
        if info.stop_fun.is_none() {
            return Err(PackageStartError::PackageNotRetained);
        }
        let image = ffi::NativeImage::from_info(info);
        #[expect(
            clippy::as_conversions,
            reason = "Rust provides no non-cast conversion from a function pointer to its code address"
        )]
        let handler_addr = handler as usize;
        // SAFETY: `handler` is a package-local C ABI extension trampoline with
        // the `ExtensionHandler` signature, resolved against this image.
        let resolved = unsafe {
            core::mem::transmute::<usize, vescpkg_rs_sys::ExtensionHandler>(
                image.resolve_addr(handler_addr),
            )
        };
        // SAFETY: `name` is a static NUL-terminated string and `resolved` is a
        // valid executable callback for this loaded package image.
        let accepted = unsafe {
            crate::bindings::LbmBindings::add_extension(
                &crate::bindings::RealBindings,
                name.as_cstr().as_ptr(),
                resolved,
            )
        };
        if accepted {
            self.extension_image_pinned = true;
            Ok(())
        } else {
            Err(PackageStartError::ExtensionRegistrationIncomplete)
        }
    }

    /// Take this lifecycle's data-recorder buffer at most once during startup.
    ///
    /// Tracked with a stack-local flag on [`PackageStartContext`] so it occupies
    /// zero bytes in the retained runtime tombstone header.
    pub fn take_data_recorder_buffer(&mut self) -> Option<crate::FirmwareDataRecorderBuffer> {
        if core::mem::replace(&mut self.data_recorder_taken, true) {
            return None;
        }
        #[cfg(target_arch = "arm")]
        {
            crate::FirmwareDataRecorderBuffer::discover_with_flags(&self.header.flags)
        }
        #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
        {
            crate::FirmwareDataRecorderBuffer::discover_host()
        }
        #[cfg(all(not(target_arch = "arm"), not(any(test, feature = "test-support"))))]
        {
            None
        }
    }
}

/// Static package-local C ABI callback addresses supplied by [`crate::vesc_package!`].
#[doc(hidden)]
#[derive(Clone, Copy)]
pub struct PackageTrampolines {
    /// Package-local `ImuReadCallback` address when `P::Imu::ENABLED`.
    pub imu_read: Option<usize>,
    /// Package-local `AppDataHandler` address when `P::AppData::ENABLED`.
    pub app_data: Option<usize>,
    /// Package-local `CustomConfigGet` address when `P::CustomConfig::ENABLED`.
    pub custom_config_get: Option<usize>,
    /// Package-local `CustomConfigSet` address when `P::CustomConfig::ENABLED`.
    pub custom_config_set: Option<usize>,
    /// Package-local `CustomConfigXml` address when `P::CustomConfig::ENABLED`.
    pub custom_config_xml: Option<usize>,
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
fn active_header_program() -> crate::PackageProgramAddress {
    #[cfg(all(not(test), target_arch = "arm"))]
    {
        unsafe extern "C" {
            fn __vescpkg_program_address() -> u32;
        }
        // SAFETY: `vesc_package!` emits `__vescpkg_program_address` in every ARM image.
        crate::PackageProgramAddress::new(unsafe { __vescpkg_program_address() })
    }
    #[cfg(not(all(not(test), target_arch = "arm")))]
    {
        crate::PackageProgramAddress::new(0)
    }
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
#[derive(Default)]
struct RegisteredCallbacks {
    custom_config: bool,
    app_data: bool,
    imu: bool,
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
impl RegisteredCallbacks {
    fn clear_registered(&self) {
        let bindings = crate::bindings::RealBindings;
        if self.imu {
            // SAFETY: clears the IMU callback registered during startup.
            unsafe {
                crate::bindings::ImuReadCallbackBindings::clear_imu_read_callback(&bindings);
            }
        }
        if self.app_data {
            // SAFETY: clears the app-data callback registered during startup.
            let _ = unsafe { crate::bindings::AppDataBindings::clear_app_data_handler(&bindings) };
            #[cfg(not(target_arch = "arm"))]
            crate::runtime::release_host_app_data();
        }
        if self.custom_config {
            // SAFETY: clears the custom-config callbacks registered during startup.
            unsafe {
                crate::bindings::CustomConfigBindings::clear_custom_configs(&bindings);
            }
        }
    }
}

unsafe extern "C" fn extension_entry<P: VescPackage, E: crate::LbmExtension<P::Shared>>(
    args: *mut u32,
    arg_count: u32,
) -> u32 {
    let nil = crate::LispValue::nil().raw().0;
    #[cfg(not(any(test, feature = "test-support", target_arch = "arm")))]
    {
        let _ = (args, arg_count, core::marker::PhantomData::<(P, E)>);
        nil
    }
    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    {
        let Some(args) = crate::LispArgs::from_raw(args, arg_count) else {
            return nil;
        };
        let Some(header) =
            crate::runtime::header_from_program_address_for::<P>(active_header_program())
        else {
            return nil;
        };
        crate::runtime::with_package_shared::<P, _>(header, |shared, _| {
            let mut no_slow_io = crate::NoSlowIo::new();
            E::call(shared, args, &mut no_slow_io).raw().0
        })
        .unwrap_or(nil)
    }
}

unsafe extern "C" fn extension_fn_entry<P: VescPackage, F>(args: *mut u32, arg_count: u32) -> u32
where
    F: Fn(&P::Shared, crate::LispArgs<'_>, &mut crate::NoSlowIo) -> crate::LispValue
        + Copy
        + Send
        + Sync
        + 'static,
{
    const {
        assert!(core::mem::size_of::<F>() == 0);
    }
    let nil = crate::LispValue::nil().raw().0;
    #[cfg(not(any(test, feature = "test-support", target_arch = "arm")))]
    {
        let _ = (args, arg_count, core::marker::PhantomData::<(P, F)>);
        nil
    }
    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    {
        let Some(args) = crate::LispArgs::from_raw(args, arg_count) else {
            return nil;
        };
        let Some(header) =
            crate::runtime::header_from_program_address_for::<P>(active_header_program())
        else {
            return nil;
        };
        #[expect(
            clippy::uninit_assumed_init,
            reason = "const assertion above guarantees F is an inhabited zero-sized type"
        )]
        // SAFETY: `register_extension_fn` requires an inhabited value of `F`,
        // and the const assertion above guarantees `F` is zero-sized.
        let func: F = unsafe { MaybeUninit::uninit().assume_init() };
        crate::runtime::with_package_shared::<P, _>(header, |shared, _| {
            let mut no_slow_io = crate::NoSlowIo::new();
            func(shared, args, &mut no_slow_io).raw().0
        })
        .unwrap_or(nil)
    }
}

#[cfg(all(not(test), target_arch = "arm"))]
fn has_required_lifecycle_slots<P: VescPackage>() -> bool {
    use vescpkg_rs_sys::{VescIfAbi, VescIfPresence};

    // Use `const` slot indices instead of `VescIfSlot` values so no `&'static str`
    // slot-name pointers are promoted into `.data`/`.rodata` on VESC flat ARM images.
    const fn mask_of<const N: usize>(slots: [usize; N]) -> [u64; VescIfPresence::WORD_COUNT] {
        let mut mask = [0_u64; VescIfPresence::WORD_COUNT];
        let mut cursor: &mut [u64] = &mut mask;
        let mut word_idx = 0;
        while let Some((word, tail)) = cursor.split_first_mut() {
            let lo = word_idx * 64;
            let hi = lo + 64;
            let mut rest: &[usize] = &slots;
            while let Some((&idx, next)) = rest.split_first() {
                if idx >= lo && idx < hi && idx < VescIfAbi::FIELD_COUNT {
                    *word |= 1_u64 << (idx - lo);
                }
                rest = next;
            }
            cursor = tail;
            word_idx += 1;
        }
        mask
    }

    const REQUIRED_BASE_MASK: [u64; VescIfPresence::WORD_COUNT] = mask_of([
        VescIfAbi::MALLOC.slot_index(),
        VescIfAbi::FREE.slot_index(),
        VescIfAbi::GET_ARG.slot_index(),
        VescIfAbi::SLEEP_US.slot_index(),
        VescIfAbi::SYSTEM_TIME.slot_index(),
        VescIfAbi::SPAWN.slot_index(),
        VescIfAbi::REQUEST_TERMINATE.slot_index(),
        VescIfAbi::SHOULD_TERMINATE.slot_index(),
    ]);

    // SAFETY: on VESC ARM targets, `VescIfAbi::BASE_ADDR` points to the live
    // firmware function table covering `VescIfAbi::FIELD_COUNT` 32-bit slots.
    let presence = unsafe { ffi::vesc_if_presence() };
    if !presence
        .into_bits()
        .into_iter()
        .zip(REQUIRED_BASE_MASK)
        .all(|(word, required)| (word & required) == required)
    {
        return false;
    }
    if presence.contains_index(const { VescIfAbi::MUTEX_CREATE.slot_index() })
        && !(presence.contains_index(const { VescIfAbi::MUTEX_LOCK.slot_index() })
            && presence.contains_index(const { VescIfAbi::MUTEX_UNLOCK.slot_index() }))
    {
        return false;
    }
    if <P::Imu as crate::ImuReadHandler<P::Shared>>::ENABLED
        && !presence.contains_index(const { VescIfAbi::IMU_SET_READ_CALLBACK.slot_index() })
    {
        return false;
    }
    if <P::CustomConfig as crate::CustomConfigHandler<P::Shared>>::ENABLED
        && !(presence.contains_index(const { VescIfAbi::CONF_CUSTOM_ADD_CONFIG.slot_index() })
            && presence.contains_index(const { VescIfAbi::CONF_CUSTOM_CLEAR_CONFIGS.slot_index() }))
    {
        return false;
    }
    if <P::AppData as crate::AppDataHandler<P::Shared>>::ENABLED
        && !presence.contains_index(const { VescIfAbi::SET_APP_DATA_HANDLER.slot_index() })
    {
        return false;
    }
    true
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
fn register_package_callbacks<P: VescPackage>(
    info: &ffi::LibInfo,
    trampolines: PackageTrampolines,
    registered: &mut RegisteredCallbacks,
) -> Result<(), PackageStartError> {
    let image = ffi::NativeImage::from_info(info);
    let bindings = crate::bindings::RealBindings;

    if <P::CustomConfig as crate::CustomConfigHandler<P::Shared>>::ENABLED {
        let len = <P::CustomConfig as crate::CustomConfigHandler<P::Shared>>::LEN;
        if len > MAX_CUSTOM_CONFIG_LEN {
            return Err(PackageStartError::CustomConfigTooLarge);
        }
        let (Some(get_addr), Some(set_addr), Some(xml_addr)) = (
            trampolines.custom_config_get,
            trampolines.custom_config_set,
            trampolines.custom_config_xml,
        ) else {
            return Err(PackageStartError::LoaderUnavailable);
        };
        // SAFETY: `vesc_package!` emits package-local custom-config trampolines
        // matching VESC's exact C ABI, resolved against `image`.
        let get = unsafe {
            core::mem::transmute::<usize, ffi::CustomConfigGet>(image.resolve_addr(get_addr))
        };
        // SAFETY: same trampoline contract for `set_cfg`.
        let set = unsafe {
            core::mem::transmute::<usize, ffi::CustomConfigSet>(image.resolve_addr(set_addr))
        };
        // SAFETY: same trampoline contract for `get_cfg_xml`.
        let xml = unsafe {
            core::mem::transmute::<usize, ffi::CustomConfigXml>(image.resolve_addr(xml_addr))
        };
        // SAFETY: `VESC_IF` is live during startup and callbacks remain valid until stop.
        unsafe {
            crate::bindings::CustomConfigBindings::register_custom_config_callbacks(
                &bindings, get, set, xml,
            );
        }
        #[cfg(all(feature = "test-support", not(test)))]
        crate::test_ffi::register_custom_config_len(len);
        registered.custom_config = true;
    }

    if <P::AppData as crate::AppDataHandler<P::Shared>>::ENABLED {
        let Some(addr) = trampolines.app_data else {
            return Err(PackageStartError::LoaderUnavailable);
        };
        #[cfg(not(target_arch = "arm"))]
        if !crate::runtime::try_claim_host_app_data() {
            return Err(PackageStartError::AppDataHandlerAlreadyRegistered);
        }
        // SAFETY: `vesc_package!` emits a package-local app-data trampoline
        // matching VESC's exact C ABI, resolved against `image`.
        let handler =
            unsafe { core::mem::transmute::<usize, ffi::AppDataHandler>(image.resolve_addr(addr)) };
        // SAFETY: handler is a static package trampoline valid until stop.
        if !unsafe { crate::bindings::AppDataBindings::set_app_data_handler(&bindings, handler) } {
            #[cfg(not(target_arch = "arm"))]
            crate::runtime::release_host_app_data();
            return Err(PackageStartError::AppDataHandlerRejected);
        }
        registered.app_data = true;
    }

    if <P::Imu as crate::ImuReadHandler<P::Shared>>::ENABLED {
        let Some(addr) = trampolines.imu_read else {
            return Err(PackageStartError::LoaderUnavailable);
        };
        // SAFETY: `vesc_package!` emits a package-local IMU trampoline
        // matching VESC's exact C ABI, resolved against `image`.
        let callback = unsafe {
            core::mem::transmute::<usize, ffi::ImuReadCallback>(image.resolve_addr(addr))
        };
        // SAFETY: `VESC_IF` is live during startup and callback remains valid until stop.
        unsafe {
            crate::bindings::ImuReadCallbackBindings::set_imu_read_callback_handler(
                &bindings, callback,
            );
        }
        registered.imu = true;
    }

    Ok(())
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
fn clear_enabled_callbacks<P: VescPackage>() {
    let bindings = crate::bindings::RealBindings;
    if <P::Imu as crate::ImuReadHandler<P::Shared>>::ENABLED {
        // SAFETY: clears the IMU callback registered for `P`.
        unsafe { crate::bindings::ImuReadCallbackBindings::clear_imu_read_callback(&bindings) };
    }
    if <P::AppData as crate::AppDataHandler<P::Shared>>::ENABLED {
        // SAFETY: clears the app-data callback registered for `P`.
        let _ = unsafe { crate::bindings::AppDataBindings::clear_app_data_handler(&bindings) };
        #[cfg(not(target_arch = "arm"))]
        crate::runtime::release_host_app_data();
    }
    if <P::CustomConfig as crate::CustomConfigHandler<P::Shared>>::ENABLED {
        // SAFETY: clears the custom-config callbacks registered for `P`.
        unsafe { crate::bindings::CustomConfigBindings::clear_custom_configs(&bindings) };
    }
}

/// Live host-test package installation owning both the retained header and payload.
#[cfg(all(feature = "test-support", not(test), not(target_arch = "arm")))]
pub(crate) struct HostStartedPackage<P: VescPackage> {
    header: NonNull<crate::runtime::FirmwareRuntimeHeader>,
    payload: NonNull<crate::runtime::FirmwareRuntimePayload<P>>,
    _info: crate::rust_alloc::boxed::Box<ffi::LibInfo>,
}

#[cfg(all(feature = "test-support", not(test), not(target_arch = "arm")))]
impl<P: VescPackage> HostStartedPackage<P> {
    pub(crate) fn payload(&self) -> &crate::runtime::FirmwareRuntimePayload<P> {
        // SAFETY: `self` keeps the host payload live until `stop()` runs.
        unsafe { self.payload.as_ref() }
    }

    pub(crate) fn stop(self) -> crate::PackageStopDisposition {
        // SAFETY: `self.header` was registered by `start_host_payload` for `P`.
        let header = unsafe { self.header.as_ref() };
        if !header.lifecycle.begin_stop() {
            return crate::PackageStopDisposition::Drop;
        }
        header.flags.disable_all();
        #[cfg(all(feature = "test-support", not(test)))]
        crate::runtime::disable_callback_dispatch();
        clear_enabled_callbacks::<P>();
        // SAFETY: exclusive `Stopping` ownership precedes drain.
        if let Some(payload) = (unsafe { header.payload_ref::<P>() })
            // SAFETY: the same exclusive `Stopping` ownership grants thread-group access.
            && let Some(threads) = (unsafe { payload.meta.take_threads() })
        {
            threads.terminate_reverse(&crate::thread::ThreadApi::new(
                crate::thread::RealThreadBindings,
            ));
        }
        crate::runtime::clear_active_host_header(self.header);
        let payload = header.finish_stop_and_take_payload::<P>();
        header.gpio_leases.clear();
        crate::gpio::reset_leases();
        let Some(mut payload) = payload else {
            return crate::PackageStopDisposition::Drop;
        };
        // SAFETY: all active guards drained; `payload` is exclusively owned.
        let payload_mut = unsafe { payload.as_mut() };
        let disposition = P::stop(
            &mut payload_mut.shared,
            payload_mut.imu.get_mut(),
            payload_mut.app_data.handler_mut(),
        );
        match disposition {
            crate::PackageStopDisposition::Drop => {
                // SAFETY: stop owns `payload` exclusively and reported it safe to free.
                unsafe { crate::runtime::drop_and_free_payload::<P>(payload) };
            }
            crate::PackageStopDisposition::Retain => {}
        }
        disposition
    }
}

/// Initialize, start, and register callbacks for a host-owned `FirmwareRuntimePayload<P>`.
#[cfg(all(feature = "test-support", not(test), not(target_arch = "arm")))]
pub(crate) fn start_host_payload<P: VescPackage>(
    fw: &crate::Firmware,
) -> Result<HostStartedPackage<P>, PackageStartError> {
    let payload_nn =
        crate::runtime::alloc_payload_uninit::<P>().ok_or(PackageStartError::AllocationFailed)?;
    let payload_ptr = payload_nn.as_ptr();
    // SAFETY: `payload_ptr` is uniquely owned uninitialized `Box` storage.
    unsafe { crate::runtime::init_payload_meta_and_reply::<P>(payload_ptr) };

    let tokens = {
        let mut io = crate::FirmwareEffects::new_for_test();
        // SAFETY: `payload_ptr` is exclusively owned and domain slots are uninitialized.
        let (shared_uninit, imu_uninit, app_data_uninit) =
            unsafe { crate::runtime::payload_domain_slots_mut::<P>(payload_ptr) };
        let mut init = PayloadInit::<P>::new(shared_uninit, imu_uninit, app_data_uninit);
        let tokens = match P::init_payload(&mut init, fw, &mut io) {
            Ok(tokens) => tokens,
            Err(err) => {
                drop(init);
                // SAFETY: domain slots were dropped by `init`; free partial payload.
                unsafe { crate::runtime::drop_and_free_partial_payload::<P>(payload_nn) };
                return Err(err);
            }
        };
        if let Err(err) = init.finalize_and_disarm() {
            drop(init);
            // SAFETY: domain slots were dropped by `init`; free partial payload.
            unsafe { crate::runtime::drop_and_free_partial_payload::<P>(payload_nn) };
            return Err(err);
        }
        tokens
    };

    let mut info_box = crate::rust_alloc::boxed::Box::new(ffi::LibInfo {
        stop_fun: Some(package_stop::<P>),
        arg: core::ptr::null_mut(),
        base_addr: 0,
    });
    let header_box = crate::rust_alloc::boxed::Box::new(
        crate::runtime::FirmwareRuntimeHeader::new_installing(payload_ptr.cast()),
    );
    // SAFETY: retained in `HOST_SLOTS` as the slot's `'static` host header.
    let header_nn =
        unsafe { NonNull::new_unchecked(crate::rust_alloc::boxed::Box::into_raw(header_box)) };
    crate::runtime::register_host_runtime_header::<P>(&info_box, header_nn);
    info_box.arg = header_nn.as_ptr().cast();
    // SAFETY: `header_nn` stays retained for `'static`.
    let header: &'static crate::runtime::FirmwareRuntimeHeader = unsafe { header_nn.as_ref() };

    let start_res = {
        // SAFETY: `payload_ptr` is fully initialized and owned here.
        let payload_ref = unsafe { &*payload_ptr };
        let mut io = crate::FirmwareEffects::new_for_test();
        let mut ctx = PackageStartContext::<P> {
            info: core::ptr::from_mut(&mut *info_box).cast(),
            header,
            shared: &payload_ref.shared,
            io: &mut io,
            threads: None,
            data_recorder_taken: false,
            extension_image_pinned: false,
        };
        let res = P::start(&mut ctx, tokens);
        if let Some(threads) = ctx.threads.take() {
            // SAFETY: exclusive ownership during `start_host_payload`.
            unsafe { (*payload_ptr).meta.install_threads(threads) };
        }
        res
    };

    #[expect(
        clippy::as_conversions,
        reason = "host trampoline table needs function pointer addresses"
    )]
    let trampolines = PackageTrampolines {
        imu_read: <P::Imu as crate::ImuReadHandler<P::Shared>>::ENABLED
            .then_some(host_imu_trampoline::<P> as *const () as usize),
        app_data: <P::AppData as crate::AppDataHandler<P::Shared>>::ENABLED
            .then_some(host_app_data_trampoline::<P> as *const () as usize),
        custom_config_get: <P::CustomConfig as crate::CustomConfigHandler<P::Shared>>::ENABLED
            .then_some(host_custom_config_get_trampoline::<P> as *const () as usize),
        custom_config_set: <P::CustomConfig as crate::CustomConfigHandler<P::Shared>>::ENABLED
            .then_some(host_custom_config_set_trampoline::<P> as *const () as usize),
        custom_config_xml: <P::CustomConfig as crate::CustomConfigHandler<P::Shared>>::ENABLED
            .then_some(host_custom_config_xml_trampoline::<P> as *const () as usize),
    };

    let mut registered = RegisteredCallbacks::default();
    let outcome = start_res
        .and_then(|()| register_package_callbacks::<P>(&info_box, trampolines, &mut registered));

    if let Err(err) = outcome {
        registered.clear_registered();
        let _ = header.lifecycle.begin_stop();
        header.flags.disable_all();
        header.gpio_leases.clear();
        crate::runtime::clear_active_host_header(header_nn);
        // SAFETY: exclusive ownership after failed start.
        if let Some(threads) = unsafe { (*payload_ptr).meta.take_threads() } {
            threads.terminate_reverse(&crate::thread::ThreadApi::new(
                crate::thread::RealThreadBindings,
            ));
        }
        let _ = header.lifecycle.finish_start(false);
        if let Some(payload) = header.finish_stop_and_take_payload::<P>() {
            // SAFETY: `payload` is fully initialized and uniquely owned here.
            unsafe { crate::runtime::drop_and_free_payload::<P>(payload) };
        }
        return Err(err);
    }

    let _ = header.lifecycle.finish_start(true);
    Ok(HostStartedPackage {
        header: header_nn,
        payload: payload_nn,
        _info: info_box,
    })
}

#[cfg(all(feature = "test-support", not(test), not(target_arch = "arm")))]
unsafe extern "C" fn host_imu_trampoline<P: VescPackage>(
    acc: *mut f32,
    gyro: *mut f32,
    mag: *mut f32,
    dt: f32,
) {
    // SAFETY: host mock passes valid 3-float buffers.
    unsafe { dispatch_imu_read::<P>(acc, gyro, mag, dt) };
}

#[cfg(all(feature = "test-support", not(test), not(target_arch = "arm")))]
unsafe extern "C" fn host_app_data_trampoline<P: VescPackage>(data: *mut u8, len: u32) {
    // SAFETY: host mock passes a valid `len`-byte buffer.
    unsafe { dispatch_app_data::<P>(data, len) };
}

#[cfg(all(feature = "test-support", not(test), not(target_arch = "arm")))]
unsafe extern "C" fn host_custom_config_get_trampoline<P: VescPackage>(
    buffer: *mut u8,
    is_default: bool,
) -> core::ffi::c_int {
    // SAFETY: host mock passes a writable `LEN`-byte buffer.
    unsafe { dispatch_custom_config_get::<P>(buffer, is_default) }
}

#[cfg(all(feature = "test-support", not(test), not(target_arch = "arm")))]
unsafe extern "C" fn host_custom_config_set_trampoline<P: VescPackage>(buffer: *mut u8) -> bool {
    // SAFETY: host mock passes a readable `LEN`-byte buffer.
    unsafe { dispatch_custom_config_set::<P>(buffer) }
}

#[cfg(all(feature = "test-support", not(test), not(target_arch = "arm")))]
unsafe extern "C" fn host_custom_config_xml_trampoline<P: VescPackage>(
    buffer: *mut *mut u8,
) -> core::ffi::c_int {
    // SAFETY: host mock passes a writable XML output pointer slot.
    unsafe { dispatch_custom_config_xml::<P>(buffer) }
}

/// Run the unified declarative package startup sequence for ARM and host.
///
/// # Safety
///
/// `info` must be null or point to live, exclusively borrowed loader metadata
/// valid for the duration of package initialization. `trampolines` must supply
/// package-local C ABI addresses for every callback domain where `ENABLED` is
/// `true`.
#[doc(hidden)]
pub unsafe fn run_package_init<P: VescPackage>(
    info: *mut crate::LoaderInfo,
    trampolines: PackageTrampolines,
) -> bool {
    // SAFETY: caller upholds the loader metadata contract for startup.
    let Some(info_ref) = (unsafe { crate::loader_info_mut(info.cast()) }) else {
        return false;
    };
    if info_ref.stop_fun.is_some() {
        return false;
    }

    #[cfg(not(any(test, feature = "test-support", target_arch = "arm")))]
    {
        let _ = trampolines;
        false
    }

    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    {
        #[cfg(all(not(test), target_arch = "arm"))]
        if !has_required_lifecycle_slots::<P>() {
            return false;
        }

        #[cfg(not(target_arch = "arm"))]
        if crate::runtime::prepare_host_slot_install(info_ref).is_err() {
            return false;
        }

        let Some(payload_uninit_ptr) = crate::runtime::alloc_payload_uninit::<P>() else {
            return false;
        };
        let payload_ptr = payload_uninit_ptr.as_ptr();
        // SAFETY: `payload_ptr` points to aligned, exclusively owned uninitialized storage.
        unsafe {
            crate::runtime::init_payload_meta_and_reply::<P>(payload_ptr);
        }

        let fw = crate::Firmware::from_gpio_leases(None);
        let tokens = {
            let mut io = crate::FirmwareEffects::new_with_gpio_leases(None);
            // SAFETY: `payload_ptr` is exclusively owned and the three domain
            // slots have identical layout to `MaybeUninit<T>`.
            let (shared_uninit, imu_uninit, app_data_uninit) =
                unsafe { crate::runtime::payload_domain_slots_mut::<P>(payload_ptr) };
            let mut init = PayloadInit::<P>::new(shared_uninit, imu_uninit, app_data_uninit);
            let Ok(tokens) = P::init_payload(&mut init, &fw, &mut io) else {
                drop(init);
                // SAFETY: `meta` and `app_data.reply` were initialized above;
                // domain slots were dropped by `init`.
                unsafe { crate::runtime::drop_and_free_partial_payload::<P>(payload_uninit_ptr) };
                return false;
            };
            if init.finalize_and_disarm().is_err() {
                drop(init);
                // SAFETY: same partial-cleanup contract as above.
                unsafe { crate::runtime::drop_and_free_partial_payload::<P>(payload_uninit_ptr) };
                return false;
            }
            tokens
        };

        #[cfg(target_arch = "arm")]
        let Some(header_nn) = ({
            // SAFETY: `ffi::malloc` is the firmware allocator slot and
            // `payload_ptr` is the fully initialized, unpublished runtime payload.
            unsafe { crate::runtime::alloc_firmware_header_with(ffi::malloc, payload_ptr.cast()) }
        }) else {
            // SAFETY: all fields of `payload_uninit_ptr` are initialized and unpublished.
            unsafe { crate::runtime::drop_and_free_payload::<P>(payload_uninit_ptr) };
            return false;
        };
        #[cfg(not(target_arch = "arm"))]
        let header_nn = {
            let boxed = crate::rust_alloc::boxed::Box::new(
                crate::runtime::FirmwareRuntimeHeader::new_installing(payload_ptr.cast()),
            );
            // SAFETY: `Box::into_raw` returns a non-null aligned pointer retained in `HOST_SLOTS`.
            let header_nn =
                unsafe { NonNull::new_unchecked(crate::rust_alloc::boxed::Box::into_raw(boxed)) };
            crate::runtime::register_host_runtime_header::<P>(info_ref, header_nn);
            header_nn
        };

        // SAFETY: `header_nn` stays retained as the `'static` tombstone header.
        let header: &'static crate::runtime::FirmwareRuntimeHeader = unsafe { header_nn.as_ref() };

        info_ref.arg = header_nn.as_ptr().cast();
        info_ref.stop_fun = Some(crate::firmware::stop_handler_for_loader(
            info_ref,
            package_stop::<P>,
        ));

        let (start_res, spawned_threads, extension_image_pinned) = {
            // SAFETY: `header` holds the `Installing` `active = 1` hold keeping payload live.
            let payload_ref = unsafe { &*payload_ptr };
            #[cfg(target_arch = "arm")]
            let leases = Some(&header.gpio_leases);
            #[cfg(not(target_arch = "arm"))]
            let leases = None;
            let mut io = crate::FirmwareEffects::new_with_gpio_leases(leases);

            let mut ctx = PackageStartContext::<P> {
                info,
                header,
                shared: &payload_ref.shared,
                io: &mut io,
                threads: None,
                data_recorder_taken: false,
                extension_image_pinned: false,
            };
            let res = P::start(&mut ctx, tokens);
            (res, ctx.threads.take(), ctx.extension_image_pinned)
        };

        if let Some(threads) = spawned_threads {
            // SAFETY: startup holds exclusive `Installing` ownership.
            unsafe { (*payload_ptr).meta.install_threads(threads) };
        }

        let mut registered = RegisteredCallbacks::default();
        let outcome = start_res
            .and_then(|()| register_package_callbacks::<P>(info_ref, trampolines, &mut registered));

        if outcome.is_ok() {
            return header.lifecycle.finish_start(true);
        }

        // SAFETY: the `Installing` hold keeps `header_nn` and `payload_ptr` live here.
        unsafe { roll_back_failed_start::<P>(info_ref, header_nn, payload_ptr, &mut registered) };
        // `VESC_IF` cannot unregister LispBM extensions once accepted during
        // `P::start`. After `roll_back_failed_start` has cleared callbacks,
        // flags, threads, payload, GPIO leases, and `info.stop_fun`, return
        // `true` solely so VESC's loader keeps the ELF code image mapped for
        // those pinned, now-inert extension trampolines (which observe the
        // stopped tombstone header and return `nil`). No half-initialized
        // threads or callbacks remain running.
        extension_image_pinned
    }
}

/// Undo a package start whose payload was installed but whose start or callback registration failed.
///
/// # Safety
///
/// `header_nn` and `payload_ptr` must be the header and payload installed by
/// [`run_package_init`] for `P`, and the caller must still hold the `Installing` hold.
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
unsafe fn roll_back_failed_start<P: VescPackage>(
    info: &mut ffi::LibInfo,
    header_nn: NonNull<crate::runtime::FirmwareRuntimeHeader>,
    payload_ptr: *mut crate::runtime::FirmwareRuntimePayload<P>,
    registered: &mut RegisteredCallbacks,
) {
    // SAFETY: the caller's `Installing` hold keeps the header live until drain.
    let header = unsafe { header_nn.as_ref() };
    info.stop_fun = None;
    registered.clear_registered();
    let _ = header.lifecycle.begin_stop();
    header.flags.disable_all();
    #[cfg(not(target_arch = "arm"))]
    crate::runtime::clear_active_host_header(header_nn);
    // SAFETY: `Installing` hold still keeps payload live until drain.
    if let Some(threads) = unsafe { (*payload_ptr).meta.take_threads() } {
        threads.terminate_reverse(&crate::thread::ThreadApi::new(
            crate::thread::RealThreadBindings,
        ));
    }
    let _ = header.lifecycle.finish_start(false);
    if let Some(payload) = header.finish_stop_and_take_payload::<P>() {
        // SAFETY: stop drained all active guards and uniquely owns `payload`.
        unsafe { crate::runtime::drop_and_free_payload::<P>(payload) };
    }
    header.gpio_leases.clear();
}

/// Firmware loader stop trampoline for a [`VescPackage`].
///
/// # Safety
///
/// `arg` must be null or the `LibInfo.arg` handle installed by
/// [`run_package_init`] for package type `P`.
pub unsafe extern "C" fn package_stop<P: VescPackage>(arg: *mut c_void) {
    #[cfg(not(any(test, feature = "test-support", target_arch = "arm")))]
    {
        let _ = (arg, core::marker::PhantomData::<P>);
    }

    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    {
        let Some(header) = crate::runtime::header_from_raw_arg(arg) else {
            return;
        };
        if !header.lifecycle.begin_stop() {
            return;
        }
        header.flags.disable_all();
        #[cfg(all(not(target_arch = "arm"), feature = "test-support", not(test)))]
        crate::runtime::disable_callback_dispatch();
        clear_enabled_callbacks::<P>();

        // SAFETY: exclusive `Stopping` ownership precedes drain, so `payload` is live.
        if let Some(payload) = (unsafe { header.payload_ref::<P>() })
            // SAFETY: the same exclusive `Stopping` ownership grants thread-group access.
            && let Some(threads) = (unsafe { payload.meta.take_threads() })
        {
            threads.terminate_reverse(&crate::thread::ThreadApi::new(
                crate::thread::RealThreadBindings,
            ));
        }

        #[cfg(not(target_arch = "arm"))]
        crate::runtime::clear_active_host_header(NonNull::from(header));

        let payload = header.finish_stop_and_take_payload::<P>();
        header.gpio_leases.clear();
        crate::gpio::reset_leases();

        let Some(mut payload) = payload else {
            return;
        };

        // SAFETY: all active lifecycle guards drained to zero and `payload` is
        // now exclusively owned by stop.
        let payload_mut = unsafe { payload.as_mut() };
        let disposition = P::stop(
            &mut payload_mut.shared,
            payload_mut.imu.get_mut(),
            payload_mut.app_data.handler_mut(),
        );
        match disposition {
            crate::PackageStopDisposition::Drop => {
                // SAFETY: stop owns `payload` exclusively and reported it safe to free.
                unsafe { crate::runtime::drop_and_free_payload::<P>(payload) };
            }
            crate::PackageStopDisposition::Retain => {}
        }
    }
}

/// Dispatch a firmware IMU read callback directly to `P::Imu`.
///
/// # Safety
///
/// `acc`, `gyro`, and `mag` must be valid 3-float buffers for the duration of
/// the callback, as guaranteed by VESC's IMU read callback C ABI.
#[doc(hidden)]
pub unsafe fn dispatch_imu_read<P: VescPackage>(
    acc: *mut f32,
    gyro: *mut f32,
    mag: *mut f32,
    dt: f32,
) {
    #[cfg(not(any(test, feature = "test-support", target_arch = "arm")))]
    {
        let _ = (acc, gyro, mag, dt);
    }
    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    {
        if !<P::Imu as crate::ImuReadHandler<P::Shared>>::ENABLED {
            return;
        }
        // SAFETY: firmware upholds the 3-float IMU buffer contract.
        unsafe {
            crate::imu::dispatch_imu_read_for_package::<P>(
                active_header_program(),
                acc,
                gyro,
                mag,
                dt,
            );
        }
    }
}

/// Dispatch a firmware app-data callback directly to `P::AppData`.
///
/// # Safety
///
/// `data` must be null with `len == 0` or point to `len` readable bytes for the
/// duration of this callback.
#[doc(hidden)]
pub unsafe fn dispatch_app_data<P: VescPackage>(data: *mut u8, len: u32) {
    #[cfg(not(any(test, feature = "test-support", target_arch = "arm")))]
    {
        let _ = (data, len);
    }
    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    {
        if !<P::AppData as crate::AppDataHandler<P::Shared>>::ENABLED {
            return;
        }
        // SAFETY: firmware upholds the readable `len`-byte app-data buffer contract.
        unsafe {
            crate::firmware::dispatch_app_data_for_package::<P>(active_header_program(), data, len);
        }
    }
}

/// Dispatch a firmware custom-config `get_cfg` callback directly to `P::CustomConfig`.
///
/// # Safety
///
/// `buffer` must point to `LEN` writable bytes when firmware expects a config copy.
#[doc(hidden)]
pub unsafe fn dispatch_custom_config_get<P: VescPackage>(
    buffer: *mut u8,
    is_default: bool,
) -> core::ffi::c_int {
    #[cfg(not(any(test, feature = "test-support", target_arch = "arm")))]
    {
        let _ = (buffer, is_default);
        0
    }
    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    {
        if !<P::CustomConfig as crate::CustomConfigHandler<P::Shared>>::ENABLED {
            return 0;
        }
        // SAFETY: firmware supplies a writable `LEN`-byte config buffer.
        unsafe {
            crate::firmware::dispatch_custom_config_get_for_package::<P>(
                active_header_program(),
                buffer,
                is_default,
            )
        }
    }
}

/// Dispatch a firmware custom-config `set_cfg` callback directly to `P::CustomConfig`.
///
/// # Safety
///
/// `buffer` must point to `LEN` readable config bytes for the duration of this call.
#[doc(hidden)]
pub unsafe fn dispatch_custom_config_set<P: VescPackage>(buffer: *mut u8) -> bool {
    #[cfg(not(any(test, feature = "test-support", target_arch = "arm")))]
    {
        let _ = buffer;
        false
    }
    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    {
        if !<P::CustomConfig as crate::CustomConfigHandler<P::Shared>>::ENABLED {
            return false;
        }
        // SAFETY: firmware supplies a readable `LEN`-byte config buffer.
        unsafe {
            crate::firmware::dispatch_custom_config_set_for_package::<P>(
                active_header_program(),
                buffer,
            )
        }
    }
}

/// Dispatch a firmware custom-config `get_cfg_xml` callback directly to `P::CustomConfig`.
///
/// # Safety
///
/// `buffer` must point to one writable output pointer slot.
#[doc(hidden)]
pub unsafe fn dispatch_custom_config_xml<P: VescPackage>(buffer: *mut *mut u8) -> core::ffi::c_int {
    if !<P::CustomConfig as crate::CustomConfigHandler<P::Shared>>::ENABLED {
        return 0;
    }
    // SAFETY: firmware supplies one writable output pointer slot.
    unsafe { crate::firmware::dispatch_custom_config_xml_for_package::<P>(buffer) }
}

mod macros;

#[cfg(test)]
mod tests;

#[cfg(test)]
mod optional_service_tests {
    use super::ServiceStatus;

    #[test]
    fn service_status_combinators_preserve_active_unavailable_and_failed_states() {
        let active: ServiceStatus<u32, &'static str> = ServiceStatus::from_option(Some(10));
        assert!(active.is_active());
        assert!(!active.is_unavailable());
        assert!(!active.is_failed());
        assert_eq!(active.as_ref().active(), Some(&10));
        assert_eq!(active.map(|v| v * 2).active(), Some(20));
        assert_eq!(
            active
                .and_then(|v| ServiceStatus::Active(v + 5))
                .into_result(|| "missing"),
            Ok(15)
        );

        let unavailable: ServiceStatus<u32, &'static str> = ServiceStatus::from_option(None);
        assert!(unavailable.is_unavailable());
        assert_eq!(unavailable.error(), None);
        assert_eq!(
            unavailable.into_result(|| "unavailable"),
            Err("unavailable")
        );

        let failed: ServiceStatus<u32, u8> = ServiceStatus::from_optional_result(Some(Err(7)));
        assert!(failed.is_failed());
        assert_eq!(failed.map_err(|e| e + 1).error(), Some(8));
        assert_eq!(
            ServiceStatus::<u32, u8>::from_optional_result(None),
            ServiceStatus::Unavailable
        );
        assert_eq!(
            ServiceStatus::<u32, u8>::from_result(Ok(3)),
            ServiceStatus::Active(3)
        );
    }
}
