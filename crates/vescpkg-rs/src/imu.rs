//! IMU helpers built on firmware IMU table slots.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use crate::types::{
    ImuAcceleration, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ, ImuAngularRate,
    ImuAngularRatePitch, ImuAngularRateRoll, ImuAngularRateYaw, ImuAttitude, ImuMagneticField,
    ImuMagneticFieldX, ImuMagneticFieldY, ImuMagneticFieldZ, ImuOrientation, ImuQuaternion,
    ImuReadSample,
};
use crate::units::{AccelerationG, Angle, AngularVelocity, MagneticFluxDensity, VescSeconds};
use core::marker::PhantomData;
#[cfg(not(target_arch = "arm"))]
use core::sync::atomic::AtomicBool;
#[cfg(not(target_arch = "arm"))]
use core::sync::atomic::Ordering;
use vescpkg_rs_sys::raw::AttitudeInfo;

impl ImuReadSample {
    /// Copy and validate one firmware IMU callback sample.
    ///
    /// # Safety
    ///
    /// Each non-null pointer must refer to three readable `f32` values for this call.
    pub(crate) unsafe fn from_raw(
        acc: *mut f32,
        gyro: *mut f32,
        mag: *mut f32,
        dt: f32,
    ) -> Option<Self> {
        if !dt.is_finite() || dt <= 0.0 {
            return None;
        }
        // SAFETY: the caller guarantees each non-null input points to three readable floats.
        let acceleration = unsafe { crate::firmware_array::<f32, 3>(acc.cast_const()) }?;
        // SAFETY: the caller guarantees each non-null input points to three readable floats.
        let angular_rate = unsafe { crate::firmware_array::<f32, 3>(gyro.cast_const()) }?;
        // SAFETY: the caller guarantees each non-null input points to three readable floats.
        let magnetic_field = unsafe { crate::firmware_array::<f32, 3>(mag.cast_const()) }?;
        if !acceleration.iter().all(|value| value.is_finite())
            || !angular_rate.iter().all(|value| value.is_finite())
            || !magnetic_field.iter().all(|value| value.is_finite())
        {
            return None;
        }
        Some(Self::from_parts(
            ImuAcceleration::from_axes(
                ImuAccelerationX::new(AccelerationG::from_g(acceleration[0])),
                ImuAccelerationY::new(AccelerationG::from_g(acceleration[1])),
                ImuAccelerationZ::new(AccelerationG::from_g(acceleration[2])),
            ),
            ImuAngularRate::from_axes(
                ImuAngularRateRoll::new(AngularVelocity::from_radians_per_second(angular_rate[0])),
                ImuAngularRatePitch::new(AngularVelocity::from_radians_per_second(angular_rate[1])),
                ImuAngularRateYaw::new(AngularVelocity::from_radians_per_second(angular_rate[2])),
            ),
            ImuMagneticField::from_axes(
                ImuMagneticFieldX::new(MagneticFluxDensity::from_microteslas(magnetic_field[0])),
                ImuMagneticFieldY::new(MagneticFluxDensity::from_microteslas(magnetic_field[1])),
                ImuMagneticFieldZ::new(MagneticFluxDensity::from_microteslas(magnetic_field[2])),
            ),
            VescSeconds::from_seconds(dt),
        ))
    }
}

#[cfg(not(target_arch = "arm"))]
static IMU_READ_CALLBACK_REGISTERED: AtomicBool = AtomicBool::new(false);
#[cfg(not(target_arch = "arm"))]
static IMU_LEASE_CALLBACK_ACTIVE: AtomicBool = AtomicBool::new(false);

#[cfg(not(target_arch = "arm"))]
#[cfg_attr(test, allow(dead_code))]
pub(crate) fn disable_callback_dispatch() {
    IMU_LEASE_CALLBACK_ACTIVE.store(false, Ordering::Release);
}

#[cfg(not(target_arch = "arm"))]
fn is_imu_lease_callback_active() -> bool {
    IMU_LEASE_CALLBACK_ACTIVE.load(Ordering::Acquire)
}

#[cfg(target_arch = "arm")]
fn is_imu_lease_callback_active() -> bool {
    crate::runtime::current_callback_flags()
        .is_some_and(|flags| flags.is_set(crate::runtime::flag_bits::IMU_LEASE_ACTIVE))
}

/// Copied state from one firmware `ATTITUDE_INFO` value.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FirmwareAhrsSnapshot {
    orientation: ImuOrientation,
    attitude: ImuAttitude,
    integral_feedback: ImuAngularRate,
    acceleration_magnitude: AccelerationG,
    initial_update_done: bool,
    acceleration_confidence_decay: f32,
    proportional_gain: f32,
    integral_gain: f32,
    madgwick_beta: f32,
}

/// Parameters applied to an owned firmware AHRS state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FirmwareAhrsParameters {
    acceleration_confidence_decay: f32,
    proportional_gain: f32,
    integral_gain: f32,
    madgwick_beta: f32,
}

impl FirmwareAhrsParameters {
    /// Construct checked AHRS parameters.
    pub fn try_new(
        acceleration_confidence_decay: f32,
        proportional_gain: f32,
        integral_gain: f32,
        madgwick_beta: f32,
    ) -> Result<Self, FirmwareAhrsError> {
        let parameters = Self {
            acceleration_confidence_decay,
            proportional_gain,
            integral_gain,
            madgwick_beta,
        };
        parameters
            .is_valid()
            .then_some(parameters)
            .ok_or(FirmwareAhrsError::InvalidParameter)
    }

    /// Return the SDK defaults used when no firmware gains are supplied.
    #[must_use]
    pub const fn defaults() -> Self {
        Self {
            acceleration_confidence_decay: 0.0,
            proportional_gain: 2.0,
            integral_gain: 0.05,
            madgwick_beta: 0.1,
        }
    }

    /// Return the accelerometer confidence decay.
    #[must_use]
    pub const fn acceleration_confidence_decay(self) -> f32 {
        self.acceleration_confidence_decay
    }

    /// Return the Mahony proportional gain.
    #[must_use]
    pub const fn proportional_gain(self) -> f32 {
        self.proportional_gain
    }

    /// Return the Mahony integral gain.
    #[must_use]
    pub const fn integral_gain(self) -> f32 {
        self.integral_gain
    }

    /// Return the Madgwick beta parameter.
    #[must_use]
    pub const fn madgwick_beta(self) -> f32 {
        self.madgwick_beta
    }

    const fn is_valid(self) -> bool {
        self.acceleration_confidence_decay.is_finite()
            && self.proportional_gain.is_finite()
            && self.integral_gain.is_finite()
            && self.madgwick_beta.is_finite()
            && self.acceleration_confidence_decay >= 0.0
            && self.proportional_gain >= 0.0
            && self.integral_gain >= 0.0
            && self.madgwick_beta >= 0.0
    }
}

impl Default for FirmwareAhrsParameters {
    fn default() -> Self {
        Self::defaults()
    }
}

impl FirmwareAhrsSnapshot {
    /// Return the copied quaternion orientation.
    #[must_use]
    pub const fn orientation(self) -> ImuOrientation {
        self.orientation
    }

    /// Return the copied firmware-derived roll, pitch, and yaw angles.
    #[must_use]
    pub const fn attitude(self) -> ImuAttitude {
        self.attitude
    }

    /// Return the copied integral feedback in radians per second.
    #[must_use]
    pub const fn integral_feedback(self) -> ImuAngularRate {
        self.integral_feedback
    }

    /// Return the copied filtered acceleration magnitude in g.
    #[must_use]
    pub const fn acceleration_magnitude(self) -> AccelerationG {
        self.acceleration_magnitude
    }

    /// Return whether firmware has completed its initial orientation update.
    #[must_use]
    pub const fn initial_update_done(self) -> bool {
        self.initial_update_done
    }

    /// Return the copied accelerometer confidence decay parameter.
    #[must_use]
    pub const fn acceleration_confidence_decay(self) -> f32 {
        self.acceleration_confidence_decay
    }

    /// Return the copied Mahony proportional gain.
    #[must_use]
    pub const fn proportional_gain(self) -> f32 {
        self.proportional_gain
    }

    /// Return the copied Mahony integral gain.
    #[must_use]
    pub const fn integral_gain(self) -> f32 {
        self.integral_gain
    }

    /// Return the copied Madgwick beta parameter.
    #[must_use]
    pub const fn madgwick_beta(self) -> f32 {
        self.madgwick_beta
    }
}

/// Failure returned before a firmware AHRS update crosses the ABI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FirmwareAhrsError {
    /// One vector contains a non-finite value or has no measurable magnitude.
    InvalidVector,
    /// The update period is non-finite or not positive.
    InvalidPeriod,
    /// A gain or confidence parameter is non-finite or negative.
    InvalidParameter,
}

impl core::fmt::Display for FirmwareAhrsError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidVector => {
                formatter.write_str("firmware AHRS vector must be finite and non-zero")
            }
            Self::InvalidPeriod => {
                formatter.write_str("firmware AHRS period must be finite and positive")
            }
            Self::InvalidParameter => {
                formatter.write_str("firmware AHRS parameters must be finite and non-negative")
            }
        }
    }
}

impl core::error::Error for FirmwareAhrsError {}

/// Owned firmware AHRS state backed by the pinned `ATTITUDE_INFO` ABI.
pub struct FirmwareAhrs {
    attitude: AttitudeInfo,
    parameters: FirmwareAhrsParameters,
}

impl FirmwareAhrs {
    /// Construct and initialize one owned firmware AHRS state.
    #[must_use]
    pub fn new() -> Self {
        Self::with_parameters(FirmwareAhrsParameters::defaults())
    }

    /// Construct firmware AHRS state with explicit SDK-owned parameters.
    #[must_use]
    pub fn with_parameters(parameters: FirmwareAhrsParameters) -> Self {
        // SAFETY: ATTITUDE_INFO is a C struct containing only scalar fields; zero is a valid
        // temporary representation before the firmware initializer fills it.
        let mut attitude = unsafe { core::mem::zeroed::<AttitudeInfo>() };
        // SAFETY: `&raw mut attitude` is a valid aligned `AttitudeInfo` initialized by firmware.
        unsafe { crate::ffi::ahrs_init_attitude_info(&raw mut attitude) };
        let mut state = Self {
            attitude,
            parameters,
        };
        state.apply_parameters();
        state
    }

    /// Replace the SDK-owned parameters used by later updates.
    pub fn set_parameters(
        &mut self,
        parameters: FirmwareAhrsParameters,
    ) -> Result<(), FirmwareAhrsError> {
        if !parameters.is_valid() {
            return Err(FirmwareAhrsError::InvalidParameter);
        }
        self.parameters = parameters;
        self.apply_parameters();
        Ok(())
    }

    /// Return the parameters currently applied to the owned state.
    #[must_use]
    pub const fn parameters(&self) -> FirmwareAhrsParameters {
        self.parameters
    }

    /// Reset the owned firmware AHRS state to its firmware defaults.
    pub fn reset(&mut self) -> FirmwareAhrsSnapshot {
        // SAFETY: `&raw mut self.attitude` is a valid exclusively owned `AttitudeInfo`.
        unsafe { crate::ffi::ahrs_init_attitude_info(&raw mut self.attitude) };
        self.apply_parameters();
        self.snapshot()
    }

    /// Set the initial orientation from typed acceleration and magnetic vectors.
    pub fn update_initial_orientation(
        &mut self,
        acceleration: ImuAcceleration,
        magnetic: ImuMagneticField,
    ) -> Result<FirmwareAhrsSnapshot, FirmwareAhrsError> {
        let acceleration = acceleration_values(acceleration)?;
        let magnetic = magnetic_values(magnetic)?;
        // SAFETY: `acceleration` and `magnetic` are valid 3-float input arrays
        // and `&raw mut self.attitude` is exclusively owned for this call.
        unsafe {
            crate::ffi::ahrs_update_initial_orientation(
                acceleration.as_ptr(),
                magnetic.as_ptr(),
                &raw mut self.attitude,
            );
        };
        self.attitude.initialUpdateDone = 1;
        Ok(self.snapshot())
    }

    /// Apply one firmware Mahony update from a copied IMU sample.
    pub fn update_mahony(
        &mut self,
        sample: ImuReadSample,
    ) -> Result<FirmwareAhrsSnapshot, FirmwareAhrsError> {
        let (gyro, acceleration, period) = update_values(sample)?;
        // SAFETY: `gyro` and `acceleration` are valid 3-float input arrays
        // and `&raw mut self.attitude` is exclusively owned for this call.
        unsafe {
            crate::ffi::ahrs_update_mahony_imu(
                gyro.as_ptr(),
                acceleration.as_ptr(),
                period,
                &raw mut self.attitude,
            );
        };
        Ok(self.snapshot())
    }

    /// Apply one firmware Madgwick update from a copied IMU sample.
    pub fn update_madgwick(
        &mut self,
        sample: ImuReadSample,
    ) -> Result<FirmwareAhrsSnapshot, FirmwareAhrsError> {
        let (gyro, acceleration, period) = update_values(sample)?;
        // SAFETY: `gyro` and `acceleration` are valid 3-float input arrays
        // and `&raw mut self.attitude` is exclusively owned for this call.
        unsafe {
            crate::ffi::ahrs_update_madgwick_imu(
                gyro.as_ptr(),
                acceleration.as_ptr(),
                period,
                &raw mut self.attitude,
            );
        };
        Ok(self.snapshot())
    }

    /// Return copied firmware roll, pitch, and yaw angles in radians.
    #[must_use]
    pub fn attitude(&self) -> ImuAttitude {
        // SAFETY: `&raw const self.attitude` is a valid initialized `AttitudeInfo`.
        let roll = unsafe { crate::ffi::ahrs_get_roll(&raw const self.attitude) };
        // SAFETY: `&raw const self.attitude` is a valid initialized `AttitudeInfo`.
        let pitch = unsafe { crate::ffi::ahrs_get_pitch(&raw const self.attitude) };
        // SAFETY: `&raw const self.attitude` is a valid initialized `AttitudeInfo`.
        let yaw = unsafe { crate::ffi::ahrs_get_yaw(&raw const self.attitude) };
        ImuAttitude::new(
            Angle::from_radians(roll),
            Angle::from_radians(pitch),
            Angle::from_radians(yaw),
        )
    }

    /// Copy every public field of the firmware attitude state before returning.
    #[must_use]
    pub fn snapshot(&self) -> FirmwareAhrsSnapshot {
        let attitude_snapshot = self.attitude();
        let attitude = &self.attitude;
        FirmwareAhrsSnapshot {
            orientation: ImuOrientation::from_quaternion(ImuQuaternion::from_components(
                crate::ImuQuaternionW::new(attitude.q0),
                crate::ImuQuaternionX::new(attitude.q1),
                crate::ImuQuaternionY::new(attitude.q2),
                crate::ImuQuaternionZ::new(attitude.q3),
            )),
            attitude: attitude_snapshot,
            integral_feedback: ImuAngularRate::from_axes(
                ImuAngularRateRoll::new(AngularVelocity::from_radians_per_second(
                    attitude.integralFBx,
                )),
                ImuAngularRatePitch::new(AngularVelocity::from_radians_per_second(
                    attitude.integralFBy,
                )),
                ImuAngularRateYaw::new(AngularVelocity::from_radians_per_second(
                    attitude.integralFBz,
                )),
            ),
            acceleration_magnitude: AccelerationG::from_g(attitude.accMagP),
            initial_update_done: attitude.initialUpdateDone != 0,
            acceleration_confidence_decay: attitude.acc_confidence_decay,
            proportional_gain: attitude.kp,
            integral_gain: attitude.ki,
            madgwick_beta: attitude.beta,
        }
    }

    fn apply_parameters(&mut self) {
        self.attitude.acc_confidence_decay = self.parameters.acceleration_confidence_decay;
        self.attitude.kp = self.parameters.proportional_gain;
        self.attitude.ki = self.parameters.integral_gain;
        self.attitude.beta = self.parameters.madgwick_beta;
    }
}

impl Default for FirmwareAhrs {
    fn default() -> Self {
        Self::new()
    }
}

fn acceleration_values(acceleration: ImuAcceleration) -> Result<[f32; 3], FirmwareAhrsError> {
    let values = acceleration.map_axes(|x, y, z| {
        [
            x.acceleration().as_g(),
            y.acceleration().as_g(),
            z.acceleration().as_g(),
        ]
    });
    valid_vector(values)
}

fn magnetic_values(magnetic: ImuMagneticField) -> Result<[f32; 3], FirmwareAhrsError> {
    let values = magnetic.map_axes(|x, y, z| {
        [
            x.magnetic_flux_density().as_microteslas(),
            y.magnetic_flux_density().as_microteslas(),
            z.magnetic_flux_density().as_microteslas(),
        ]
    });
    valid_vector(values)
}

fn valid_vector(values: [f32; 3]) -> Result<[f32; 3], FirmwareAhrsError> {
    (values.iter().all(|value| value.is_finite())
        && values.iter().any(|value| value.abs() > f32::EPSILON))
    .then_some(values)
    .ok_or(FirmwareAhrsError::InvalidVector)
}

fn update_values(sample: ImuReadSample) -> Result<([f32; 3], [f32; 3], f32), FirmwareAhrsError> {
    let gyro = sample.angular_rate().map_axes(|roll, pitch, yaw| {
        [
            roll.angular_velocity().as_radians_per_second(),
            pitch.angular_velocity().as_radians_per_second(),
            yaw.angular_velocity().as_radians_per_second(),
        ]
    });
    let acceleration = acceleration_values(sample.acceleration())?;
    let period = sample.period().as_seconds();
    if !gyro.iter().all(|value| value.is_finite()) || !period.is_finite() || period <= 0.0 {
        return Err(if period.is_finite() && period > 0.0 {
            FirmwareAhrsError::InvalidVector
        } else {
            FirmwareAhrsError::InvalidPeriod
        });
    }
    Ok((gyro, acceleration, period))
}

/// Owned firmware IMU calibration result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuCalibration {
    roll: Angle,
    pitch: Angle,
    yaw: Angle,
    acceleration_offset: ImuAcceleration,
    angular_rate_offset: ImuAngularRate,
}

impl ImuCalibration {
    #[cfg_attr(test, allow(dead_code))]
    fn from_raw(values: [f32; 9]) -> Result<Self, ImuCalibrationError> {
        if !values.iter().all(|value| value.is_finite()) {
            return Err(ImuCalibrationError::InvalidResult);
        }
        Ok(Self {
            roll: Angle::from_degrees(values[0]),
            pitch: Angle::from_degrees(values[1]),
            yaw: Angle::from_degrees(values[2]),
            acceleration_offset: ImuAcceleration::from_axes(
                ImuAccelerationX::new(AccelerationG::from_g(values[3])),
                ImuAccelerationY::new(AccelerationG::from_g(values[4])),
                ImuAccelerationZ::new(AccelerationG::from_g(values[5])),
            ),
            angular_rate_offset: ImuAngularRate::from_axes(
                ImuAngularRateRoll::new(AngularVelocity::from_degrees_per_second(values[6])),
                ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(values[7])),
                ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(values[8])),
            ),
        })
    }

    /// Return the calibrated roll rotation.
    #[must_use]
    pub const fn roll(self) -> Angle {
        self.roll
    }

    /// Return the calibrated pitch rotation.
    #[must_use]
    pub const fn pitch(self) -> Angle {
        self.pitch
    }

    /// Return the requested calibrated yaw rotation.
    #[must_use]
    pub const fn yaw(self) -> Angle {
        self.yaw
    }

    /// Return the copied accelerometer offset vector in g.
    #[must_use]
    pub const fn acceleration_offset(self) -> ImuAcceleration {
        self.acceleration_offset
    }

    /// Return the copied gyroscope offset vector in degrees per second.
    #[must_use]
    pub const fn angular_rate_offset(self) -> ImuAngularRate {
        self.angular_rate_offset
    }
}

/// Failure returned when a firmware IMU calibration request or result is invalid.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImuCalibrationError {
    /// The requested yaw is not finite.
    InvalidYaw,
    /// Firmware returned a non-finite calibration component.
    InvalidResult,
}

impl core::fmt::Display for ImuCalibrationError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::InvalidYaw => "IMU calibration yaw must be finite",
            Self::InvalidResult => "IMU calibration result contains a non-finite value",
        })
    }
}

impl core::error::Error for ImuCalibrationError {}

/// Rust implementation for a firmware IMU read callback.
pub trait ImuReadCallback {
    /// Handle one typed hardware IMU read sample copied from the firmware callback.
    fn read(sample: ImuReadSample);
}

/// Failure returned while registering the retained firmware IMU callback.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImuReadCallbackError {
    /// Another package callback already owns the firmware slot.
    AlreadyRegistered,
}

impl core::fmt::Display for ImuReadCallbackError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter.write_str("a firmware IMU read callback is already registered")
    }
}

impl core::error::Error for ImuReadCallbackError {}

/// Exclusive ownership of the retained firmware IMU read callback.
#[must_use = "dropping ImuReadCallbackLease immediately unregisters the IMU read callback"]
pub struct ImuReadCallbackLease<T: ImuReadCallback + 'static> {
    #[cfg(target_arch = "arm")]
    flags: &'static crate::runtime::CallbackFlags,
    _handler: PhantomData<fn() -> T>,
}

/// Register one typed callback against the retained firmware IMU read slot.
///
/// # Safety
///
/// `T::read` runs from firmware IMU context and must obey the provider's callback-time
/// restrictions. The callback type must remain valid for the lease lifetime.
pub unsafe fn register_imu_read_callback<T: ImuReadCallback + 'static>()
-> Result<ImuReadCallbackLease<T>, ImuReadCallbackError> {
    #[cfg(target_arch = "arm")]
    let flags =
        crate::runtime::current_callback_flags().ok_or(ImuReadCallbackError::AlreadyRegistered)?;
    #[cfg(target_arch = "arm")]
    let registered = flags.try_claim(crate::runtime::flag_bits::IMU_LEASE_REGISTERED);
    #[cfg(not(target_arch = "arm"))]
    let registered = IMU_READ_CALLBACK_REGISTERED
        .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
        .is_ok();

    if !registered {
        return Err(ImuReadCallbackError::AlreadyRegistered);
    }
    #[cfg(target_arch = "arm")]
    flags.set(crate::runtime::flag_bits::IMU_LEASE_ACTIVE);
    #[cfg(not(target_arch = "arm"))]
    IMU_LEASE_CALLBACK_ACTIVE.store(true, Ordering::Release);
    // SAFETY: `leased_imu_read_callback::<T>` is a static C ABI trampoline
    // gated by `active`; the caller upholds callback-context safety.
    unsafe { crate::ffi::imu_set_read_callback(Some(leased_imu_read_callback::<T>)) };
    Ok(ImuReadCallbackLease {
        #[cfg(target_arch = "arm")]
        flags,
        _handler: PhantomData,
    })
}

impl<T: ImuReadCallback + 'static> Drop for ImuReadCallbackLease<T> {
    fn drop(&mut self) {
        #[cfg(target_arch = "arm")]
        self.flags
            .clear(crate::runtime::flag_bits::IMU_LEASE_ACTIVE);
        #[cfg(not(target_arch = "arm"))]
        IMU_LEASE_CALLBACK_ACTIVE.store(false, Ordering::Release);
        // SAFETY: passing `None` clears the firmware's IMU read callback slot.
        unsafe { crate::ffi::imu_set_read_callback(None) };
        #[cfg(target_arch = "arm")]
        self.flags
            .clear(crate::runtime::flag_bits::IMU_LEASE_REGISTERED);
        #[cfg(not(target_arch = "arm"))]
        IMU_READ_CALLBACK_REGISTERED.store(false, Ordering::Release);
    }
}

unsafe extern "C" fn leased_imu_read_callback<T: ImuReadCallback>(
    acc: *mut f32,
    gyro: *mut f32,
    mag: *mut f32,
    dt: f32,
) {
    if is_imu_lease_callback_active() {
        // SAFETY: firmware invokes the IMU read callback with valid 3-float
        // buffers matching `imu_read_callback::<T>`'s C ABI contract.
        unsafe { imu_read_callback::<T>(acc, gyro, mag, dt) };
    }
}

/// Typed IMU sample handler for package-owned state.
pub trait ImuReadHandler<S: Send + Sync + 'static>: Send + 'static {
    /// Whether the package registers an IMU read callback.
    const ENABLED: bool = true;

    /// Construct a default instance for a disabled handler when startup omits `write_imu`.
    #[must_use]
    fn disabled_instance() -> Option<Self>
    where
        Self: Sized,
    {
        None
    }

    /// Handle one typed hardware IMU sample.
    fn read(
        &mut self,
        shared: &S,
        sample: ImuReadSample,
        fw: &crate::Firmware,
        lock: &mut crate::NoSlowIo,
    );
}

impl<S: Send + Sync + 'static> ImuReadHandler<S> for () {
    const ENABLED: bool = false;

    fn disabled_instance() -> Option<Self> {
        Some(())
    }

    fn read(&mut self, _: &S, _: ImuReadSample, _: &crate::Firmware, _: &mut crate::NoSlowIo) {}
}

/// Dispatch one validated firmware IMU sample to a package's mutable handler.
///
/// # Safety
///
/// Each non-null pointer must refer to three readable `f32` values for this call.
pub unsafe fn dispatch_imu_read_for_package<P: crate::VescPackage>(
    program: crate::PackageProgramAddress,
    acc: *mut f32,
    gyro: *mut f32,
    mag: *mut f32,
    dt: f32,
) {
    if !<P::Imu as ImuReadHandler<P::Shared>>::ENABLED {
        return;
    }
    // SAFETY: the caller upholds this function's three-float buffer contract.
    let Some(sample) = (unsafe { ImuReadSample::from_raw(acc, gyro, mag, dt) }) else {
        return;
    };
    let Some(header) = crate::runtime::header_from_program_address_for::<P>(program) else {
        return;
    };
    crate::runtime::with_package_imu::<P, _>(header, |shared, imu, _header| {
        let effects =
            crate::FirmwareEffects::new_with_gpio_leases(crate::runtime::current_gpio_leases());
        let fw = effects.firmware();
        let mut lock = crate::NoSlowIo::new();
        imu.read(shared, sample, &fw, &mut lock);
    });
}

/// Firmware ABI trampoline for a typed IMU read callback.
///
/// # Safety
///
/// `acc`, `gyro`, and `mag` must each point to three readable `f32` values for the duration of
/// this call.
#[doc(hidden)]
pub unsafe extern "C" fn imu_read_callback<T: ImuReadCallback>(
    acc: *mut f32,
    gyro: *mut f32,
    mag: *mut f32,
    dt: f32,
) {
    // SAFETY: the callback contract guarantees three readable acceleration values.
    let Some(accel) = (unsafe { crate::firmware_array::<f32, 3>(acc.cast_const()) }) else {
        return;
    };
    // SAFETY: the callback contract guarantees three readable gyroscope values.
    let Some(gyro) = (unsafe { crate::firmware_array::<f32, 3>(gyro.cast_const()) }) else {
        return;
    };
    // SAFETY: the callback contract guarantees three readable magnetometer values.
    let Some(mag) = (unsafe { crate::firmware_array::<f32, 3>(mag.cast_const()) }) else {
        return;
    };
    // BLDC calls package IMU read callbacks with gyro axes already converted
    // from `m_gyro` degrees/sec to radians/sec at `imu/imu.c:704-727`.
    T::read(ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(accel[0])),
            ImuAccelerationY::new(AccelerationG::from_g(accel[1])),
            ImuAccelerationZ::new(AccelerationG::from_g(accel[2])),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_radians_per_second(gyro[0])),
            ImuAngularRatePitch::new(AngularVelocity::from_radians_per_second(gyro[1])),
            ImuAngularRateYaw::new(AngularVelocity::from_radians_per_second(gyro[2])),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::new(MagneticFluxDensity::from_microteslas(mag[0])),
            ImuMagneticFieldY::new(MagneticFluxDensity::from_microteslas(mag[1])),
            ImuMagneticFieldZ::new(MagneticFluxDensity::from_microteslas(mag[2])),
        ),
        VescSeconds::from_seconds(dt),
    ));
}

/// Concrete `Copy` handle for live firmware IMU operations.
#[derive(Debug, Clone, Copy)]
pub struct FirmwareImu {
    _private: (),
}

impl FirmwareImu {
    pub(crate) const fn new() -> Self {
        Self { _private: () }
    }

    /// Return an exhaustive readiness state for this firmware IMU.
    #[must_use]
    pub fn readiness(&self) -> ImuReadiness {
        if self.is_ready() {
            ImuReadiness::Ready(ReadyFirmwareImu(*self))
        } else {
            ImuReadiness::Initializing(*self)
        }
    }

    /// Return whether firmware IMU startup has completed.
    #[must_use]
    pub fn is_ready(&self) -> bool {
        // SAFETY: `imu_startup_done` takes no pointers and reads firmware IMU state.
        unsafe { crate::ffi::imu_startup_done() }
    }

    /// Return the current roll angle.
    ///
    /// Prefer [`Self::try_attitude`] when callers must reject non-finite values.
    #[must_use]
    pub fn roll(&self) -> Angle {
        // SAFETY: `imu_get_roll` takes no pointers and returns a scalar angle.
        Angle::from_radians(unsafe { crate::ffi::imu_get_roll() })
    }

    /// Return the current pitch angle.
    ///
    /// Prefer [`Self::try_attitude`] when callers must reject non-finite values.
    #[must_use]
    pub fn pitch(&self) -> Angle {
        // SAFETY: `imu_get_pitch` takes no pointers and returns a scalar angle.
        Angle::from_radians(unsafe { crate::ffi::imu_get_pitch() })
    }

    /// Return `(pitch, roll)` from one firmware `rpy` snapshot when both angles
    /// remain finite in degrees.
    ///
    /// Returns `None` if firmware reports a pitch or roll angle that is
    /// non-finite or overflows to infinity when converted to degrees.
    #[must_use]
    pub fn try_attitude(&self) -> Option<(Angle, Angle)> {
        let attitude = self.rpy();
        let pitch = attitude.pitch();
        let roll = attitude.roll();
        (pitch.as_degrees().is_finite() && roll.as_degrees().is_finite()).then_some((pitch, roll))
    }

    /// Return the current yaw angle.
    #[must_use]
    pub fn yaw(&self) -> Angle {
        // SAFETY: `imu_get_yaw` takes no pointers and returns a scalar angle.
        Angle::from_radians(unsafe { crate::ffi::imu_get_yaw() })
    }

    /// Return roll, pitch, and yaw from one firmware snapshot call.
    #[must_use]
    pub fn rpy(&self) -> ImuAttitude {
        let mut values = [0.0; 3];
        // SAFETY: `values` is a valid, aligned 3-float output buffer for this call.
        unsafe { crate::ffi::imu_get_rpy(values.as_mut_ptr()) };
        ImuAttitude::new(
            Angle::from_radians(values[0]),
            Angle::from_radians(values[1]),
            Angle::from_radians(values[2]),
        )
    }

    /// Run firmware calibration and copy its owned result.
    pub fn calibrate(&self, yaw: Angle) -> Result<ImuCalibration, ImuCalibrationError> {
        let yaw = yaw.as_degrees();
        if !yaw.is_finite() {
            return Err(ImuCalibrationError::InvalidYaw);
        }
        let mut values = [0.0; 9];
        // SAFETY: `values` is a valid, aligned 9-float output buffer for this call.
        unsafe { crate::ffi::imu_get_calibration(yaw, values.as_mut_ptr()) };
        ImuCalibration::from_raw(values)
    }

    /// Return firmware IMU attitude.
    #[must_use]
    pub fn attitude(&self) -> ImuAttitude {
        self.rpy()
    }

    /// Return firmware IMU gyro axes in degrees/sec.
    #[must_use]
    pub fn angular_rate(&self) -> ImuAngularRate {
        let mut gyro = [0.0; 3];
        // SAFETY: `gyro` is a valid, aligned 3-float output buffer for this call.
        unsafe { crate::ffi::imu_get_gyro(gyro.as_mut_ptr()) };
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_degrees_per_second(gyro[0])),
            ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(gyro[1])),
            ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(gyro[2])),
        )
    }

    /// Return firmware IMU orientation.
    #[must_use]
    pub fn orientation(&self) -> ImuOrientation {
        let mut quaternions = [0.0; 4];
        // SAFETY: `quaternions` is a valid, aligned 4-float output buffer for this call.
        unsafe { crate::ffi::imu_get_quaternions(quaternions.as_mut_ptr()) };
        ImuOrientation::from_quaternion(ImuQuaternion::from_firmware_wxyz(quaternions))
    }

    /// Return firmware acceleration axes in g units.
    #[must_use]
    pub fn acceleration(&self) -> ImuAcceleration {
        let mut values = [0.0; 3];
        // SAFETY: `values` is a valid, aligned 3-float output buffer for this call.
        unsafe { crate::ffi::imu_get_accel(values.as_mut_ptr()) };
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(values[0])),
            ImuAccelerationY::new(AccelerationG::from_g(values[1])),
            ImuAccelerationZ::new(AccelerationG::from_g(values[2])),
        )
    }

    /// Return firmware magnetic-field axes in microteslas.
    #[must_use]
    pub fn magnetic_field(&self) -> ImuMagneticField {
        let mut values = [0.0; 3];
        // SAFETY: `values` is a valid, aligned 3-float output buffer for this call.
        unsafe { crate::ffi::imu_get_mag(values.as_mut_ptr()) };
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::new(MagneticFluxDensity::from_microteslas(values[0])),
            ImuMagneticFieldY::new(MagneticFluxDensity::from_microteslas(values[1])),
            ImuMagneticFieldZ::new(MagneticFluxDensity::from_microteslas(values[2])),
        )
    }

    /// Return derotated firmware acceleration axes in g units.
    #[must_use]
    pub fn derotated_acceleration(&self) -> ImuAcceleration {
        let mut values = [0.0; 3];
        // SAFETY: `values` is a valid, aligned 3-float output buffer for this call.
        unsafe { crate::ffi::imu_get_accel_derotated(values.as_mut_ptr()) };
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(values[0])),
            ImuAccelerationY::new(AccelerationG::from_g(values[1])),
            ImuAccelerationZ::new(AccelerationG::from_g(values[2])),
        )
    }

    /// Derotate a caller-provided acceleration vector into the firmware frame.
    #[must_use]
    pub fn derotate_acceleration(&self, input: ImuAcceleration) -> ImuAcceleration {
        let input = input.map_axes(|x, y, z| {
            [
                x.acceleration().as_g(),
                y.acceleration().as_g(),
                z.acceleration().as_g(),
            ]
        });
        let mut output = [0.0; 3];
        // SAFETY: `input` and `output` are valid, aligned 3-float buffers for this call.
        unsafe { crate::ffi::imu_derotate(input.as_ptr(), output.as_mut_ptr()) };
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(output[0])),
            ImuAccelerationY::new(AccelerationG::from_g(output[1])),
            ImuAccelerationZ::new(AccelerationG::from_g(output[2])),
        )
    }

    /// Set the firmware estimator yaw reference when `yaw` is finite.
    pub fn set_yaw(&self, yaw: Angle) {
        let degrees = yaw.as_degrees();
        if !degrees.is_finite() {
            return;
        }
        // SAFETY: `imu_set_yaw` takes a finite scalar yaw angle with no pointer preconditions.
        unsafe { crate::ffi::imu_set_yaw(degrees) };
    }

    /// Return derotated firmware gyro axes in degrees/sec.
    #[must_use]
    pub fn derotated_angular_rate(&self) -> ImuAngularRate {
        let mut values = [0.0; 3];
        // SAFETY: `values` is a valid, aligned 3-float output buffer for this call.
        unsafe { crate::ffi::imu_get_gyro_derotated(values.as_mut_ptr()) };
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_degrees_per_second(values[0])),
            ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(values[1])),
            ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(values[2])),
        )
    }
}

/// Firmware IMU handle carrying proof that startup has completed.
#[derive(Debug, Clone, Copy)]
pub struct ReadyFirmwareImu(FirmwareImu);

impl ReadyFirmwareImu {
    /// Recover the underlying firmware IMU handle.
    #[must_use]
    pub const fn as_imu(self) -> FirmwareImu {
        self.0
    }

    /// Return the current roll angle.
    #[must_use]
    pub fn roll(&self) -> Angle {
        self.0.roll()
    }
    /// Return the current pitch angle.
    #[must_use]
    pub fn pitch(&self) -> Angle {
        self.0.pitch()
    }
    /// Return `(pitch, roll)` from one firmware `rpy` snapshot when both angles
    /// are finite.
    #[must_use]
    pub fn try_attitude(&self) -> Option<(Angle, Angle)> {
        self.0.try_attitude()
    }
    /// Return roll, pitch, and yaw from one firmware snapshot call.
    #[must_use]
    pub fn rpy(&self) -> ImuAttitude {
        self.0.rpy()
    }
    /// Return firmware IMU attitude.
    #[must_use]
    pub fn attitude(&self) -> ImuAttitude {
        self.0.attitude()
    }
    /// Return firmware IMU gyro axes in degrees/sec.
    #[must_use]
    pub fn angular_rate(&self) -> ImuAngularRate {
        self.0.angular_rate()
    }
    /// Return firmware IMU orientation.
    #[must_use]
    pub fn orientation(&self) -> ImuOrientation {
        self.0.orientation()
    }
    /// Return firmware acceleration axes in g units.
    #[must_use]
    pub fn acceleration(&self) -> ImuAcceleration {
        self.0.acceleration()
    }
    /// Return firmware magnetic-field axes in microteslas.
    #[must_use]
    pub fn magnetic_field(&self) -> ImuMagneticField {
        self.0.magnetic_field()
    }
}

/// Firmware IMU startup state.
#[derive(Debug, Clone, Copy)]
pub enum ImuReadiness {
    /// Firmware IMU startup has not completed.
    Initializing(FirmwareImu),
    /// Firmware IMU startup has completed.
    Ready(ReadyFirmwareImu),
}

impl private::Imu for FirmwareImu {}

impl Imu for FirmwareImu {
    fn is_ready(&self) -> bool {
        Self::is_ready(self)
    }

    fn roll(&self) -> Angle {
        Self::roll(self)
    }

    fn pitch(&self) -> Angle {
        Self::pitch(self)
    }

    fn try_attitude(&self) -> Option<(Angle, Angle)> {
        Self::try_attitude(self)
    }

    fn yaw(&self) -> Angle {
        Self::yaw(self)
    }

    fn rpy(&self) -> ImuAttitude {
        Self::rpy(self)
    }

    fn calibrate(&self, yaw: Angle) -> Result<ImuCalibration, ImuCalibrationError> {
        Self::calibrate(self, yaw)
    }

    fn attitude(&self) -> ImuAttitude {
        Self::attitude(self)
    }

    fn angular_rate(&self) -> ImuAngularRate {
        Self::angular_rate(self)
    }

    fn orientation(&self) -> ImuOrientation {
        Self::orientation(self)
    }

    fn acceleration(&self) -> ImuAcceleration {
        Self::acceleration(self)
    }

    fn magnetic_field(&self) -> ImuMagneticField {
        Self::magnetic_field(self)
    }

    fn derotated_acceleration(&self) -> ImuAcceleration {
        Self::derotated_acceleration(self)
    }

    fn derotate_acceleration(&self, input: ImuAcceleration) -> ImuAcceleration {
        Self::derotate_acceleration(self, input)
    }

    fn set_yaw(&self, yaw: Angle) {
        Self::set_yaw(self, yaw);
    }

    fn derotated_angular_rate(&self) -> ImuAngularRate {
        Self::derotated_angular_rate(self)
    }
}

mod private {
    pub trait Imu {}
}

/// Semantic IMU capability used by package code.
pub trait Imu: private::Imu {
    /// Return whether firmware IMU startup has completed.
    fn is_ready(&self) -> bool;
    /// Return the current roll angle.
    fn roll(&self) -> Angle;
    /// Return the current pitch angle.
    fn pitch(&self) -> Angle;
    /// Return `(pitch, roll)` when both angles from one firmware snapshot are finite.
    fn try_attitude(&self) -> Option<(Angle, Angle)>;
    /// Return the current yaw angle.
    fn yaw(&self) -> Angle;
    /// Return one copied firmware roll/pitch/yaw snapshot.
    fn rpy(&self) -> ImuAttitude;
    /// Run firmware calibration and copy its owned result.
    fn calibrate(&self, yaw: Angle) -> Result<ImuCalibration, ImuCalibrationError>;
    /// Return the current typed attitude.
    fn attitude(&self) -> ImuAttitude;
    /// Return typed angular rates.
    fn angular_rate(&self) -> ImuAngularRate;
    /// Return the current typed orientation.
    fn orientation(&self) -> ImuOrientation;
    /// Return firmware acceleration axes in g units.
    fn acceleration(&self) -> ImuAcceleration;
    /// Return firmware magnetic-field axes in microteslas.
    fn magnetic_field(&self) -> ImuMagneticField;
    /// Return derotated firmware acceleration axes in g units.
    fn derotated_acceleration(&self) -> ImuAcceleration;
    /// Derotate a caller-provided acceleration vector into the firmware frame.
    fn derotate_acceleration(&self, input: ImuAcceleration) -> ImuAcceleration;
    /// Set the firmware estimator yaw reference.
    fn set_yaw(&self, yaw: Angle);
    /// Return derotated firmware gyro axes in degrees/sec.
    fn derotated_angular_rate(&self) -> ImuAngularRate;
}

#[cfg(test)]
mod tests {
    use super::{
        FirmwareImu, IMU_LEASE_CALLBACK_ACTIVE, ImuReadCallback, ImuReadHandler, ImuReadiness,
        ReadyFirmwareImu, imu_read_callback, leased_imu_read_callback,
    };
    use crate::types::{
        ImuAcceleration, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ, ImuAngularRate,
        ImuAngularRatePitch, ImuAngularRateRoll, ImuAngularRateYaw, ImuMagneticField,
        ImuMagneticFieldX, ImuMagneticFieldY, ImuMagneticFieldZ, ImuReadSample,
    };
    use crate::units::{AccelerationG, AngularVelocity, MagneticFluxDensity, VescSeconds};
    use core::f32::consts::FRAC_PI_2;
    use core::sync::atomic::{AtomicUsize, Ordering};
    use std::sync::Mutex;

    static LAST_SAMPLE: Mutex<Option<ImuReadSample>> = Mutex::new(None);
    static IMU_TEST_LOCK: Mutex<()> = Mutex::new(());

    struct CaptureImuRead;

    impl ImuReadCallback for CaptureImuRead {
        fn read(sample: ImuReadSample) {
            *LAST_SAMPLE.lock().expect("capture lock poisoned") = Some(sample);
        }
    }

    static LEASE_CALLS: AtomicUsize = AtomicUsize::new(0);

    #[test]
    fn readiness_states_carry_copyable_handles() {
        let imu = FirmwareImu::new();
        let initializing = ImuReadiness::Initializing(imu);
        let ready = ImuReadiness::Ready(ReadyFirmwareImu(imu));
        match initializing {
            ImuReadiness::Initializing(handle) => {
                let _ = handle;
            }
            ImuReadiness::Ready(_) => panic!("expected initializing state"),
        }
        match ready {
            ImuReadiness::Ready(handle) => {
                let _ = handle.as_imu();
            }
            ImuReadiness::Initializing(_) => panic!("expected ready state"),
        }
    }

    fn lock_imu_tests() -> std::sync::MutexGuard<'static, ()> {
        IMU_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    struct LeaseCallback;

    impl ImuReadCallback for LeaseCallback {
        fn read(_sample: ImuReadSample) {
            LEASE_CALLS.fetch_add(1, Ordering::Relaxed);
        }
    }

    struct CountingImuRead(u8);

    impl ImuReadHandler<u8> for CountingImuRead {
        fn read(
            &mut self,
            shared: &u8,
            _sample: ImuReadSample,
            _fw: &crate::Firmware,
            _lock: &mut crate::NoSlowIo,
        ) {
            self.0 += *shared;
        }
    }

    fn typed_sample() -> ImuReadSample {
        ImuReadSample::from_parts(
            ImuAcceleration::from_axes(
                ImuAccelerationX::new(AccelerationG::from_g(1.0)),
                ImuAccelerationY::new(AccelerationG::from_g(2.0)),
                ImuAccelerationZ::new(AccelerationG::from_g(3.0)),
            ),
            ImuAngularRate::from_axes(
                ImuAngularRateRoll::new(AngularVelocity::from_radians_per_second(FRAC_PI_2)),
                ImuAngularRatePitch::new(AngularVelocity::from_radians_per_second(
                    core::f32::consts::PI,
                )),
                ImuAngularRateYaw::new(AngularVelocity::from_radians_per_second(-FRAC_PI_2)),
            ),
            ImuMagneticField::from_axes(
                ImuMagneticFieldX::new(MagneticFluxDensity::from_microteslas(4.0)),
                ImuMagneticFieldY::new(MagneticFluxDensity::from_microteslas(5.0)),
                ImuMagneticFieldZ::new(MagneticFluxDensity::from_microteslas(6.0)),
            ),
            VescSeconds::from_seconds(0.02),
        )
    }

    #[test]
    fn imu_read_callback_maps_firmware_callback_gyro_radians_per_second() {
        let mut acc = [1.0, 2.0, 3.0];
        let mut gyro = [FRAC_PI_2, core::f32::consts::PI, -FRAC_PI_2];
        let mut mag = [4.0, 5.0, 6.0];

        // SAFETY: `acc`, `gyro`, and `mag` each point to 3 readable floats for this call.
        unsafe {
            imu_read_callback::<CaptureImuRead>(
                acc.as_mut_ptr(),
                gyro.as_mut_ptr(),
                mag.as_mut_ptr(),
                0.02,
            );
        }

        let sample = LAST_SAMPLE.lock().expect("capture lock poisoned").unwrap();
        assert_eq!(
            sample.acceleration().map_axes(|x, y, z| {
                (
                    x.acceleration().as_g(),
                    y.acceleration().as_g(),
                    z.acceleration().as_g(),
                )
            }),
            (1.0, 2.0, 3.0)
        );
        assert_eq!(
            sample.angular_rate().map_axes(|roll, pitch, yaw| {
                (
                    roll.angular_velocity().as_degrees_per_second(),
                    pitch.angular_velocity().as_degrees_per_second(),
                    yaw.angular_velocity().as_degrees_per_second(),
                )
            }),
            (90.0, 180.0, -90.0)
        );
        assert_eq!(
            sample.magnetic_field().map_axes(|x, y, z| {
                (
                    x.magnetic_flux_density().as_microteslas(),
                    y.magnetic_flux_density().as_microteslas(),
                    z.magnetic_flux_density().as_microteslas(),
                )
            }),
            (4.0, 5.0, 6.0)
        );
        assert_f32_eq!(sample.period().as_seconds(), 0.02);
    }

    #[test]
    fn retained_imu_lease_callback_fails_closed_after_disable() {
        let _lock = lock_imu_tests();
        LEASE_CALLS.store(0, Ordering::Relaxed);
        let mut acc = [1.0, 0.0, 0.0];
        let mut gyro = [0.0; 3];
        let mut mag = [0.0; 3];
        IMU_LEASE_CALLBACK_ACTIVE.store(true, Ordering::Release);
        // SAFETY: `acc`, `gyro`, and `mag` each point to 3 readable floats for this call.
        unsafe {
            leased_imu_read_callback::<LeaseCallback>(
                acc.as_mut_ptr(),
                gyro.as_mut_ptr(),
                mag.as_mut_ptr(),
                0.02,
            );
        }
        IMU_LEASE_CALLBACK_ACTIVE.store(false, Ordering::Release);
        // SAFETY: `acc`, `gyro`, and `mag` are valid; callback fails closed when inactive.
        unsafe {
            leased_imu_read_callback::<LeaseCallback>(
                acc.as_mut_ptr(),
                gyro.as_mut_ptr(),
                mag.as_mut_ptr(),
                0.02,
            );
        }
        assert_eq!(LEASE_CALLS.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn imu_read_handler_receives_shared_state_and_mutable_self() {
        let shared = 3;
        let mut handler = CountingImuRead(2);
        let effects = crate::FirmwareEffects::new_for_test();
        let firmware = effects.firmware();
        let mut lock = crate::NoSlowIo::new();

        handler.read(&shared, typed_sample(), &firmware, &mut lock);

        assert_eq!(handler.0, 5);
    }

    #[test]
    fn runtime_imu_read_callback_keeps_null_firmware_arrays_inert() {
        let _lock = lock_imu_tests();
        let mut gyro = [FRAC_PI_2, core::f32::consts::PI, -FRAC_PI_2];
        let mut mag = [0.0; 3];

        // SAFETY: null `acc` is rejected before dereferencing; `gyro` and `mag` are valid 3-float arrays.
        unsafe {
            imu_read_callback::<CaptureImuRead>(
                core::ptr::null_mut(),
                gyro.as_mut_ptr(),
                mag.as_mut_ptr(),
                0.02,
            );
        }
    }
}
