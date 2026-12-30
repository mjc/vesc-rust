//! Motor telemetry helpers built on firmware motor-control table slots.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use core::ffi::CStr;

use crate::types::{
    AbsoluteTachometerSteps, ActiveMotor, ActiveMotorError, AmpHoursCharged, AmpHoursDischarged,
    AverageMosfetTemperature, AverageMotorCurrent, AverageMotorTemperature, AveragePower,
    AverageVehicleSpeed, BatteryCellCount, BatteryLevel, BatteryLevelSnapshot, BrakeCurrent,
    BrakeCurrentRelative, CurrentRelative, DCurrent, DVoltage, DirectionalMotorCurrent, DutyCycle,
    DutyCycleLimit, ElectricalSpeed, EnergyCounterReset, FirmwareFault, FirmwareFaultWireCode,
    HandbrakeCurrent, HandbrakeRelative, InputCurrent, InputVoltage, MosfetTemperature,
    MotorCurrent, MotorCurrentLimit, MotorSelection, MotorSelectionError, MotorTemperature,
    OdometerMeters, PeakMosfetTemperature, PeakMotorCurrent, PeakMotorTemperature, PeakPower,
    PeakVehicleSpeed, PidPosition, PidPositionOffsetPersistence, QCurrent, QVoltage,
    SignedTripDistance, TachometerReset, TemperatureLimitStart, TotalMotorCurrent, TripDistance,
    VehicleSpeed, WattHoursCharged, WattHoursDischarged,
};
use crate::units::{
    Angle, Charge, Current, Distance, Energy, Frequency, Power, Ratio, Rpm, SignedRatio, Speed,
    TachometerSteps, Temperature, VescSeconds, Voltage,
};
use crate::{PwmCallback, PwmCallbackError, PwmCallbackLease};

/// Outcome of waiting for firmware to release motor output.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorReleaseOutcome {
    /// The motor output was released before the timeout elapsed.
    Released,
    /// The timeout elapsed before the motor output was released.
    TimedOut,
}

/// Failure returned before an invalid motor command reaches firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum MotorCommandError {
    /// A floating-point command value is NaN or infinite.
    NonFinite,
    /// The motor command session has already ended and no longer owns output.
    SessionInactive,
}

impl_error!(MotorCommandError {
    NonFinite => "motor command must be finite",
    SessionInactive => "motor command session is no longer active",
});

/// Failure while acquiring exclusive scoped motor output ownership.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum MotorSessionError {
    /// Firmware requested that applications keep motor output disabled.
    OutputDisabled,
    /// Required motor or safety capabilities are not exposed by firmware.
    CapabilityUnavailable,
    /// Another active session or shutdown-inhibit guard already owns motor output.
    AlreadyOwned,
    /// Firmware rejected the session safety setup.
    FirmwareRejected,
}

impl_error!(MotorSessionError {
    OutputDisabled => "firmware has disabled motor output",
    CapabilityUnavailable => "required motor or safety capabilities are unavailable",
    AlreadyOwned => "motor output session or shutdown inhibit is already owned",
    FirmwareRejected => "firmware rejected motor session safety setup",
});

impl MotorSessionError {
    const fn from_input_error(error: crate::InputError) -> Self {
        match error {
            crate::InputError::Unsupported | crate::InputError::InvalidValue => {
                Self::CapabilityUnavailable
            }
            crate::InputError::FirmwareRejected => Self::FirmwareRejected,
            crate::InputError::Busy => Self::AlreadyOwned,
        }
    }
}

#[cfg_attr(test, allow(dead_code))]
fn ensure_finite(value: f32) -> Result<(), MotorCommandError> {
    value
        .is_finite()
        .then_some(())
        .ok_or(MotorCommandError::NonFinite)
}

impl MotorReleaseOutcome {
    /// Return whether firmware reported that motor output was released.
    #[must_use]
    pub const fn is_released(self) -> bool {
        match self {
            Self::Released => true,
            Self::TimedOut => false,
        }
    }

    /// Return whether the release wait elapsed without releasing output.
    #[must_use]
    pub const fn is_timed_out(self) -> bool {
        match self {
            Self::Released => false,
            Self::TimedOut => true,
        }
    }
}

/// Positive and negative current limits selected by the current direction.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct DirectionalCurrentLimits<T> {
    positive: T,
    negative: T,
}

impl<T: Copy> DirectionalCurrentLimits<T> {
    /// Build a directional limit pair.
    #[must_use]
    pub const fn new(positive: T, negative: T) -> Self {
        Self { positive, negative }
    }

    /// Return the limit for the current's sign; zero uses the positive limit.
    #[must_use]
    pub const fn for_current(self, current: Current) -> T {
        if current.is_negative() {
            self.negative
        } else {
            self.positive
        }
    }

    /// Return the positive-current limit.
    #[must_use]
    pub const fn positive(self) -> T {
        self.positive
    }

    /// Return the negative-current limit.
    #[must_use]
    pub const fn negative(self) -> T {
        self.negative
    }
}

/// Return the bounded magnitude of current relative to a signed current limit.
#[must_use]
pub fn current_limit_saturation(current: Current, limit: Current) -> Ratio {
    let limit = limit.abs();
    if limit.is_positive() {
        Ratio::clamped(current.abs() / limit)
    } else {
        Ratio::ZERO
    }
}

fn motor_release_outcome(released: bool) -> MotorReleaseOutcome {
    if released {
        MotorReleaseOutcome::Released
    } else {
        MotorReleaseOutcome::TimedOut
    }
}

const CFG_PARAM_L_CURRENT_MAX: vescpkg_rs_sys::CfgParam = vescpkg_rs_sys::CfgParam::L_CURRENT_MAX;
const CFG_PARAM_L_CURRENT_MIN: vescpkg_rs_sys::CfgParam = vescpkg_rs_sys::CfgParam::L_CURRENT_MIN;
const CFG_PARAM_L_TEMP_FET_START: vescpkg_rs_sys::CfgParam =
    vescpkg_rs_sys::CfgParam::L_TEMP_FET_START;
const CFG_PARAM_L_TEMP_MOTOR_START: vescpkg_rs_sys::CfgParam =
    vescpkg_rs_sys::CfgParam::L_TEMP_MOTOR_START;
const CFG_PARAM_L_MAX_DUTY: vescpkg_rs_sys::CfgParam = vescpkg_rs_sys::CfgParam::L_MAX_DUTY;
const CFG_PARAM_SI_BATTERY_CELLS: vescpkg_rs_sys::CfgParam =
    vescpkg_rs_sys::CfgParam::SI_BATTERY_CELLS;

/// Borrow a static NUL-terminated firmware C string when its bytes are valid ASCII.
///
/// # Safety
///
/// When `ptr` is non-null, it must point to a valid, NUL-terminated C string
/// backed by immutable memory that remains valid for the `'static` lifetime.
unsafe fn ascii_cstr_from_firmware(ptr: *const core::ffi::c_char) -> Option<&'static str> {
    if ptr.is_null() {
        return None;
    }
    // SAFETY: Caller guarantees non-null `ptr` points to a valid NUL-terminated
    // `'static` C string.
    let bytes = unsafe { CStr::from_ptr(ptr) }.to_bytes();
    if !bytes.is_ascii() {
        return None;
    }
    // SAFETY: Every ASCII byte sequence is valid UTF-8.
    Some(unsafe { core::str::from_utf8_unchecked(bytes) })
}

fn duty_cycle_from_firmware(raw_duty: f32) -> DutyCycle {
    DutyCycle::new(SignedRatio::clamped(if raw_duty.is_nan() {
        0.0
    } else {
        raw_duty
    }))
}

fn duty_cycle_limit_from_firmware(raw_limit: f32) -> DutyCycleLimit {
    DutyCycleLimit::new(Ratio::clamped(if raw_limit.is_nan() {
        0.0
    } else {
        raw_limit
    }))
}

fn battery_cell_count_from_firmware(raw_count: i32) -> Option<BatteryCellCount> {
    u16::try_from(raw_count)
        .ok()
        .and_then(|count| BatteryCellCount::try_new(count).ok())
}

/// Scalar snapshot of the live motor fields polled by VESC/LCM bridges.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorPollSnapshot {
    /// Filtered battery/input current in amperes.
    pub input_current_amps: f32,
    /// Signed duty cycle ratio (`-1.0..=1.0`).
    pub duty_ratio: f32,
    /// Signed electrical speed in ERPM.
    pub erpm: f32,
    /// Filtered controller input voltage in volts.
    pub input_volts: f32,
    /// Estimated battery fraction (`0.0..=1.0`).
    pub battery_fraction: f32,
    /// Whether firmware reports an active motor fault.
    pub fault_active: bool,
    /// Raw firmware fault wire code (`0` when healthy or unspecified).
    pub fault_wire_code: u8,
}

/// Concrete `Copy` handle for live firmware motor telemetry.
#[derive(Debug, Clone, Copy)]
pub struct FirmwareMotorTelemetry {
    _private: (),
}

impl FirmwareMotorTelemetry {
    pub(crate) const fn new() -> Self {
        Self { _private: () }
    }

    /// Return the current motor electrical speed.
    #[must_use]
    pub fn electrical_speed(&self) -> ElectricalSpeed {
        // SAFETY: `mc_get_rpm` takes no pointers and reads scalar motor telemetry.
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(unsafe {
            crate::ffi::mc_get_rpm()
        }))
    }

    /// Return firmware-calculated vehicle speed.
    #[must_use]
    pub fn vehicle_speed(&self) -> VehicleSpeed {
        // SAFETY: `mc_get_speed` takes no pointers and reads scalar motor telemetry.
        VehicleSpeed::new(Speed::from_meters_per_second(unsafe {
            crate::ffi::mc_get_speed()
        }))
    }

    /// Return filtered total motor current.
    #[must_use]
    pub fn motor_current(&self) -> TotalMotorCurrent {
        // SAFETY: `mc_get_tot_current_filtered` takes no pointers and reads scalar motor telemetry.
        TotalMotorCurrent::new(Current::from_amps(unsafe {
            crate::ffi::mc_get_tot_current_filtered()
        }))
    }

    /// Return instantaneous total motor current.
    #[must_use]
    pub fn motor_current_unfiltered(&self) -> TotalMotorCurrent {
        // SAFETY: `mc_get_tot_current` takes no pointers and reads scalar motor telemetry.
        TotalMotorCurrent::new(Current::from_amps(unsafe {
            crate::ffi::mc_get_tot_current()
        }))
    }

    /// Return filtered motor current with the configured motor direction applied.
    #[must_use]
    pub fn directional_motor_current(&self) -> DirectionalMotorCurrent {
        // SAFETY: `mc_get_tot_current_directional_filtered` takes no pointers and reads scalar telemetry.
        DirectionalMotorCurrent::new(Current::from_amps(unsafe {
            crate::ffi::mc_get_tot_current_directional_filtered()
        }))
    }

    /// Return instantaneous total motor current with motor direction applied.
    #[must_use]
    pub fn directional_motor_current_unfiltered(&self) -> DirectionalMotorCurrent {
        // SAFETY: `mc_get_tot_current_directional` takes no pointers and reads scalar telemetry.
        DirectionalMotorCurrent::new(Current::from_amps(unsafe {
            crate::ffi::mc_get_tot_current_directional()
        }))
    }

    /// Return the configured positive motor-current limit.
    #[must_use]
    pub fn drive_current_limit(&self) -> MotorCurrentLimit {
        // SAFETY: `CFG_PARAM_L_CURRENT_MAX` is a valid firmware float parameter ID.
        MotorCurrentLimit::from_positive_current(Current::from_amps(unsafe {
            crate::ffi::get_cfg_float(CFG_PARAM_L_CURRENT_MAX)
        }))
    }

    /// Return the configured braking-current magnitude.
    #[must_use]
    pub fn brake_current_limit(&self) -> MotorCurrentLimit {
        // SAFETY: `CFG_PARAM_L_CURRENT_MIN` is a valid firmware float parameter ID.
        MotorCurrentLimit::new(Current::from_amps(unsafe {
            crate::ffi::get_cfg_float(CFG_PARAM_L_CURRENT_MIN)
        }))
    }

    /// Return the configured MOSFET temperature limit-start threshold.
    #[must_use]
    pub fn mosfet_temperature_limit_start(&self) -> TemperatureLimitStart {
        // SAFETY: `CFG_PARAM_L_TEMP_FET_START` is a valid firmware float parameter ID.
        TemperatureLimitStart::new(Temperature::from_degrees_celsius(unsafe {
            crate::ffi::get_cfg_float(CFG_PARAM_L_TEMP_FET_START)
        }))
    }

    /// Return the configured motor temperature limit-start threshold.
    #[must_use]
    pub fn motor_temperature_limit_start(&self) -> TemperatureLimitStart {
        // SAFETY: `CFG_PARAM_L_TEMP_MOTOR_START` is a valid firmware float parameter ID.
        TemperatureLimitStart::new(Temperature::from_degrees_celsius(unsafe {
            crate::ffi::get_cfg_float(CFG_PARAM_L_TEMP_MOTOR_START)
        }))
    }

    /// Return the configured maximum duty-cycle limit.
    #[must_use]
    pub fn duty_cycle_limit(&self) -> DutyCycleLimit {
        // SAFETY: `CFG_PARAM_L_MAX_DUTY` is a valid firmware float parameter ID.
        duty_cycle_limit_from_firmware(unsafe { crate::ffi::get_cfg_float(CFG_PARAM_L_MAX_DUTY) })
    }

    /// Return the configured battery cell count, when available.
    #[must_use]
    pub fn battery_cell_count(&self) -> Option<BatteryCellCount> {
        // SAFETY: `CFG_PARAM_SI_BATTERY_CELLS` is a valid firmware integer parameter ID.
        battery_cell_count_from_firmware(unsafe {
            crate::ffi::get_cfg_int(CFG_PARAM_SI_BATTERY_CELLS)
        })
    }

    /// Return filtered input/battery current.
    #[must_use]
    pub fn battery_current(&self) -> InputCurrent {
        // SAFETY: `mc_get_tot_current_in_filtered` takes no pointers and reads scalar telemetry.
        InputCurrent::new(Current::from_amps(unsafe {
            crate::ffi::mc_get_tot_current_in_filtered()
        }))
    }

    /// Return instantaneous input/battery current.
    #[must_use]
    pub fn battery_current_unfiltered(&self) -> InputCurrent {
        // SAFETY: `mc_get_tot_current_in` takes no pointers and reads scalar telemetry.
        InputCurrent::new(Current::from_amps(unsafe {
            crate::ffi::mc_get_tot_current_in()
        }))
    }

    /// Return average motor power statistics.
    #[must_use]
    pub fn average_power(&self) -> AveragePower {
        // SAFETY: `mc_stat_power_avg` takes no pointers and reads scalar telemetry.
        AveragePower::new(Power::from_watts(unsafe {
            crate::ffi::mc_stat_power_avg()
        }))
    }

    /// Return peak motor power statistics.
    #[must_use]
    pub fn peak_power(&self) -> PeakPower {
        // SAFETY: `mc_stat_power_max` takes no pointers and reads scalar telemetry.
        PeakPower::new(Power::from_watts(unsafe {
            crate::ffi::mc_stat_power_max()
        }))
    }

    /// Return average vehicle speed statistics.
    #[must_use]
    pub fn average_speed(&self) -> AverageVehicleSpeed {
        // SAFETY: `mc_stat_speed_avg` takes no pointers and reads scalar telemetry.
        AverageVehicleSpeed::new(Speed::from_meters_per_second(unsafe {
            crate::ffi::mc_stat_speed_avg()
        }))
    }

    /// Return peak vehicle speed statistics.
    #[must_use]
    pub fn peak_speed(&self) -> PeakVehicleSpeed {
        // SAFETY: `mc_stat_speed_max` takes no pointers and reads scalar telemetry.
        PeakVehicleSpeed::new(Speed::from_meters_per_second(unsafe {
            crate::ffi::mc_stat_speed_max()
        }))
    }

    /// Return average motor current statistics.
    #[must_use]
    pub fn average_motor_current(&self) -> AverageMotorCurrent {
        // SAFETY: `mc_stat_current_avg` takes no pointers and reads scalar telemetry.
        AverageMotorCurrent::new(Current::from_amps(unsafe {
            crate::ffi::mc_stat_current_avg()
        }))
    }

    /// Return peak motor current statistics.
    #[must_use]
    pub fn peak_motor_current(&self) -> PeakMotorCurrent {
        // SAFETY: `mc_stat_current_max` takes no pointers and reads scalar telemetry.
        PeakMotorCurrent::new(Current::from_amps(unsafe {
            crate::ffi::mc_stat_current_max()
        }))
    }

    /// Return average MOSFET temperature statistics.
    #[must_use]
    pub fn average_mosfet_temperature(&self) -> AverageMosfetTemperature {
        // SAFETY: `mc_stat_temp_mosfet_avg` takes no pointers and reads scalar telemetry.
        AverageMosfetTemperature::new(Temperature::from_degrees_celsius(unsafe {
            crate::ffi::mc_stat_temp_mosfet_avg()
        }))
    }

    /// Return peak MOSFET temperature statistics.
    #[must_use]
    pub fn peak_mosfet_temperature(&self) -> PeakMosfetTemperature {
        // SAFETY: `mc_stat_temp_mosfet_max` takes no pointers and reads scalar telemetry.
        PeakMosfetTemperature::new(Temperature::from_degrees_celsius(unsafe {
            crate::ffi::mc_stat_temp_mosfet_max()
        }))
    }

    /// Return average motor temperature statistics.
    #[must_use]
    pub fn average_motor_temperature(&self) -> AverageMotorTemperature {
        // SAFETY: `mc_stat_temp_motor_avg` takes no pointers and reads scalar telemetry.
        AverageMotorTemperature::new(Temperature::from_degrees_celsius(unsafe {
            crate::ffi::mc_stat_temp_motor_avg()
        }))
    }

    /// Return peak motor temperature statistics.
    #[must_use]
    pub fn peak_motor_temperature(&self) -> PeakMotorTemperature {
        // SAFETY: `mc_stat_temp_motor_max` takes no pointers and reads scalar telemetry.
        PeakMotorTemperature::new(Temperature::from_degrees_celsius(unsafe {
            crate::ffi::mc_stat_temp_motor_max()
        }))
    }

    /// Return elapsed motor-statistics count time.
    #[must_use]
    pub fn statistics_count_time(&self) -> VescSeconds {
        // SAFETY: `mc_stat_count_time` takes no pointers and reads scalar telemetry.
        VescSeconds::from_seconds(unsafe { crate::ffi::mc_stat_count_time() })
    }

    /// Return the current signed duty cycle.
    #[must_use]
    pub fn duty_cycle(&self) -> DutyCycle {
        // SAFETY: `mc_get_duty_cycle_now` takes no pointers and reads scalar telemetry.
        duty_cycle_from_firmware(unsafe { crate::ffi::mc_get_duty_cycle_now() })
    }

    /// Return optional FOC d-axis current.
    #[must_use]
    pub fn d_axis_current(&self) -> Option<DCurrent> {
        // SAFETY: `foc_get_id` takes no pointers and reads optional scalar telemetry.
        unsafe { crate::ffi::foc_get_id() }.map(|amps| DCurrent::new(Current::from_amps(amps)))
    }

    /// Return optional FOC q-axis current.
    #[must_use]
    pub fn q_axis_current(&self) -> Option<QCurrent> {
        // SAFETY: `foc_get_iq` takes no pointers and reads optional scalar telemetry.
        unsafe { crate::ffi::foc_get_iq() }.map(|amps| QCurrent::new(Current::from_amps(amps)))
    }

    /// Return optional FOC d-axis voltage.
    #[must_use]
    pub fn d_axis_voltage(&self) -> Option<DVoltage> {
        // SAFETY: `foc_get_vd` takes no pointers and reads optional scalar telemetry.
        unsafe { crate::ffi::foc_get_vd() }.map(|volts| DVoltage::new(Voltage::from_volts(volts)))
    }

    /// Return optional FOC q-axis voltage.
    #[must_use]
    pub fn q_axis_voltage(&self) -> Option<QVoltage> {
        // SAFETY: `foc_get_vq` takes no pointers and reads optional scalar telemetry.
        unsafe { crate::ffi::foc_get_vq() }.map(|volts| QVoltage::new(Voltage::from_volts(volts)))
    }

    /// Return the absolute distance travelled by the motor/vehicle.
    #[must_use]
    pub fn trip_distance(&self) -> TripDistance {
        // SAFETY: `mc_get_distance_abs` takes no pointers and reads scalar telemetry.
        TripDistance::new(Distance::from_meters(unsafe {
            crate::ffi::mc_get_distance_abs()
        }))
    }

    /// Return signed distance travelled by the motor/vehicle.
    #[must_use]
    pub fn signed_trip_distance(&self) -> SignedTripDistance {
        // SAFETY: `mc_get_distance` takes no pointers and reads scalar telemetry.
        SignedTripDistance::new(Distance::from_meters(unsafe {
            crate::ffi::mc_get_distance()
        }))
    }

    /// Return the firmware PID-position setpoint.
    #[must_use]
    pub fn pid_position_setpoint(&self) -> PidPosition {
        // SAFETY: `mc_get_pid_pos_set` takes no pointers and reads scalar telemetry.
        PidPosition::new(Angle::from_degrees(unsafe {
            crate::ffi::mc_get_pid_pos_set()
        }))
    }

    /// Return the current firmware PID position.
    #[must_use]
    pub fn pid_position(&self) -> PidPosition {
        // SAFETY: `mc_get_pid_pos_now` takes no pointers and reads scalar telemetry.
        PidPosition::new(Angle::from_degrees(unsafe {
            crate::ffi::mc_get_pid_pos_now()
        }))
    }

    /// Return the filtered MOSFET/FET temperature.
    #[must_use]
    pub fn mosfet_temperature(&self) -> MosfetTemperature {
        // SAFETY: `mc_temp_fet_filtered` takes no pointers and reads scalar telemetry.
        MosfetTemperature::new(Temperature::from_degrees_celsius(unsafe {
            crate::ffi::mc_temp_fet_filtered()
        }))
    }

    /// Return the filtered motor temperature.
    #[must_use]
    pub fn motor_temperature(&self) -> MotorTemperature {
        // SAFETY: `mc_temp_motor_filtered` takes no pointers and reads scalar telemetry.
        MotorTemperature::new(Temperature::from_degrees_celsius(unsafe {
            crate::ffi::mc_temp_motor_filtered()
        }))
    }

    /// Return the stored odometer distance.
    #[must_use]
    pub fn odometer(&self) -> OdometerMeters {
        // SAFETY: `mc_get_odometer` takes no pointers and reads scalar telemetry.
        OdometerMeters::from_meters(unsafe { crate::ffi::mc_get_odometer() })
    }

    /// Return discharged amp-hours.
    #[must_use]
    pub fn amp_hours_discharged(&self) -> AmpHoursDischarged {
        self.amp_hours_discharged_with(EnergyCounterReset::Preserve)
    }

    /// Return discharged amp-hours with an explicit preserve/reset policy.
    #[must_use]
    pub fn amp_hours_discharged_with(&self, reset: EnergyCounterReset) -> AmpHoursDischarged {
        // SAFETY: `mc_get_amp_hours` takes a boolean scalar with no pointer preconditions.
        AmpHoursDischarged::new(Charge::from_amp_hours(unsafe {
            crate::ffi::mc_get_amp_hours(reset.resets())
        }))
    }

    /// Return charged amp-hours.
    #[must_use]
    pub fn amp_hours_charged(&self) -> AmpHoursCharged {
        self.amp_hours_charged_with(EnergyCounterReset::Preserve)
    }

    /// Return charged amp-hours with an explicit preserve/reset policy.
    #[must_use]
    pub fn amp_hours_charged_with(&self, reset: EnergyCounterReset) -> AmpHoursCharged {
        // SAFETY: `mc_get_amp_hours_charged` takes a boolean scalar with no pointer preconditions.
        AmpHoursCharged::new(Charge::from_amp_hours(unsafe {
            crate::ffi::mc_get_amp_hours_charged(reset.resets())
        }))
    }

    /// Return discharged watt-hours.
    #[must_use]
    pub fn watt_hours_discharged(&self) -> WattHoursDischarged {
        self.watt_hours_discharged_with(EnergyCounterReset::Preserve)
    }

    /// Return discharged watt-hours with an explicit preserve/reset policy.
    #[must_use]
    pub fn watt_hours_discharged_with(&self, reset: EnergyCounterReset) -> WattHoursDischarged {
        // SAFETY: `mc_get_watt_hours` takes a boolean scalar with no pointer preconditions.
        WattHoursDischarged::new(Energy::from_watt_hours(unsafe {
            crate::ffi::mc_get_watt_hours(reset.resets())
        }))
    }

    /// Return charged watt-hours.
    #[must_use]
    pub fn watt_hours_charged(&self) -> WattHoursCharged {
        self.watt_hours_charged_with(EnergyCounterReset::Preserve)
    }

    /// Return charged watt-hours with an explicit preserve/reset policy.
    #[must_use]
    pub fn watt_hours_charged_with(&self, reset: EnergyCounterReset) -> WattHoursCharged {
        // SAFETY: `mc_get_watt_hours_charged` takes a boolean scalar with no pointer preconditions.
        WattHoursCharged::new(Energy::from_watt_hours(unsafe {
            crate::ffi::mc_get_watt_hours_charged(reset.resets())
        }))
    }

    /// Return estimated battery level.
    #[must_use]
    pub fn battery_level(&self) -> BatteryLevel {
        self.battery_level_snapshot().level()
    }

    /// Return the battery level and firmware-estimated remaining energy.
    #[must_use]
    pub fn battery_level_snapshot(&self) -> BatteryLevelSnapshot {
        let mut watt_hours_remaining = 0.0;
        // SAFETY: `&raw mut watt_hours_remaining` points to a valid, aligned writable `f32`.
        let level = unsafe { crate::ffi::mc_get_battery_level(&raw mut watt_hours_remaining) };
        BatteryLevelSnapshot::new(
            BatteryLevel::from_fraction(level),
            crate::WattHoursRemaining::new(Energy::from_watt_hours(watt_hours_remaining)),
        )
    }

    /// Return the active firmware motor fault code.
    #[must_use]
    pub fn firmware_fault(&self) -> FirmwareFault {
        // C map: `mc_get_fault` returns the `mc_fault_code` enum declared at
        // `third_party/vesc_pkg_lib/vesc_c_if.h:84-112` (the function slot is
        // `:434`). Keep the raw integer conversion private to this boundary so
        // unknown firmware values cannot leak into the public SDK API.
        // SAFETY: `mc_get_fault` takes no pointers and returns a firmware fault code scalar.
        FirmwareFault::from_raw_code(unsafe { crate::ffi::mc_get_fault() }.0.cast_signed())
    }

    /// Borrow the firmware-provided fault description for this telemetry handle.
    #[must_use]
    pub fn firmware_fault_description(&self) -> Option<&str> {
        // SAFETY: `mc_get_fault` takes no pointers and returns a firmware fault code scalar.
        let fault = unsafe { crate::ffi::mc_get_fault() };
        // SAFETY: `mc_fault_to_string` takes a scalar fault code and returns null or a static C string.
        let ptr = unsafe { crate::ffi::mc_fault_to_string(fault) };
        // SAFETY: Firmware `mc_fault_to_string` returns null or a static
        // NUL-terminated C string literal from firmware flash.
        unsafe { ascii_cstr_from_firmware(ptr) }
    }

    /// Borrow the firmware-provided description for one encoded fault code.
    #[must_use]
    pub fn firmware_fault_description_for(&self, code: FirmwareFaultWireCode) -> Option<&str> {
        let fault = vescpkg_rs_sys::FaultCode(u32::from(code.wire_code()));
        // SAFETY: `mc_fault_to_string` takes a scalar fault code and returns null or a static C string.
        let ptr = unsafe { crate::ffi::mc_fault_to_string(fault) };
        // SAFETY: Firmware `mc_fault_to_string` returns null or a static
        // NUL-terminated C string literal from firmware flash.
        unsafe { ascii_cstr_from_firmware(ptr) }
    }

    /// Return the filtered controller input voltage.
    #[must_use]
    pub fn input_voltage(&self) -> InputVoltage {
        // SAFETY: `mc_get_input_voltage_filtered` takes no pointers and reads scalar telemetry.
        InputVoltage::new(Voltage::from_volts(unsafe {
            crate::ffi::mc_get_input_voltage_filtered()
        }))
    }

    /// Capture the scalar motor telemetry fields commonly encoded into VESC/LCM poll replies.
    #[must_use]
    pub fn poll_snapshot(&self) -> MotorPollSnapshot {
        let (fault_active, fault_code) = self.firmware_fault().active_and_wire_code();
        MotorPollSnapshot {
            input_current_amps: self.battery_current().as_amps(),
            duty_ratio: self.duty_cycle().as_ratio(),
            erpm: self.electrical_speed().as_revolutions_per_minute(),
            input_volts: self.input_voltage().as_volts(),
            battery_fraction: self.battery_level().as_fraction(),
            fault_active,
            fault_wire_code: fault_code.wire_code(),
        }
    }

    /// Return the relative motor tachometer with an explicit read/reset policy.
    #[must_use]
    pub fn tachometer(&self, reset: TachometerReset) -> TachometerSteps {
        // SAFETY: `mc_get_tachometer_value` takes a boolean scalar with no pointer preconditions.
        TachometerSteps::from_steps(unsafe { crate::ffi::mc_get_tachometer_value(reset.resets()) })
    }

    /// Return the absolute motor tachometer with an explicit read/reset policy.
    #[must_use]
    pub fn absolute_tachometer(&self, reset: TachometerReset) -> AbsoluteTachometerSteps {
        // SAFETY: `mc_get_tachometer_abs_value` takes a boolean scalar with no pointer preconditions.
        AbsoluteTachometerSteps::new(TachometerSteps::from_steps(unsafe {
            crate::ffi::mc_get_tachometer_abs_value(reset.resets())
        }))
    }

    /// Return the current motor-control sampling frequency.
    #[must_use]
    pub fn sampling_frequency(&self) -> Frequency {
        // SAFETY: `mc_get_sampling_frequency_now` takes no pointers and reads scalar telemetry.
        Frequency::from_hertz(unsafe { crate::ffi::mc_get_sampling_frequency_now() })
    }
}

/// Scoped exclusive ownership of motor output paired with firmware shutdown inhibition.
///
/// Acquire via [`FirmwareMotorOutput::begin_session`] or
/// [`MotorCommandSession::acquire`] after verifying motor ABI capabilities,
/// `output_disabled == false`, and exclusive [`crate::ShutdownInhibit`]
/// ownership.
///
/// Command methods require live `&mut self` ownership. Calling [`Self::end`]
/// releases motor output, waits up to `timeout` for release, and restores
/// automatic shutdown. Dropping the session on any path releases motor output
/// and restores automatic shutdown without waiting or panicking.
#[must_use = "dropping MotorCommandSession immediately releases motor output and restores automatic shutdown"]
pub struct MotorCommandSession {
    motor: FirmwareMotorOutput,
    inhibit: Option<crate::ShutdownInhibit>,
    _not_sync: core::marker::PhantomData<core::cell::Cell<()>>,
}

impl MotorCommandSession {
    /// Acquire exclusive motor output ownership after verifying motor and safety preconditions.
    pub fn acquire(
        motor: FirmwareMotorOutput,
        inputs: crate::FirmwareInputs,
    ) -> Result<Self, MotorSessionError> {
        Self::acquire_with_probes(
            motor,
            inputs,
            || crate::FirmwareCapabilities::current().motor().is_ok(),
            || inputs.output_disabled(),
        )
    }

    fn acquire_with_probes(
        motor: FirmwareMotorOutput,
        inputs: crate::FirmwareInputs,
        motor_capable: impl FnOnce() -> bool,
        output_disabled: impl FnOnce() -> Result<bool, crate::InputError>,
    ) -> Result<Self, MotorSessionError> {
        if !motor_capable() {
            return Err(MotorSessionError::CapabilityUnavailable);
        }
        match output_disabled() {
            Ok(true) => return Err(MotorSessionError::OutputDisabled),
            Ok(false) => {}
            Err(error) => return Err(MotorSessionError::from_input_error(error)),
        }
        let inhibit = inputs
            .inhibit_shutdown()
            .map_err(MotorSessionError::from_input_error)?;
        Ok(Self {
            motor,
            inhibit: Some(inhibit),
            _not_sync: core::marker::PhantomData,
        })
    }

    #[cfg(all(feature = "test-support", not(target_arch = "arm")))]
    #[doc(hidden)]
    pub fn acquire_with_output_probe(
        motor: FirmwareMotorOutput,
        inputs: crate::FirmwareInputs,
        output_disabled: impl FnOnce() -> Result<bool, crate::InputError>,
    ) -> Result<Self, MotorSessionError> {
        Self::acquire_with_probes(
            motor,
            inputs,
            || crate::FirmwareCapabilities::current().motor().is_ok(),
            output_disabled,
        )
    }

    #[cfg(all(feature = "test-support", not(target_arch = "arm")))]
    #[doc(hidden)]
    pub fn end_with_release_wait(
        mut self,
        timeout: VescSeconds,
        wait: impl FnOnce(
            &FirmwareMotorOutput,
            VescSeconds,
        ) -> Result<MotorReleaseOutcome, MotorCommandError>,
    ) -> Result<MotorReleaseOutcome, MotorCommandError> {
        self.end_inner(timeout, wait)
    }

    fn ensure_live(&self) -> Result<(), MotorCommandError> {
        if self.inhibit.is_some() {
            Ok(())
        } else {
            Err(MotorCommandError::SessionInactive)
        }
    }

    /// Return whether this session still holds live motor and shutdown-inhibit ownership.
    #[must_use]
    pub const fn is_active(&self) -> bool {
        self.inhibit.is_some()
    }

    /// Return whether controller DC calibration has completed.
    #[must_use]
    pub fn dc_calibration_done(&self) -> bool {
        self.motor.dc_calibration_done()
    }

    /// Return the resolved active motor (`1` or `2`), honoring ISR context and fallback from `0`.
    pub fn active_motor(&self) -> Result<ActiveMotor, ActiveMotorError> {
        self.motor.active_motor()
    }

    /// Return the firmware-selected motor-control thread.
    pub fn selected_motor(&self) -> Result<MotorSelection, MotorSelectionError> {
        self.motor.selected_motor()
    }

    /// Select the active firmware motor-control thread while this session is live.
    pub fn select_motor(&mut self, motor: MotorSelection) -> Result<(), MotorCommandError> {
        self.ensure_live()?;
        self.motor.select_motor(motor);
        Ok(())
    }

    /// Refresh the controller's motor-command watchdog timeout while this session is live.
    pub fn reset_timeout(&mut self) -> Result<(), MotorCommandError> {
        self.ensure_live()?;
        self.motor.reset_timeout();
        Ok(())
    }

    /// Set the delay used when the controller turns current off.
    pub fn set_current_off_delay(&mut self, delay: VescSeconds) -> Result<(), MotorCommandError> {
        self.ensure_live()?;
        self.motor.set_current_off_delay(delay)
    }

    /// Apply a signed motor-current command.
    pub fn set_current(&mut self, current: MotorCurrent) -> Result<(), MotorCommandError> {
        self.ensure_live()?;
        self.motor.set_current(current)
    }

    /// Apply a normalized relative motor-current command.
    pub fn set_current_relative(
        &mut self,
        current: CurrentRelative,
    ) -> Result<(), MotorCommandError> {
        self.ensure_live()?;
        self.motor.set_current_relative(current);
        Ok(())
    }

    /// Apply a normalized relative braking-current command.
    pub fn set_brake_current_relative(
        &mut self,
        current: BrakeCurrentRelative,
    ) -> Result<(), MotorCommandError> {
        self.ensure_live()?;
        self.motor.set_brake_current_relative(current);
        Ok(())
    }

    /// Apply a firmware PID speed target.
    pub fn set_pid_speed(&mut self, speed: ElectricalSpeed) -> Result<(), MotorCommandError> {
        self.ensure_live()?;
        self.motor.set_pid_speed(speed)
    }

    /// Apply a firmware PID position target.
    pub fn set_pid_position(&mut self, position: PidPosition) -> Result<(), MotorCommandError> {
        self.ensure_live()?;
        self.motor.set_pid_position(position)
    }

    /// Apply a duty-cycle command.
    pub fn set_duty_cycle(&mut self, duty: DutyCycle) -> Result<(), MotorCommandError> {
        self.ensure_live()?;
        self.motor.set_duty_cycle(duty);
        Ok(())
    }

    /// Apply a duty-cycle command without firmware ramping.
    pub fn set_duty_cycle_without_ramping(
        &mut self,
        duty: DutyCycle,
    ) -> Result<(), MotorCommandError> {
        self.ensure_live()?;
        self.motor.set_duty_cycle_without_ramping(duty);
        Ok(())
    }

    /// Apply a braking-current command.
    pub fn set_brake_current(&mut self, current: BrakeCurrent) -> Result<(), MotorCommandError> {
        self.ensure_live()?;
        self.motor.set_brake_current(current)
    }

    /// Apply a handbrake-current command.
    pub fn set_handbrake(&mut self, current: HandbrakeCurrent) -> Result<(), MotorCommandError> {
        self.ensure_live()?;
        self.motor.set_handbrake(current)
    }

    /// Apply a relative handbrake command.
    pub fn set_handbrake_relative(
        &mut self,
        current: HandbrakeRelative,
    ) -> Result<(), MotorCommandError> {
        self.ensure_live()?;
        self.motor.set_handbrake_relative(current);
        Ok(())
    }

    fn end_inner(
        &mut self,
        timeout: VescSeconds,
        wait: impl FnOnce(
            &FirmwareMotorOutput,
            VescSeconds,
        ) -> Result<MotorReleaseOutcome, MotorCommandError>,
    ) -> Result<MotorReleaseOutcome, MotorCommandError> {
        let Some(inhibit) = self.inhibit.take() else {
            return Err(MotorCommandError::SessionInactive);
        };
        self.motor.release_motor();
        let outcome = wait(&self.motor, timeout);
        drop(inhibit);
        outcome
    }

    /// Release motor output, wait up to `timeout` for firmware release, and restore shutdown.
    pub fn end(mut self, timeout: VescSeconds) -> Result<MotorReleaseOutcome, MotorCommandError> {
        self.end_inner(timeout, |motor, duration| {
            motor.wait_for_motor_release(duration)
        })
    }
}

impl Drop for MotorCommandSession {
    fn drop(&mut self) {
        if let Some(inhibit) = self.inhibit.take() {
            self.motor.release_motor();
            drop(inhibit);
        }
    }
}

/// Concrete `Copy` handle for live firmware motor output commands.
#[derive(Debug, Clone, Copy)]
pub struct FirmwareMotorOutput {
    _private: (),
}

impl FirmwareMotorOutput {
    pub(crate) const fn new() -> Self {
        Self { _private: () }
    }

    /// Acquire exclusive scoped motor output ownership paired with shutdown inhibition.
    pub fn begin_session(
        &self,
        inputs: crate::FirmwareInputs,
    ) -> Result<MotorCommandSession, MotorSessionError> {
        MotorCommandSession::acquire(*self, inputs)
    }

    /// Return whether controller DC calibration has completed.
    #[must_use]
    pub fn dc_calibration_done(&self) -> bool {
        // SAFETY: `mc_dccal_done` takes no pointers and reads a firmware status flag.
        unsafe { crate::ffi::mc_dccal_done() }
    }

    /// Register an exclusive low-level PWM callback.
    ///
    /// # Safety
    ///
    /// `callback` must be a valid firmware-compatible callback for the entire
    /// time the returned lease is alive.
    pub unsafe fn register_pwm_callback(
        &self,
        callback: PwmCallback,
    ) -> Result<PwmCallbackLease, PwmCallbackError> {
        // SAFETY: the caller upholds the PWM callback lifetime and ISR-context contract.
        unsafe { PwmCallbackLease::register(callback) }
    }

    /// Return the resolved active motor (`1` or `2`), honoring ISR context and fallback from `0`.
    pub fn active_motor(&self) -> Result<ActiveMotor, ActiveMotorError> {
        // SAFETY: `mc_motor_now` takes no pointers and returns a resolved motor index scalar.
        ActiveMotor::try_from(unsafe { crate::ffi::mc_motor_now() })
    }

    /// Return the firmware-selected motor-control thread.
    pub fn selected_motor(&self) -> Result<MotorSelection, MotorSelectionError> {
        // SAFETY: `mc_get_motor_thread` takes no pointers and returns a motor thread index scalar.
        MotorSelection::try_from(unsafe { crate::ffi::mc_get_motor_thread() })
    }

    /// Select the active firmware motor-control thread.
    pub fn select_motor(&self, motor: MotorSelection) {
        // SAFETY: `motor.index()` is a validated firmware motor-thread index scalar.
        unsafe { crate::ffi::mc_select_motor_thread(motor.index()) };
    }

    /// Refresh the controller's motor-command watchdog timeout.
    pub fn reset_timeout(&self) {
        // SAFETY: `timeout_reset` takes no pointers and refreshes firmware's command timeout.
        unsafe { crate::ffi::timeout_reset() };
    }

    /// Set the delay used when the controller turns current off.
    pub fn set_current_off_delay(&self, delay: VescSeconds) -> Result<(), MotorCommandError> {
        let seconds = delay.as_seconds();
        ensure_finite(seconds)?;
        // SAFETY: `mc_set_current_off_delay` takes a scalar duration with no pointer preconditions.
        unsafe { crate::ffi::mc_set_current_off_delay(seconds) };
        Ok(())
    }

    /// Apply a signed motor-current command.
    pub fn set_current(&self, current: MotorCurrent) -> Result<(), MotorCommandError> {
        let amps = current.current().as_amps();
        ensure_finite(amps)?;
        // SAFETY: `mc_set_current` takes a scalar current with no pointer preconditions.
        unsafe { crate::ffi::mc_set_current(amps) };
        Ok(())
    }

    /// Apply a normalized relative motor-current command.
    pub fn set_current_relative(&self, current: CurrentRelative) {
        // SAFETY: `mc_set_current_rel` takes a bounded scalar ratio with no pointer preconditions.
        unsafe { crate::ffi::mc_set_current_rel(current.ratio().as_ratio()) };
    }

    /// Apply a normalized relative braking-current command.
    pub fn set_brake_current_relative(&self, current: BrakeCurrentRelative) {
        // SAFETY: `mc_set_brake_current_rel` takes a bounded scalar ratio with no pointer preconditions.
        unsafe { crate::ffi::mc_set_brake_current_rel(current.ratio().as_ratio()) };
    }

    /// Apply a firmware PID speed target.
    pub fn set_pid_speed(&self, speed: ElectricalSpeed) -> Result<(), MotorCommandError> {
        let rpm = speed.rpm().as_revolutions_per_minute();
        ensure_finite(rpm)?;
        // SAFETY: `mc_set_pid_speed` takes a scalar electrical RPM with no pointer preconditions.
        unsafe { crate::ffi::mc_set_pid_speed(rpm) };
        Ok(())
    }

    /// Apply a firmware PID position target.
    pub fn set_pid_position(&self, position: PidPosition) -> Result<(), MotorCommandError> {
        let degrees = position.angle().as_degrees();
        ensure_finite(degrees)?;
        // SAFETY: `mc_set_pid_pos` takes a scalar angle with no pointer preconditions.
        unsafe { crate::ffi::mc_set_pid_pos(degrees) };
        Ok(())
    }

    /// Apply a duty-cycle command.
    pub fn set_duty_cycle(&self, duty: DutyCycle) {
        // SAFETY: `mc_set_duty` takes a bounded scalar ratio with no pointer preconditions.
        unsafe { crate::ffi::mc_set_duty(duty.ratio().as_ratio()) };
    }

    /// Apply a duty-cycle command without firmware ramping.
    pub fn set_duty_cycle_without_ramping(&self, duty: DutyCycle) {
        // SAFETY: `mc_set_duty_noramp` takes a bounded scalar ratio with no pointer preconditions.
        unsafe { crate::ffi::mc_set_duty_noramp(duty.ratio().as_ratio()) };
    }

    /// Apply a braking-current command.
    pub fn set_brake_current(&self, current: BrakeCurrent) -> Result<(), MotorCommandError> {
        let amps = current.current().as_amps();
        ensure_finite(amps)?;
        // SAFETY: `mc_set_brake_current` takes a scalar current with no pointer preconditions.
        unsafe { crate::ffi::mc_set_brake_current(amps) };
        Ok(())
    }

    /// Apply a handbrake-current command.
    pub fn set_handbrake(&self, current: HandbrakeCurrent) -> Result<(), MotorCommandError> {
        let amps = current.current().as_amps();
        ensure_finite(amps)?;
        // SAFETY: `mc_set_handbrake` takes a scalar current with no pointer preconditions.
        unsafe { crate::ffi::mc_set_handbrake(amps) };
        Ok(())
    }

    /// Apply a relative handbrake command.
    pub fn set_handbrake_relative(&self, current: HandbrakeRelative) {
        // SAFETY: `mc_set_handbrake_rel` takes a bounded scalar ratio with no pointer preconditions.
        unsafe { crate::ffi::mc_set_handbrake_rel(current.ratio().as_ratio()) };
    }

    /// Reset accumulated motor statistics.
    pub fn reset_statistics(&self) {
        // SAFETY: `mc_stat_reset` takes no pointers and resets firmware motor statistics.
        unsafe { crate::ffi::mc_stat_reset() };
    }

    /// Update the firmware PID-position offset with an explicit persistence policy.
    pub fn update_pid_position_offset(
        &self,
        position: PidPosition,
        persistence: PidPositionOffsetPersistence,
    ) {
        // SAFETY: `mc_update_pid_pos_offset` takes scalar angle and persistence flags.
        unsafe {
            crate::ffi::mc_update_pid_pos_offset(
                position.angle().as_degrees(),
                persistence.stores(),
            );
        };
    }

    /// Set the firmware-owned odometer distance in meters.
    pub fn set_odometer(&self, odometer: OdometerMeters) {
        // SAFETY: `mc_set_odometer` takes a scalar meter count with no pointer preconditions.
        unsafe { crate::ffi::mc_set_odometer(odometer.as_meters()) };
    }

    /// Set the relative tachometer and return its previous value.
    #[must_use]
    pub fn set_tachometer(&self, steps: TachometerSteps) -> TachometerSteps {
        // SAFETY: `mc_set_tachometer_value` takes a scalar step count with no pointer preconditions.
        TachometerSteps::from_steps(unsafe {
            crate::ffi::mc_set_tachometer_value(steps.as_steps())
        })
    }

    /// Release the motor output.
    pub fn release_motor(&self) {
        // SAFETY: `mc_release_motor` takes no pointers and releases the firmware motor output.
        unsafe { crate::ffi::mc_release_motor() };
    }

    /// Wait up to `timeout` for the motor output to be released.
    pub fn wait_for_motor_release(
        &self,
        timeout: VescSeconds,
    ) -> Result<MotorReleaseOutcome, MotorCommandError> {
        let seconds = timeout.as_seconds();
        ensure_finite(seconds)?;
        // SAFETY: `mc_wait_for_motor_release` takes a scalar timeout with no pointer preconditions.
        Ok(motor_release_outcome(unsafe {
            crate::ffi::mc_wait_for_motor_release(seconds)
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::{
        DirectionalCurrentLimits, battery_cell_count_from_firmware, current_limit_saturation,
        duty_cycle_from_firmware, duty_cycle_limit_from_firmware,
    };
    use crate::{Current, DutyCycle, Ratio, SignedRatio};

    #[test]
    fn duty_cycle_preserves_direction_and_normalizes_invalid_values() {
        assert_eq!(duty_cycle_from_firmware(f32::NAN).ratio().as_ratio(), 0.0);
        assert_eq!(duty_cycle_from_firmware(-0.42).ratio().as_ratio(), -0.42);
        assert_eq!(duty_cycle_from_firmware(2.0).ratio().as_ratio(), 1.0);
    }

    #[test]
    fn battery_cell_count_accepts_only_positive_u16_firmware_values() {
        assert_eq!(battery_cell_count_from_firmware(-1), None);
        assert_eq!(battery_cell_count_from_firmware(0), None);
        assert_eq!(battery_cell_count_from_firmware(65_536), None);
        assert_eq!(
            battery_cell_count_from_firmware(18),
            Some(crate::BatteryCellCount::try_new(18).expect("positive count")),
        );
    }

    #[test]
    fn duty_cycle_limit_normalizes_firmware_config_at_the_boundary() {
        assert_eq!(
            duty_cycle_limit_from_firmware(f32::NAN).ratio().as_ratio(),
            0.0
        );
        assert_eq!(
            duty_cycle_limit_from_firmware(0.95).ratio().as_ratio(),
            0.95
        );
        assert_eq!(duty_cycle_limit_from_firmware(2.0).ratio().as_ratio(), 1.0);
        assert_eq!(
            duty_cycle_limit_from_firmware(0.95)
                .reduced_by(Ratio::from_ratio_const(0.05))
                .ratio()
                .as_ratio(),
            0.9
        );
        assert_eq!(
            DutyCycle::new(SignedRatio::from_ratio_const(-0.85))
                .magnitude()
                .as_ratio(),
            0.85
        );
    }

    #[test]
    fn current_limit_saturation_normalizes_sign_zero_and_overload() {
        assert_eq!(
            current_limit_saturation(Current::from_amps(-10.0), Current::from_amps(-20.0)),
            Ratio::from_ratio_const(0.5)
        );
        assert_eq!(
            current_limit_saturation(Current::from_amps(5.0), Current::ZERO),
            Ratio::ZERO
        );
        assert_eq!(
            current_limit_saturation(Current::from_amps(30.0), Current::from_amps(20.0)),
            Ratio::FULL
        );
    }

    #[test]
    fn directional_current_limits_select_by_current_sign() {
        let limits = DirectionalCurrentLimits::new(20_u8, 10_u8);

        assert_eq!(limits.for_current(Current::from_amps(1.0)), 20);
        assert_eq!(limits.for_current(Current::ZERO), 20);
        assert_eq!(limits.for_current(Current::from_amps(-1.0)), 10);
        assert_eq!(limits.positive(), 20);
        assert_eq!(limits.negative(), 10);
    }

    #[test]
    fn motor_command_session_preconditions_reject_missing_capability_and_disabled_output() {
        let motor = super::FirmwareMotorOutput::new();
        let inputs = crate::FirmwareInputs::new();

        assert_eq!(
            super::MotorCommandSession::acquire_with_probes(motor, inputs, || false, || Ok(false))
                .err(),
            Some(super::MotorSessionError::CapabilityUnavailable)
        );
        assert_eq!(
            super::MotorCommandSession::acquire_with_probes(motor, inputs, || true, || Ok(true))
                .err(),
            Some(super::MotorSessionError::OutputDisabled)
        );
        assert_eq!(
            super::MotorCommandSession::acquire_with_probes(
                motor,
                inputs,
                || true,
                || Err(crate::InputError::Unsupported),
            )
            .err(),
            Some(super::MotorSessionError::CapabilityUnavailable)
        );
    }
}
