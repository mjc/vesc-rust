use super::FloatOutBoyPackageState;
use super::limits::traction_loss;
use crate::protocol::FloatOutBoyRealtimeMotorCurrents;
use vescpkg_rs::{
    BatteryCellCount, BatteryCurrent, BatteryVoltage, Current, DirectionalMotorCurrent, DutyCycle,
    DutyCycleLimit, ElectricalSpeed, FirmwareFault, Frequency, InputCurrent, InputVoltage,
    MosfetTemperature, MotorCurrent, MotorCurrentLimit, MotorTemperature, SampleRate, SignedRatio,
    SignedTripDistance, TemperatureLimitStart, TotalMotorCurrent, VehicleSpeed,
};
use vescpkg_rs::{DirectionalCurrentLimits, FirmwareMotorTelemetry};

const CURRENT_FILTER_Q: f32 = 0.707;
const DEFAULT_CURRENT_FILTER_FREQUENCY: Frequency = Frequency::from_hertz(20.0);

#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct MotorConfigSnapshot {
    pub(in crate::package) duty_max_with_margin: DutyCycleLimit,
    pub(in crate::package) motor_current_limits: DirectionalCurrentLimits<MotorCurrentLimit>,
    pub(in crate::package) battery_current_limits: DirectionalCurrentLimits<InputCurrent>,
    pub(in crate::package) mosfet_temperature_limit_start: TemperatureLimitStart,
    pub(in crate::package) motor_temperature_limit_start: TemperatureLimitStart,
    pub(in crate::package) battery_cell_count: Option<BatteryCellCount>,
    pub(in crate::package) motor_torque_constant: crate::motor_torque::MotorTorqueConstant,
    #[cfg(test)]
    pub(in crate::package) initialized: bool,
}

impl Default for MotorConfigSnapshot {
    fn default() -> Self {
        Self {
            duty_max_with_margin: DutyCycleLimit::default(),
            motor_current_limits: DirectionalCurrentLimits::default(),
            battery_current_limits: DirectionalCurrentLimits::default(),
            mosfet_temperature_limit_start: TemperatureLimitStart::default(),
            motor_temperature_limit_start: TemperatureLimitStart::default(),
            battery_cell_count: None,
            motor_torque_constant: crate::motor_torque::REFLOAT_COMPAT_TORQUE_CONSTANT,
            #[cfg(test)]
            initialized: false,
        }
    }
}

pub(super) fn current_filter_frequency(configured: Frequency) -> Frequency {
    if configured.as_hertz() < 1.0 {
        DEFAULT_CURRENT_FILTER_FREQUENCY
    } else {
        configured
    }
}

pub(in crate::package) fn snapshot_motor_config(
    telemetry: FirmwareMotorTelemetry,
    settings: vescpkg_rs::FirmwareSettings,
) -> MotorConfigSnapshot {
    MotorConfigSnapshot {
        duty_max_with_margin: telemetry
            .duty_cycle_limit()
            .reduced_by(traction_loss::DUTY_MARGIN),
        motor_current_limits: DirectionalCurrentLimits::new(
            telemetry.drive_current_limit(),
            telemetry.brake_current_limit(),
        ),
        battery_current_limits: DirectionalCurrentLimits::new(
            settings.input_current_max(),
            settings.input_current_min(),
        ),
        mosfet_temperature_limit_start: telemetry.mosfet_temperature_limit_start(),
        motor_temperature_limit_start: telemetry.motor_temperature_limit_start(),
        battery_cell_count: telemetry.battery_cell_count(),
        motor_torque_constant: crate::motor_torque::motor_torque_constant_from_firmware_config(
            settings.foc_motor_flux_linkage(),
            settings.motor_pole_count().ok(),
        ),
        #[cfg(test)]
        initialized: true,
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct MotorRuntimeSnapshot {
    pub(super) battery_current: InputCurrent,
    pub(super) duty_cycle: DutyCycle,
    pub(super) signed_trip_distance: SignedTripDistance,
    pub(super) mosfet_temperature: MosfetTemperature,
    pub(super) motor_temperature: MotorTemperature,
    pub(super) directional_motor_current: DirectionalMotorCurrent,
    pub(super) electrical_speed: ElectricalSpeed,
    pub(super) input_voltage: InputVoltage,
    pub(super) vehicle_speed: VehicleSpeed,
    pub(super) motor_current: TotalMotorCurrent,
    pub(super) firmware_fault: FirmwareFault,
}

pub(in crate::package) fn snapshot_motor_runtime(
    telemetry: FirmwareMotorTelemetry,
) -> MotorRuntimeSnapshot {
    MotorRuntimeSnapshot {
        battery_current: telemetry.battery_current(),
        duty_cycle: telemetry.duty_cycle(),
        signed_trip_distance: telemetry.signed_trip_distance(),
        mosfet_temperature: telemetry.mosfet_temperature(),
        motor_temperature: telemetry.motor_temperature(),
        directional_motor_current: telemetry.directional_motor_current(),
        electrical_speed: telemetry.electrical_speed(),
        input_voltage: telemetry.input_voltage(),
        vehicle_speed: telemetry.vehicle_speed(),
        motor_current: telemetry.motor_current(),
        firmware_fault: telemetry.firmware_fault(),
    }
}

#[cfg(test)]
pub(super) fn refresh_config(
    state: &mut FloatOutBoyPackageState,
    telemetry: FirmwareMotorTelemetry,
    settings: vescpkg_rs::FirmwareSettings,
) {
    state.motor_config = snapshot_motor_config(telemetry, settings);
}

pub(super) fn refresh(
    state: &mut FloatOutBoyPackageState,
    telemetry: &MotorRuntimeSnapshot,
    elapsed: vescpkg_rs::VescSeconds,
) {
    // C map: Float Out Boy v1.2.1 updates motor fields in `motor_data_update` at
    // `third_party/float-out-boy/src/motor_data.c:108-145`. Battery current uses the same first-order
    // smoothing expression from `third_party/float-out-boy/src/motor_data.c:140`; the package main
    // loop invokes this refresh before control aggregation like the source loop.
    let previous_battery_current = state.all_data_payloads.battery_current().current();
    let next_battery_current = telemetry.battery_current.current();
    let previous_duty_cycle = state.all_data_payloads.duty_cycle().ratio().as_ratio();
    let motor_duty = telemetry.duty_cycle.magnitude();
    let smoothing = state.motor_kinematics.smoothing;
    state.motor_duty_raw = motor_duty;
    let directional_current = telemetry.directional_motor_current;
    let filtered_current = DirectionalMotorCurrent::new(Current::from_amps(
        state
            .motor_current_filter
            .process(directional_current.current().as_amps()),
    ));
    let electrical_speed = telemetry.electrical_speed;
    let motor_erpm = electrical_speed.rpm();
    // Acceleration uses the configured 8 Hz moving-average window, with
    // elapsed time measured by the Main loop for each ERPM difference.
    state.motor_kinematics.motion.record(motor_erpm, elapsed);
    let ride = &mut state.all_data_payloads;
    ride.motor_battery_voltage = BatteryVoltage::new(telemetry.input_voltage.voltage());
    ride.electrical_speed = electrical_speed;
    ride.vehicle_speed = telemetry.vehicle_speed;
    ride.currents = FloatOutBoyRealtimeMotorCurrents::new(
        MotorCurrent::new(telemetry.motor_current.current()),
        directional_current,
        filtered_current,
        BatteryCurrent::new(previous_battery_current.lerp(next_battery_current, smoothing)),
    );
    ride.duty_cycle = DutyCycle::new(SignedRatio::clamped(
        previous_duty_cycle + smoothing * (motor_duty.as_ratio() - previous_duty_cycle),
    ));
}

pub(super) fn reconfigure_filters(state: &mut FloatOutBoyPackageState, frequency: SampleRate) {
    state.motor_current_filter.configure(
        current_filter_frequency(state.config.motor_current_filter_frequency()),
        frequency,
        CURRENT_FILTER_Q,
    );
}
