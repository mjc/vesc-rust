use super::state::FloatOutBoyPackageState;
use crate::balance::BalanceFilter;
use crate::config::{FloatOutBoyConfigEditor, FloatOutBoyConfigImage};
use crate::package::RideData;
use crate::protocol::*;
use vescpkg_rs::test_support::{FirmwareTest, TestCallbackContext};
use vescpkg_rs::*;

pub(crate) fn board(run: FloatOutBoyRunState, mode: FloatOutBoyMode) -> FloatOutBoyPackageState {
    FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(run, mode))
}

pub(super) fn tick(state: &mut FloatOutBoyPackageState, fw: &FirmwareTest, at: u32) {
    let mut local = super::state::MainLoopLocalState::for_state(state);
    tick_with(state, &mut local, fw, at);
}

pub(super) fn tick_with(
    state: &mut FloatOutBoyPackageState,
    local: &mut super::state::MainLoopLocalState,
    fw: &FirmwareTest,
    at: u32,
) {
    state.refresh_runtime_state(
        local,
        &fw.telemetry(),
        &fw.imu(),
        SystemInstant::from_ticks(at),
    );
}

pub(crate) fn send(
    state: &mut FloatOutBoyPackageState,
    fw: &FirmwareTest,
    at: u32,
    packet: &[u8],
) -> bool {
    dispatch(
        state,
        &fw.telemetry(),
        &mut || SystemInstant::from_ticks(at),
        packet,
    )
    .0
}

pub(crate) fn sample_all_data_payloads() -> RideData {
    sample_all_data_payloads_with_ride_state(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal)
}

pub(super) fn sample_all_data_payloads_with_ride_state(
    run_state: FloatOutBoyRunState,
    mode: FloatOutBoyMode,
) -> RideData {
    let ride_state = FloatOutBoyRideState::new(
        run_state,
        mode,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyStopCondition::None,
    );
    let footpad = FloatOutBoyFootpadSample::new(
        Voltage::from_volts(0.60),
        Voltage::from_volts(0.40),
        FloatOutBoyFootpadState::Both,
    );
    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
        Angle::from_degrees(1.0),
        Angle::from_degrees(0.0),
        Angle::from_degrees(-1.0),
        Angle::from_degrees(2.0),
        Angle::from_degrees(-2.0),
        Angle::from_degrees(3.0),
    );

    RideData::new(
        crate::balance::LoopState {
            balance_current: MotorCurrent::new(Current::from_amps(9.0)),
            booster_torque: crate::motor_torque::MotorTorque::from_newton_meters(4.0),
            ..crate::balance::LoopState::default()
        },
        Angle::from_radians(1.2),
        Angle::from_radians(-0.5),
        Angle::from_radians(2.3),
        ride_state,
        FloatOutBoyBeepReason::LowVoltage,
        footpad,
        setpoints,
        BatteryVoltage::new(Voltage::from_volts(72.0)),
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1200.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(3.0)),
        FloatOutBoyRealtimeMotorCurrents::new(
            MotorCurrent::new(Current::from_amps(5.0)),
            DirectionalMotorCurrent::new(Current::from_amps(5.0)),
            DirectionalMotorCurrent::new(Current::from_amps(5.0)),
            BatteryCurrent::new(Current::from_amps(-2.0)),
        ),
        DutyCycle::new(SignedRatio::from_ratio_const(-0.25)),
        BatteryCurrent::new(Current::from_amps(1.2)),
        BatteryVoltage::new(Voltage::from_volts(82.4)),
    )
}

pub(crate) fn sample_reply_telemetry() -> FloatOutBoyAllDataLiveValues {
    FloatOutBoyAllDataLiveValues::new(
        Some(MotorCurrent::new(Current::from_amps(2.0))),
        TripDistance::new(Distance::from_meters(64.0)),
        FloatOutBoyRealtimeMotorTemperatures::new(
            MosfetTemperature::new(Temperature::from_degrees_celsius(44.0)),
            MotorTemperature::new(Temperature::from_degrees_celsius(51.5)),
        ),
        None,
        OdometerMeters::from_meters(123_456),
        AmpHoursDischarged::new(Charge::from_amp_hours(3.2)),
        AmpHoursCharged::new(Charge::from_amp_hours(0.8)),
        WattHoursDischarged::new(Energy::from_watt_hours(170.0)),
        WattHoursCharged::new(Energy::from_watt_hours(18.5)),
        BatteryLevel::from_fraction(0.72),
    )
}

pub(super) fn balance_filter_with_pitch(pitch: Angle) -> BalanceFilter {
    let pitch_radians = pitch.as_radians();
    // Float Out Boy reads pitch from quaternion with
    // `balance_filter_get_pitch` at `third_party/float-out-boy/src/balance_filter.c:145-154`.
    BalanceFilter::from_orientation(ImuOrientation::from_quaternion(
        ImuQuaternion::from_components(
            ImuQuaternionW::new(cos(pitch_radians * 0.5)),
            ImuQuaternionX::new(0.0),
            ImuQuaternionY::new(sin(pitch_radians * 0.5)),
            ImuQuaternionZ::new(0.0),
        ),
    ))
}

pub(super) fn default_float_out_boy_config_bytes() -> [u8; crate::config::FLOAT_OUT_BOY_CONFIG_LEN]
{
    crate::config::FLOAT_OUT_BOY_DEFAULT_CONFIG
}

pub(super) fn editable_config_from_bytes(bytes: &[u8]) -> FloatOutBoyConfigImage {
    FloatOutBoyConfigImage::from_serialized(bytes).expect("valid Float Out Boy config")
}

pub(super) fn editable_config_from_state(
    state: &FloatOutBoyPackageState,
) -> FloatOutBoyConfigImage {
    editable_config_from_bytes(state.serialized_config())
}

pub(super) fn store_config(state: &mut FloatOutBoyPackageState, config: &FloatOutBoyConfigImage) {
    assert!(state.store_serialized_config(config.as_bytes()));
}

pub(super) trait FloatOutBoyConfigTestBytes {
    fn edit_float_out_boy_config(&mut self, edit: impl FnOnce(&mut FloatOutBoyConfigEditor<'_>));
}

impl FloatOutBoyConfigTestBytes for [u8; crate::config::FLOAT_OUT_BOY_CONFIG_LEN] {
    fn edit_float_out_boy_config(&mut self, edit: impl FnOnce(&mut FloatOutBoyConfigEditor<'_>)) {
        let mut config =
            FloatOutBoyConfigImage::from_serialized(self).expect("valid Float Out Boy config");
        edit(&mut config.editor());
        *self = *config.as_bytes();
    }
}

pub(super) fn edit_config(
    state: &mut FloatOutBoyPackageState,
    edit: impl FnOnce(&mut FloatOutBoyConfigEditor<'_>),
) {
    let mut config = editable_config_from_state(state);
    edit(&mut config.editor());
    store_config(state, &config);
}

pub(super) fn configure_startup_click(state: &mut FloatOutBoyPackageState, current: WireByte) {
    edit_config(state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::CLICK_CURRENT_FIELD,
            current
        ));
    });
}

pub(super) fn stationary_imu_sample(pitch: Angle) -> ImuReadSample {
    let pitch_radians = pitch.as_radians();
    ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(-sin(pitch_radians))),
            ImuAccelerationY::new(AccelerationG::ZERO),
            ImuAccelerationZ::new(AccelerationG::from_g(cos(pitch_radians))),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::ZERO),
            ImuAngularRatePitch::new(AngularVelocity::ZERO),
            ImuAngularRateYaw::new(AngularVelocity::ZERO),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::new(MagneticFluxDensity::from_microteslas(0.0)),
            ImuMagneticFieldY::new(MagneticFluxDensity::from_microteslas(0.0)),
            ImuMagneticFieldZ::new(MagneticFluxDensity::from_microteslas(0.0)),
        ),
        crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
    )
}

pub(super) fn run_stationary_imu_tick(state: &mut FloatOutBoyPackageState, pitch: Angle) {
    TestCallbackContext::new(state)
        .imu_read::<super::imu_callback::FloatOutBoyImuRead>(stationary_imu_sample(pitch));
}

pub(super) fn output_alpha() -> f32 {
    vescpkg_rs::ema_alpha(
        vescpkg_rs::Frequency::from_hertz(25.0),
        crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE,
    )
}

pub(super) fn collect_beeper_ticks(
    state: &mut FloatOutBoyPackageState,
    ticks: impl IntoIterator<Item = usize>,
) -> std::vec::Vec<(usize, crate::beeper::FloatOutBoyBeeperLevel)> {
    ticks
        .into_iter()
        .filter_map(|tick| state.tick_beeper().map(|level| (tick, level)))
        .collect()
}

pub(super) fn send_app_data_reply(
    state: &mut FloatOutBoyPackageState,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    now: SystemInstant,
    packet: &[u8],
) -> (bool, std::vec::Vec<u8>) {
    let (handled, reply) = dispatch(state, telemetry, &mut || now, packet);
    (handled, reply.as_bytes().unwrap_or_default().to_vec())
}

pub(super) fn dispatch(
    state: &mut FloatOutBoyPackageState,
    telemetry: &impl MotorTelemetry,
    now: &mut impl FnMut() -> SystemInstant,
    packet: &[u8],
) -> (bool, vescpkg_rs::test_support::TestAppDataReply) {
    TestCallbackContext::new(state).with_reply(|context, reply| {
        super::callbacks::dispatch_app_data(context, telemetry, reply, packet, now)
    })
}

pub(crate) trait FloatOutBoyFirmwareTestExt {
    fn with_zero_motor(self) -> Self;
    fn with_motor_erpm(self, erpm: f32) -> Self;
    fn with_motor_erpm_duty(self, erpm: f32, duty: f32) -> Self;
}

impl FloatOutBoyFirmwareTestExt for FirmwareTest {
    fn with_zero_motor(self) -> Self {
        self.with_motor_erpm_duty(0.0, 0.0)
    }

    fn with_motor_erpm(self, erpm: f32) -> Self {
        self.with_motor_erpm_duty(erpm, 0.0)
    }

    fn with_motor_erpm_duty(self, erpm: f32, duty: f32) -> Self {
        self.with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(erpm)),
            VehicleSpeed::new(Speed::ZERO),
            TotalMotorCurrent::new(Current::ZERO),
            InputCurrent::new(Current::ZERO),
            DutyCycle::new(SignedRatio::from_ratio_const(duty)),
        )
    }
}

pub(crate) fn strip_of(
    order: crate::leds::FloatOutBoyLedStripOrder,
    count: u8,
) -> crate::leds::FloatOutBoyLedStripConfig {
    crate::leds::FloatOutBoyLedStripConfig {
        order,
        count,
        ..Default::default()
    }
}

use vescpkg_rs::{cos, sin};
