use super::FloatOutBoyShared;
use super::state::FloatOutBoyPackageState;
use crate::balance::BalanceFilter;
use crate::config::{FloatOutBoyConfigEditor, FloatOutBoyConfigImage};
use crate::package::RideData;
use crate::protocol::*;
use vescpkg_rs::test_support::{FirmwareTest, TestPackage, TestWorker};
use vescpkg_rs::*;

pub(crate) fn board(run: FloatOutBoyRunState, mode: FloatOutBoyMode) -> FloatOutBoyPackageState {
    FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(run, mode))
}

pub(super) fn tick(state: &mut FloatOutBoyPackageState, fw: &FirmwareTest, at: u32) {
    state.refresh_runtime_state(fw.telemetry(), &fw.imu(), SystemInstant::from_ticks(at));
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
        MotorCurrent::new(Current::from_amps(9.0)),
        crate::motor_torque::MotorTorque::from_newton_meters(4.0),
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

vescpkg_rs::typed_field_groups! {
    attributes { #[derive(Debug, Default, Clone, Copy, PartialEq)] }
    /// Independent firmware readings for codec tests.
    pub struct ReplyTelemetry {
        foc_id_current: Option<MotorCurrent> => foc_id_current => with_foc_id_current,
        distance_abs: TripDistance => distance_abs => with_distance_abs,
        temperatures: FloatOutBoyRealtimeMotorTemperatures => temperatures => with_temperatures,
        odometer: OdometerMeters => odometer => with_odometer,
        discharged_charge: AmpHoursDischarged => discharged_charge => with_discharged_charge,
        charged_charge: AmpHoursCharged => charged_charge => with_charged_charge,
        discharged_energy: WattHoursDischarged => discharged_energy => with_discharged_energy,
        charged_energy: WattHoursCharged => charged_energy => with_charged_energy,
        battery_level: BatteryLevel => battery_level => with_battery_level,
    }
}

impl ReplyTelemetry {
    pub(crate) fn firmware(self, ride: &RideData) -> FirmwareTest {
        FirmwareTest::new()
            .with_input_voltage(InputVoltage::new(ride.motor_battery_voltage().voltage()))
            .with_temperatures(self.temperatures().mosfet(), self.temperatures().motor())
            .with_trip_distance(self.distance_abs())
            .with_ride_totals(
                self.odometer(),
                self.discharged_charge(),
                self.charged_charge(),
                self.discharged_energy(),
                self.charged_energy(),
                self.battery_level(),
            )
            .with_d_axis_current(
                self.foc_id_current()
                    .map(|current| DCurrent::new(current.current())),
            )
    }
}

pub(crate) fn sample_reply_telemetry() -> ReplyTelemetry {
    ReplyTelemetry::new(
        Some(MotorCurrent::new(Current::from_amps(2.0))),
        TripDistance::new(Distance::from_meters(64.0)),
        FloatOutBoyRealtimeMotorTemperatures::new(
            MosfetTemperature::new(Temperature::from_degrees_celsius(44.0)),
            MotorTemperature::new(Temperature::from_degrees_celsius(51.5)),
        ),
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
    editable_config_from_bytes(&state.serialized_config())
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
    let saved_core = state.test_imu_core_for_test();
    let (mut shared, perms) =
        FloatOutBoyShared::from_state_with_imu_perms_for_test(core::mem::take(state));
    let mut handler = super::FloatOutBoyImuRead::from_perms_for_test(perms);
    handler.set_core_for_test(saved_core);
    let mut lock = NoSlowIo::new_for_test();
    let effects = FirmwareEffects::new_for_test();
    let fw = effects.firmware();
    vescpkg_rs::ImuReadHandler::read(
        &mut handler,
        &shared,
        stationary_imu_sample(pitch),
        &fw,
        &mut lock,
    );
    shared.sync_imu_into_state();
    *state = core::mem::take(shared.state_mut());
    state.set_test_imu_core_for_test(handler.into_core_for_test());
}

/// Dispatch one app-data packet directly through `app_data::dispatch_app_data` with custom
/// telemetry and clock closures, returning `(handled, staged_reply_bytes)`.
pub(crate) fn dispatch_with_telemetry(
    state: &mut FloatOutBoyPackageState,
    telemetry: FirmwareMotorTelemetry,
    now: &mut impl FnMut() -> SystemInstant,
    packet: &[u8],
) -> (bool, Option<std::vec::Vec<u8>>) {
    let saved_imu_publish_cache = (state.imu_cfg_ver, state.imu_events_ver);
    let (mut shared, _imu_perms, app_perms, mut tokens) =
        FloatOutBoyShared::from_state_with_perms_for_test(core::mem::take(state));
    let mut app_data = super::FloatOutBoyAppData::from_perms_for_test(app_perms);
    let mut effects = FirmwareEffects::new_for_test();
    let fw = effects.firmware();
    let mut response = [0; MAX_APP_DATA_PAYLOAD_LEN];
    let mut reply = AppDataReply::new_for_test(&mut response);
    let handled = super::app_data::dispatch_app_data(
        &mut app_data,
        &shared,
        &mut super::app_data::AppDataDispatch {
            fw,
            io: &mut effects,
            telemetry: &telemetry,
            now,
        },
        &mut reply,
        packet,
    );
    if handled {
        let flush_now = now();
        super::threads::drain_main_inputs_only_for_test(
            &shared,
            &mut tokens.main_seed,
            &effects,
            flush_now,
        );
    }
    let bytes = reply.staged_bytes().map(<[u8]>::to_vec);
    *state = core::mem::take(shared.state_mut());
    (state.imu_cfg_ver, state.imu_events_ver) = saved_imu_publish_cache;
    (handled, bytes)
}

pub(crate) fn send(
    state: &mut FloatOutBoyPackageState,
    fw: &FirmwareTest,
    at: u32,
    packet: &[u8],
) -> bool {
    dispatch_with_telemetry(
        state,
        fw.telemetry(),
        &mut || SystemInstant::from_ticks(at),
        packet,
    )
    .0
}

pub(crate) fn send_app_data_reply(
    state: &mut FloatOutBoyPackageState,
    telemetry: vescpkg_rs::FirmwareMotorTelemetry,
    now: SystemInstant,
    packet: &[u8],
) -> (bool, std::vec::Vec<u8>) {
    let (handled, reply) = dispatch_with_telemetry(state, telemetry, &mut || now, packet);
    (handled, reply.unwrap_or_default())
}

/// Start the real Float Out Boy package, move `state` into its shared domain, run `operation`
/// through the package's registered callbacks, then move the resulting state back out.
pub(crate) fn run_in_package<R>(
    firmware: &FirmwareTest,
    state: &mut FloatOutBoyPackageState,
    operation: impl FnOnce(&mut TestPackage<crate::FloatOutBoyPackage>) -> R,
) -> R {
    let mut package = firmware
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start Float Out Boy");
    let saved_imu_publish_cache = (state.imu_cfg_ver, state.imu_events_ver);
    package.with_state_mut(|installed| {
        core::mem::swap(installed, state);
        installed.pending_config_ack = None;
        installed.main_to_aux_publish = super::state::AuxPublishState::Pending;
    });
    let result = operation(&mut package);
    let mut seed = super::state::MainWorkerSeed::dummy_for_test();
    let effects = FirmwareEffects::new_for_test();
    super::threads::drain_main_inputs_only_for_test(
        package.shared(),
        &mut seed,
        &effects,
        firmware.firmware().clock().now(),
    );
    package.shared().sync_imu_into_state();
    package.with_state_mut(|installed| {
        core::mem::swap(installed, state);
        (state.imu_cfg_ver, state.imu_events_ver) = saved_imu_publish_cache;
    });
    assert_eq!(package.stop(), PackageStopDisposition::Drop);
    result
}

/// Dispatch one app-data packet through the package's registered callback at `at`, returning the
/// reply bytes it staged, if any.
pub(crate) fn dispatch(
    state: &mut FloatOutBoyPackageState,
    firmware: &FirmwareTest,
    at: u32,
    packet: &[u8],
) -> Option<std::vec::Vec<u8>> {
    firmware.set_clock_ticks(at);
    run_in_package(firmware, state, |package| {
        package
            .dispatch_app_data(packet)?
            .as_bytes()
            .map(<[u8]>::to_vec)
    })
}

pub(crate) fn set_custom_config(
    firmware: &FirmwareTest,
    state: &mut FloatOutBoyPackageState,
    config: &[u8],
) -> bool {
    run_in_package(firmware, state, |package| {
        package.set_custom_config(config).is_ok()
    })
}

pub(crate) fn current_custom_config(
    firmware: &FirmwareTest,
    state: &mut FloatOutBoyPackageState,
) -> std::vec::Vec<u8> {
    run_in_package(firmware, state, |package| package.get_custom_config(false))
}

pub(in crate::package) fn dummy_start_tokens() -> super::state::FloatOutBoyStartTokens {
    super::state::FloatOutBoyStartTokens {
        main_seed: super::state::MainWorkerSeed {
            #[cfg(test)]
            test_tune_order: 0,
            main_state: vescpkg_rs::OwnerCell::<(), super::state::MainStateTag>::new_pair(()).1,
            tx: super::state::MainPublishPerms {
                tx: vescpkg_rs::Seqlock::<u32, super::state::MainWriterTag>::new_pair(0).1,
                cfg_tx: vescpkg_rs::Seqlock::<u32, super::imu_callback::ImuCfgTag>::new_pair(0).1,
                events_tx: vescpkg_rs::Seqlock::<u32, super::imu_callback::ImuEventsTag>::new_pair(
                    0,
                )
                .1,
                rx: vescpkg_rs::SpscQueue::<
                    u8,
                    1,
                    super::app_data::MainCmdProdTag,
                    super::state::MainConsumerTag,
                >::new_parts()
                .2,
            },
        },
        aux_seed: super::state::AuxWorkerSeed {
            aux_event_tx: vescpkg_rs::SpscQueue::<
                u8,
                1,
                super::threads::AuxEventProdTag,
                super::state::MainConsumerTag,
            >::new_parts()
            .1,
            leds_perm: vescpkg_rs::OwnerCell::<(), super::state::AuxLedsTag>::new_pair(()).1,
        },
    }
}

pub(crate) trait TestWorkerSeed: Sized {
    fn dummy_for_test() -> Self;
}

impl TestWorkerSeed for super::state::MainWorkerSeed {
    fn dummy_for_test() -> Self {
        dummy_start_tokens().main_seed
    }
}

impl TestWorkerSeed for super::state::AuxWorkerSeed {
    fn dummy_for_test() -> Self {
        dummy_start_tokens().aux_seed
    }
}

pub(crate) trait FloatOutBoyPackageTestExt {
    fn with_state<R>(&self, f: impl FnOnce(&FloatOutBoyPackageState) -> R) -> R;
    fn with_state_mut<R>(&self, f: impl FnOnce(&mut FloatOutBoyPackageState) -> R) -> R;
    fn flush_main_commands(&self, now: SystemInstant);
    fn worker<W>(&self) -> Option<TestWorker<'_, crate::FloatOutBoyPackage, W>>
    where
        W: Worker<FloatOutBoyShared>,
        W::Seed: TestWorkerSeed;
}

impl FloatOutBoyPackageTestExt for TestPackage<crate::FloatOutBoyPackage> {
    fn with_state<R>(&self, f: impl FnOnce(&FloatOutBoyPackageState) -> R) -> R {
        self.shared().with_state(f)
    }

    fn with_state_mut<R>(&self, f: impl FnOnce(&mut FloatOutBoyPackageState) -> R) -> R {
        self.shared().with_state_mut(f)
    }

    fn flush_main_commands(&self, now: SystemInstant) {
        let mut seed = super::state::MainWorkerSeed::dummy_for_test();
        let effects = FirmwareEffects::new_for_test();
        super::threads::flush_main_inputs_for_test(self.shared(), &mut seed, &effects, now);
    }

    fn worker<W>(&self) -> Option<TestWorker<'_, crate::FloatOutBoyPackage, W>>
    where
        W: Worker<FloatOutBoyShared>,
        W::Seed: TestWorkerSeed,
    {
        self.spawn_worker_harness::<W>(W::Seed::dummy_for_test())
    }
}

pub(super) fn output_alpha() -> f32 {
    vesc_units::numeric::ema_alpha(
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
        color_order: crate::leds::FloatOutBoyLedColorOrder::Grb,
        reverse: false,
    }
}

use vesc_math::{cos, sin};
