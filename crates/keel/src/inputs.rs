use super::{
    Firmware, Frame, HANDTEST_CURRENT, KeelShared, Observation, Pads, Protection, Reading, Sample,
};
use keel_core::balance::Bounds;
use keel_core::lifecycle::{
    BrakeMargin, Electrical, Envelope, IMU_PERIOD, RawElectrical, RawEnvelope, RawSupply,
    RollingLimit, Stop, Supply,
};
use vescpkg_rs::{
    Acceleration, AdcVoltage, AnalogPin, Angle, AngularVelocity, AttitudeEstimate, AttitudeStep,
    CentripetalAttitude, Current, FirmwareImu, ImuReadHandler, ImuReadSample, ImuReadiness,
    NoSlowIo, Ratio, Rpm, SignedRatio, Speed, Temperature, VescSeconds, Voltage,
};

const PAD_MIN_V: Voltage = Voltage::ZERO;
const PAD_MAX_V: Voltage = Voltage::from_volts(3.35);
const PAD_ACTIVE: Voltage = Voltage::from_volts(2.0);
const PAD_RELEASED: Voltage = Voltage::from_volts(0.6);

pub(crate) fn pad_pressed(voltage: Voltage) -> bool {
    voltage > PAD_ACTIVE && voltage <= PAD_MAX_V
}

const MAX_RIDE_DUTY: f32 = 0.95;
const MAX_MOTOR_TEMP: Temperature = Temperature::from_degrees_celsius(85.0);
const MAX_FET_TEMP: Temperature = Temperature::from_degrees_celsius(75.0);
const MIN_TRACTION_ACCEL_G2: f32 = 0.25;
const MAX_TRACTION_ACCEL_G2: f32 = 64.0;

const MAX_RATE_RAD_S: f32 = 12.0;
const MAX_IQ_AMPS: f32 = 150.0;

#[derive(Clone, Copy)]
enum PadChannel {
    Released,
    Indeterminate,
    Active,
}

fn parse_pad_channel(adc: Option<AdcVoltage>) -> Option<PadChannel> {
    let voltage = adc?.voltage();
    if !(PAD_MIN_V..=PAD_MAX_V).contains(&voltage) {
        return None;
    }
    if pad_pressed(voltage) {
        Some(PadChannel::Active)
    } else if voltage <= PAD_RELEASED {
        Some(PadChannel::Released)
    } else {
        Some(PadChannel::Indeterminate)
    }
}

fn pads([left, right]: [Option<AdcVoltage>; 2]) -> Pads {
    match (parse_pad_channel(left), parse_pad_channel(right)) {
        (Some(PadChannel::Active), Some(PadChannel::Active)) => Pads::Both,
        (Some(PadChannel::Released), Some(PadChannel::Released)) => Pads::Released,
        (Some(PadChannel::Active), Some(PadChannel::Released | PadChannel::Indeterminate))
        | (Some(PadChannel::Released | PadChannel::Indeterminate), Some(PadChannel::Active)) => {
            Pads::One
        }
        (
            Some(PadChannel::Indeterminate),
            Some(PadChannel::Released | PadChannel::Indeterminate),
        )
        | (Some(PadChannel::Released), Some(PadChannel::Indeterminate)) => Pads::Indeterminate,
        (None, _) | (_, None) => Pads::Invalid,
    }
}

fn cap_current(measured: Current, ceiling: Current) -> Current {
    if measured.is_finite() {
        measured.min(ceiling)
    } else {
        Current::ZERO
    }
}

fn cap_temp(measured: Temperature, ceiling: Temperature) -> Temperature {
    if measured.is_finite() {
        measured.min(ceiling)
    } else {
        Temperature::ZERO
    }
}

fn ride_duty_limit(configured: Ratio) -> f32 {
    let value = configured.as_ratio();
    if value.is_finite() && value > 0.0 {
        value.min(MAX_RIDE_DUTY)
    } else {
        MAX_RIDE_DUTY
    }
}

struct InertialSample {
    q: [f32; 4],
    accel_g: [f32; 3],
    gyro: [f32; 3],
    speed: Speed,
    dt: VescSeconds,
}

enum ElectricalAssessment {
    Available {
        bounds: Bounds,
        margin: Ratio,
        brake_margin: BrakeMargin,
    },
    UnloadedSafe,
    Blocked(RollingLimit),
}

struct Assessment {
    attitude: AttitudeEstimate,
    electrical: ElectricalAssessment,
}

/// Callback-local collection of firmware scalar getters, each read once.
/// Firmware exposes these values separately, so this groups the reads without
/// claiming the underlying firmware provides an atomic telemetry timestamp.
struct MotorLimitsObservation {
    drive_current: Current,
    brake_current: Current,
    motor_temp: Temperature,
    fet_temp: Temperature,
    duty: Ratio,
}

impl MotorLimitsObservation {
    #[cfg_attr(
        target_arch = "arm",
        expect(
            clippy::inline_always,
            reason = "keep scalar snapshot construction within the 640-byte IMU callback budget"
        )
    )]
    #[cfg_attr(target_arch = "arm", inline(always))]
    fn read(telemetry: vescpkg_rs::FirmwareMotorTelemetry) -> Self {
        Self {
            drive_current: telemetry.drive_current_limit().current(),
            brake_current: telemetry.brake_current_limit().current(),
            motor_temp: telemetry.motor_temperature_limit_start().temperature(),
            fet_temp: telemetry.mosfet_temperature_limit_start().temperature(),
            duty: telemetry.duty_cycle_limit().ratio(),
        }
    }
}

impl Assessment {
    const fn blocked(attitude: AttitudeEstimate) -> Self {
        Self::blocked_for(attitude, RollingLimit::Invalid)
    }

    const fn blocked_for(attitude: AttitudeEstimate, reason: RollingLimit) -> Self {
        Self {
            attitude,
            electrical: ElectricalAssessment::Blocked(reason),
        }
    }

    const fn into_frame_fields(self) -> (Protection, Ratio, BrakeMargin) {
        match self.electrical {
            ElectricalAssessment::Available {
                bounds,
                margin,
                brake_margin,
            } => (Protection::Available(bounds), margin, brake_margin),
            ElectricalAssessment::UnloadedSafe => (
                Protection::Unloaded,
                Ratio::ZERO,
                BrakeMargin::Inhibited(RollingLimit::Unloaded),
            ),
            ElectricalAssessment::Blocked(reason) => (
                Protection::Blocked(reason),
                Ratio::ZERO,
                BrakeMargin::Inhibited(reason),
            ),
        }
    }
}

impl InertialSample {
    #[cfg_attr(target_arch = "arm", inline(always))]
    #[cfg_attr(
        target_arch = "arm",
        expect(
            clippy::inline_always,
            reason = "a separate diagnostic frame exceeds the 640-byte IMU stack budget on Cortex-M"
        )
    )]
    fn diagnostic(&self, imu: FirmwareImu, observer: &mut CentripetalAttitude) -> AttitudeEstimate {
        let _ = observer.sync(self.q, self.speed.as_meters_per_second());
        let (vertical_mps2, pitch_rate_rad_s) = vescpkg_rs::CentripetalAttitude::project_exact(
            self.q,
            self.accel_g,
            self.gyro[1],
            self.gyro[2],
        );
        AttitudeEstimate {
            pitch_rad: -imu.pitch().as_radians(),
            roll_rad: imu.roll().as_radians(),
            vertical_mps2,
            pitch_rate_rad_s,
        }
    }

    fn attitude(&self, imu: FirmwareImu, observer: &mut CentripetalAttitude) -> AttitudeEstimate {
        match observer.step(
            self.gyro,
            self.accel_g,
            self.speed.as_meters_per_second(),
            self.dt.as_seconds(),
            self.q,
        ) {
            AttitudeStep::Updated(estimate) => estimate,
            AttitudeStep::Rejected => self.diagnostic(imu, observer),
        }
    }

    fn ready(
        speed: Speed,
        n2: f32,
        attitude: AttitudeEstimate,
        settings: &super::settings::KeelSettings,
        mode: Option<super::ArmedMode>,
        motor: &MotorLimitsObservation,
        raw: RawElectrical,
    ) -> Assessment {
        let currents = match mode {
            Some(super::ArmedMode::Ride) => (settings.drive_current(), settings.brake_current()),
            Some(super::ArmedMode::Handtest) | None => (HANDTEST_CURRENT, HANDTEST_CURRENT),
        };
        let limits = Envelope::parse(RawEnvelope {
            drive: cap_current(motor.drive_current, currents.0),
            brake: cap_current(motor.brake_current, currents.1),
            min_voltage: settings.min_voltage(),
            max_voltage: settings.max_voltage(),
            max_motor_temp: cap_temp(motor.motor_temp, MAX_MOTOR_TEMP),
            max_fet_temp: cap_temp(motor.fet_temp, MAX_FET_TEMP),
            max_abs_duty: ride_duty_limit(motor.duty),
        });
        let electrical = Electrical::parse(RawElectrical {
            traction: (MIN_TRACTION_ACCEL_G2..=MAX_TRACTION_ACCEL_G2).contains(&n2),
            ..raw
        });
        let (Ok(limits), Ok(electrical)) = (limits, electrical) else {
            return Assessment::blocked(attitude);
        };
        let electrical = if n2 < MIN_TRACTION_ACCEL_G2 && limits.unloaded_safe(electrical) {
            ElectricalAssessment::UnloadedSafe
        } else {
            match Supply::parse(RawSupply {
                discharge: settings.discharge_current(),
                charge: settings.charge_current(),
                resistance: settings.resistance(),
            }) {
                Ok(supply) => {
                    let assessment = if mode == Some(super::ArmedMode::Ride) {
                        limits.assess_rolling_for_ride(electrical, supply, speed, settings.board())
                    } else {
                        limits.assess_rolling_with_brake_margin(
                            electrical,
                            supply,
                            speed,
                            settings.board(),
                        )
                    };
                    match assessment {
                        Ok((bounds, margin, brake_margin)) => ElectricalAssessment::Available {
                            bounds,
                            margin,
                            brake_margin,
                        },
                        Err(reason) => ElectricalAssessment::Blocked(reason),
                    }
                }
                Err(_) => ElectricalAssessment::Blocked(RollingLimit::Supply),
            }
        };
        Assessment {
            attitude,
            electrical,
        }
    }
}

impl Reading {
    /// Cause limiting terrain assistance, when assistance is below full.
    pub(super) fn assistance_limit(&self) -> Option<RollingLimit> {
        if self.margin == Ratio::FULL {
            None
        } else {
            Some(match self.brake_margin {
                BrakeMargin::Full => RollingLimit::Duty,
                BrakeMargin::Inhibited(reason) => reason,
            })
        }
    }

    pub(super) fn bus_voltage(&self) -> Voltage {
        self.volts
    }
    pub(super) fn wheel_speed(&self) -> Speed {
        self.frame.sample.speed
    }
    pub(super) fn duty_ratio(&self) -> SignedRatio {
        self.duty
    }
    pub(super) fn motor_temp(&self) -> Temperature {
        self.motor_temp
    }
    pub(super) fn fet_temp(&self) -> Temperature {
        self.fet_temp
    }
    pub(super) fn phase_current(&self) -> Current {
        self.frame.sample.iq
    }
    fn capture(
        fw: Firmware,
        imu: &ImuReadSample,
        acquired: super::SystemInstant,
        footpad_pins: Option<&(vescpkg_rs::OwnedAnalogPin, vescpkg_rs::OwnedAnalogPin)>,
    ) -> CapturedReading {
        let imu_state = fw.imu();
        let readiness = imu_state.readiness();
        let telemetry = fw.telemetry();
        let limits = MotorLimitsObservation::read(telemetry);
        let firmware_fault = telemetry.firmware_fault();
        let erpm = telemetry.electrical_speed().rpm();
        let speed = telemetry.vehicle_speed().speed();
        let iq = telemetry.directional_motor_current().current();
        let volts = telemetry.input_voltage().voltage();
        let motor_temp = telemetry.motor_temperature().temperature();
        let fet_temp = telemetry.mosfet_temperature().temperature();
        let duty = telemetry.duty_cycle().ratio();
        let dc_calibration_ready = fw.motor().dc_calibration_done();
        let output_disabled = fw.inputs().output_disabled().unwrap_or(false);
        let adc_typed = if let Some((left, right)) = footpad_pins {
            [left.read(), right.read()]
        } else {
            [None, None]
        };
        let adc = adc_typed.map(|voltage| voltage.map_or(Voltage::ZERO, AdcVoltage::voltage));
        let q = imu_state.orientation().quaternion();
        let q = [
            q.w().as_f32(),
            q.x().as_f32(),
            q.y().as_f32(),
            q.z().as_f32(),
        ];
        let acc = imu.acceleration();
        let accel_g = [acc.x().as_g(), acc.y().as_g(), acc.z().as_g()];
        let gyro = imu.angular_rate();
        let gyro = [
            gyro.roll().as_radians_per_second(),
            gyro.pitch().as_radians_per_second(),
            gyro.yaw().as_radians_per_second(),
        ];
        let dt = imu.period();
        let inertial = InertialSample {
            q,
            accel_g,
            gyro,
            speed,
            dt,
        };
        CapturedReading {
            acquired,
            inertial,
            readiness,
            limits,
            firmware_fault,
            erpm,
            iq,
            volts,
            motor_temp,
            fet_temp,
            duty,
            pads: pads(adc_typed),
            adc,
            dc_calibration_ready,
            output_disabled,
        }
    }
}

pub(crate) struct CapturedReading {
    acquired: vescpkg_rs::SystemInstant,
    inertial: InertialSample,
    readiness: ImuReadiness,
    limits: MotorLimitsObservation,
    firmware_fault: vescpkg_rs::FirmwareFault,
    erpm: Rpm,
    iq: Current,
    volts: Voltage,
    motor_temp: Temperature,
    fet_temp: Temperature,
    duty: SignedRatio,
    pads: Pads,
    adc: [Voltage; 2],
    dc_calibration_ready: bool,
    output_disabled: bool,
}

impl CapturedReading {
    fn assess(
        &self,
        settings: &super::settings::KeelSettings,
        mode: Option<super::ArmedMode>,
        generation: u32,
        observer: &mut CentripetalAttitude,
    ) -> Reading {
        let (attitude, ready) = match self.readiness {
            ImuReadiness::Initializing(imu) => (self.inertial.diagnostic(imu, observer), false),
            ImuReadiness::Ready(imu) => (self.inertial.attitude(imu.as_imu(), observer), true),
        };
        let [ax, ay, az] = self.inertial.accel_g;
        let accel_g2 = ax * ax + ay * ay + az * az;
        let firmware_reason = if !ready {
            Some(RollingLimit::ImuInitializing)
        } else if self.firmware_fault.active_and_wire_code().0 {
            Some(RollingLimit::Firmware)
        } else if self.output_disabled {
            Some(RollingLimit::OutputDisabled)
        } else if !self.dc_calibration_ready {
            Some(RollingLimit::Calibration)
        } else {
            None
        };
        let raw = RawElectrical {
            volts: self.volts,
            motor_temp: self.motor_temp,
            fet_temp: self.fet_temp,
            duty: self.duty.as_ratio(),
            traction: false,
            firmware_fault: false,
        };
        let assessment = if let Some(reason) = firmware_reason {
            Assessment::blocked_for(attitude, reason)
        } else {
            InertialSample::ready(
                self.inertial.speed,
                accel_g2,
                attitude,
                settings,
                mode,
                &self.limits,
                raw,
            )
        };
        let attitude = assessment.attitude;
        let (protection, margin, brake_margin) = assessment.into_frame_fields();
        let sample = Observation {
            pitch: Angle::from_radians(attitude.pitch_rad),
            rate: AngularVelocity::from_radians_per_second(attitude.pitch_rate_rad_s),
            speed: self.inertial.speed,
            // VESC applies motor inversion to current commands. Raw FOC Iq omits it.
            iq: self.iq,
            dt: self.inertial.dt,
        };
        Reading {
            frame: Frame {
                sample,
                vertical: Acceleration::from_meters_per_second_squared(attitude.vertical_mps2),
                roll: Angle::from_radians(attitude.roll_rad),
                acquired: self.acquired,
                pads: self.pads,
                protection,
            },
            adc: self.adc,
            volts: self.volts,
            erpm: self.erpm,
            margin,
            brake_margin,
            duty: self.duty,
            motor_temp: self.motor_temp,
            fet_temp: self.fet_temp,
            drive_current_limit: self.limits.drive_current,
            firmware_fault: self.firmware_fault,
            config_generation: generation,
        }
    }
}

impl Reading {
    fn validate(&self, contact: super::Motion) -> Result<(), Stop> {
        let frame = self.frame;
        let sample = frame.sample;
        if matches!(frame.pads, Pads::Invalid) {
            return Err(Stop::Contact);
        }
        let rate = sample.rate.as_radians_per_second();
        let iq = sample.iq.as_amps();
        if !sample.pitch.as_radians().is_finite()
            || !frame.vertical.as_meters_per_second_squared().is_finite()
            || !rate.is_finite()
            || rate.abs() > MAX_RATE_RAD_S
            || !frame.roll.as_radians().is_finite()
            || !iq.is_finite()
            || iq.abs() > MAX_IQ_AMPS
            || !IMU_PERIOD.contains(&sample.dt)
        {
            return Err(Stop::Sensor);
        }
        match (frame.protection, contact) {
            (Protection::Available(_), _) | (Protection::Unloaded, super::Motion::Driving) => {
                Ok(())
            }
            (Protection::Unloaded, super::Motion::Idle) => Err(Stop::Limit(RollingLimit::Unloaded)),
            (Protection::Blocked(reason), _) => Err(Stop::Limit(reason)),
        }
    }

    pub(super) fn reject(&self, contact: super::Motion) -> Option<Stop> {
        self.validate(contact).err()
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn watchdog_trip(
    ctrl: &crate::channels::ImuControlView,
    last_acquired: Option<super::SystemInstant>,
    now: super::SystemInstant,
) -> Option<keel_protocol::TimingStopCause> {
    let (limit, command) = match ctrl.effective_control_kind() {
        1 => {
            if ctrl.effective_idle_stage() == crate::control::IdleStage::Waiting.code()
                && last_acquired.is_none()
            {
                return None;
            }
            (vescpkg_rs::TickDuration::from_ticks(30), None)
        }
        2 => (
            vescpkg_rs::TickDuration::from_ticks(100),
            Some(super::SystemInstant::from_ticks(ctrl.command_time)),
        ),
        3 => (
            vescpkg_rs::TickDuration::from_ticks(30),
            Some(super::SystemInstant::from_ticks(ctrl.brake_refreshed)),
        ),
        _ => return None,
    };
    if last_acquired.is_none_or(|last| now.wrapping_duration_since(last) > limit) {
        Some(keel_protocol::TimingStopCause::Acquisition)
    } else if command.is_some_and(|cmd| now.wrapping_duration_since(cmd) > limit) {
        Some(keel_protocol::TimingStopCause::Command)
    } else {
        None
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn publish_reading(
    shared: &KeelShared,
    perm: &mut vescpkg_rs::WriterPerm<crate::channels::ImuReadingTag>,
    seq: u32,
    reading: &Reading,
) {
    let env = crate::channels::ReadingEnvelope::from_reading(seq, reading);
    shared.latest_reading.write_ref(perm, &env);
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn push_trace_event(
    queue: &vescpkg_rs::SpscQueue<
        crate::channels::TraceEvent,
        { crate::channels::TRACE_QUEUE_CAPACITY },
        crate::channels::TraceProdTag,
        crate::channels::TraceConsTag,
    >,
    tx: &mut vescpkg_rs::ProducerPerm<crate::channels::TraceProdTag>,
    reading: &Reading,
    previous: Option<(super::SystemInstant, Current)>,
    target: crate::trace::TraceTarget,
    recording: bool,
    trip: Option<(Stop, keel_protocol::TimingStopCause)>,
) {
    let mut row = [0; crate::trace::ROW_BYTES];
    if recording {
        crate::trace::encode_row(&mut row, reading, previous, target);
    }
    let (stop_kind, stop_limit) = crate::channels::encode_stop(trip.map(|(stop, _)| stop));
    let cause = trip.map_or(0, |(_, cause)| crate::channels::encode_timing_cause(cause));
    let event = crate::channels::TraceEvent {
        row,
        acquired_ticks: reading.frame.acquired.as_ticks(),
        config_generation: reading.config_generation,
        rundown_target: target.rundown_code(),
        recording,
        stop_kind,
        stop_limit,
        cause,
    };
    let _ = queue.push(tx, event);
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn refresh_control_view(sample_state: &mut Sample, shared: &KeelShared) {
    if shared
        .imu_control_view
        .try_read_into(&mut sample_state.ctrl_cache)
    {
        sample_state
            .ctrl_cache
            .copy_effective_settings(&mut sample_state.settings_cache);
    }
    let generation = sample_state.ctrl_cache.effective_generation();
    if let Some(tripped_gen) = sample_state.tripped_generation
        && tripped_gen != generation
    {
        sample_state.tripped_generation = None;
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn acquire_footpad_adcs(
    footpad_pins: &mut Option<(vescpkg_rs::OwnedAnalogPin, vescpkg_rs::OwnedAnalogPin)>,
    gpio: vescpkg_rs::Gpio,
) {
    let Ok(left) = gpio.into_analog(AnalogPin::ADC1) else {
        return;
    };
    let Ok(right) = gpio.into_analog(AnalogPin::ADC2) else {
        return;
    };
    *footpad_pins = Some((left, right));
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn capture_into(
    sample_state: &mut Sample,
    fw: Firmware,
    sample: &ImuReadSample,
    acquired: super::SystemInstant,
) {
    sample_state.captured_cache = Some(Reading::capture(
        fw,
        sample,
        acquired,
        sample_state.adcs.as_ref(),
    ));
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn assess_into(sample_state: &mut Sample) {
    let Some(captured) = sample_state.captured_cache.as_ref() else {
        return;
    };
    let mode = sample_state.ctrl_cache.effective_mode();
    let generation = sample_state.ctrl_cache.effective_generation();
    sample_state.reading_cache = Some(captured.assess(
        &sample_state.settings_cache,
        mode,
        generation,
        &mut sample_state.attitude,
    ));
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn publish_trip_if_needed(
    sample_state: &mut Sample,
    shared: &KeelShared,
    fw: Firmware,
    now: super::SystemInstant,
) -> Option<(Stop, keel_protocol::TimingStopCause)> {
    let reading = sample_state.reading_cache.as_ref()?;
    let generation = sample_state.ctrl_cache.effective_generation();
    let mut trip: Option<(Stop, keel_protocol::TimingStopCause)> = None;
    if sample_state.tripped_generation.is_none()
        && let Some(cause) =
            watchdog_trip(&sample_state.ctrl_cache, sample_state.last_acquired, now)
    {
        trip = Some((Stop::Timing, cause));
    }

    if let Some(last) = sample_state.last_acquired {
        sample_state.timing.acquire(last, &reading.frame);
    }
    sample_state.last_acquired = Some(reading.frame.acquired);

    sample_state.seq = sample_state.seq.wrapping_add(1);
    publish_reading(
        shared,
        &mut sample_state.reading_tx,
        sample_state.seq,
        reading,
    );

    if trip.is_none() && sample_state.tripped_generation.is_none() {
        let control_kind = sample_state.ctrl_cache.effective_control_kind();
        let brake = sample_state.ctrl_cache.brake_rundown();
        let rejection = match control_kind {
            1 => reading.reject(super::Motion::Idle),
            2 => reading.reject(super::Motion::Driving),
            3 => reading.reject(super::Motion::Idle).or_else(|| {
                brake.and_then(|rundown| {
                    rundown
                        .authorize(reading, &sample_state.settings_cache, now)
                        .err()
                })
            }),
            _ => None,
        };
        if let Some(reason) = rejection {
            trip = Some((reason, keel_protocol::TimingStopCause::None));
        }
    }

    if let Some((reason, cause)) = trip {
        if sample_state.ctrl_cache.has_live_output() {
            fw.motor().release_motor();
        }
        sample_state.tripped_generation = Some(generation);
        sample_state.trip_seq = sample_state.trip_seq.wrapping_add(1);
        let (stop_kind, stop_limit) = crate::channels::encode_stop(Some(reason));
        let trip_event = crate::channels::ImuTrip {
            seq: sample_state.trip_seq,
            config_generation: generation,
            stop_kind,
            stop_limit,
            cause: crate::channels::encode_timing_cause(cause),
        };
        shared
            .imu_trip
            .write_ref(&mut sample_state.trip_tx, &trip_event);
    }
    trip
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn record_trace_if_needed(
    sample_state: &mut Sample,
    shared: &KeelShared,
    trip: Option<(Stop, keel_protocol::TimingStopCause)>,
) {
    let recording = !sample_state.ctrl_cache.effective_trace_frozen();
    if !(recording || trip.is_some()) {
        return;
    }
    let Some(reading) = sample_state.reading_cache.as_ref() else {
        return;
    };
    let snapshot = sample_state.ctrl_cache.command_snapshot();
    let previous = snapshot.map(|cmd| (cmd.time, cmd.issued));
    let target = snapshot.map_or(crate::trace::TraceTarget::Absent, |cmd| cmd.pitch_target);
    push_trace_event(
        &shared.trace_events,
        &mut sample_state.trace_tx,
        reading,
        previous,
        target,
        recording,
        trip,
    );
}

impl ImuReadHandler<KeelShared> for Sample {
    fn read(
        &mut self,
        shared: &KeelShared,
        sample: ImuReadSample,
        fw: &Firmware,
        _lock: &mut NoSlowIo,
    ) {
        let start = fw.clock().high_res_now();
        let acquired = fw.clock().now();
        refresh_control_view(self, shared);
        if self.adcs.is_none() {
            acquire_footpad_adcs(&mut self.adcs, fw.gpio());
        }
        capture_into(self, *fw, &sample, acquired);
        assess_into(self);
        let now = fw.clock().now();
        let trip = publish_trip_if_needed(self, shared, *fw, now);
        record_trace_if_needed(self, shared, trip);

        self.timing
            .record_callback(fw.clock().high_res_elapsed_since(start));
        shared
            .imu_timing
            .write_ref(&mut self.timing_tx, &self.timing);

        if let Some(sem) = &shared.imu_signal {
            sem.signal();
        }
    }
}

#[cfg(test)]
mod tests;
