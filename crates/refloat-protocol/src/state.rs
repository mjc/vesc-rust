//! Refloat runtime, compatibility, stop-condition, alert, BMS, haptic, and
//! footpad state types (`lukash/refloat` `src/state.{h,c}`, `src/footpad_sensor.h`,
//! `src/alert_tracker.h`, `src/bms.h`, `src/haptic_feedback.h`, and `src/main.c`).

use bitflags::bitflags;

use crate::DecodeError;

vesc_protocol::wire_enum! {
    /// Refloat 4-bit compatibility state (`state_compat` in `src/state.c`, values `0..=15`).
    ///
    /// Carried in the low nibble of the `flags` byte of `COMMAND_LCM_POLL` (`24`)
    /// and legacy compact telemetry packets (`COMMAND_GET_ALLDATA = 10`).
    pub enum RefloatState {
        /// `0`: `STARTUP` — booting or initializing (neither riding nor shutdown-eligible).
        Startup = 0,
        /// `1`: `RUNNING` — balancing normally.
        Running = 1,
        /// `2`: `RUNNING_TILTBACK` — running with pushback/tiltback active.
        RunningTiltback = 2,
        /// `3`: `RUNNING_WHEELSLIP` — running with wheelslip detected.
        RunningWheelslip = 3,
        /// `4`: `RUNNING_UPSIDEDOWN` — darkride (inverted headlight direction).
        RunningUpsideDown = 4,
        /// `5`: `RUNNING_FLYWHEEL` — running in flywheel mode.
        RunningFlywheel = 5,
        /// `6`: `FAULT_ANGLE_PITCH` — stopped due to pitch angle.
        FaultAnglePitch = 6,
        /// `7`: `FAULT_ANGLE_ROLL` — stopped due to roll angle.
        FaultAngleRoll = 7,
        /// `8`: `FAULT_SWITCH_HALF` — stopped due to half footpad release.
        FaultSwitchHalf = 8,
        /// `9`: `FAULT_SWITCH_FULL` — stopped due to full footpad release.
        FaultSwitchFull = 9,
        /// `10`: `FAULT_DUTY` — legacy Float duty stop state.
        FaultDuty = 10,
        /// `11`: `FAULT_STARTUP` — ready / idle (`STOP_NONE` or `STOP_IMU_TIMEOUT`).
        FaultStartup = 11,
        /// `12`: `FAULT_REVERSE` — stopped due to reverse stop.
        FaultReverse = 12,
        /// `13`: `FAULT_QUICKSTOP` — stopped via quickstop.
        FaultQuickstop = 13,
        /// `14`: `CHARGING` — actively charging (excluded from guarded shutdown).
        Charging = 14,
        /// `15`: `DISABLED` — balance package disabled.
        Disabled = 15,
    }
}

impl RefloatState {
    /// Decode a 4-bit Refloat compatibility state (`0..=15`), returning `None` if `raw > 15`.
    #[inline]
    #[must_use]
    pub const fn from_nibble(raw: u8) -> Option<Self> {
        Self::from_wire_id(raw)
    }

    /// Return the raw 4-bit wire value (`0..=15`).
    #[inline]
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        self.id()
    }

    /// Return `true` when this state represents active riding (`1..=5`).
    #[inline]
    #[must_use]
    pub const fn is_riding(self) -> bool {
        match self {
            Self::Running
            | Self::RunningTiltback
            | Self::RunningWheelslip
            | Self::RunningUpsideDown
            | Self::RunningFlywheel => true,
            Self::Startup
            | Self::FaultAnglePitch
            | Self::FaultAngleRoll
            | Self::FaultSwitchHalf
            | Self::FaultSwitchFull
            | Self::FaultDuty
            | Self::FaultStartup
            | Self::FaultReverse
            | Self::FaultQuickstop
            | Self::Charging
            | Self::Disabled => false,
        }
    }

    /// Return `true` when headlights should be inverted (darkride).
    #[inline]
    #[must_use]
    pub const fn is_darkride(self) -> bool {
        self.id() == Self::RunningUpsideDown.id()
    }

    /// Return `true` when this state is a safe parked/stopped state eligible
    /// for guarded LCM button-hold shutdown (`6..=13 | 15`, excluding `Startup`,
    /// riding states `1..=5`, and `Charging`).
    #[inline]
    #[must_use]
    pub const fn allows_shutdown(self) -> bool {
        match self {
            Self::FaultAnglePitch
            | Self::FaultAngleRoll
            | Self::FaultSwitchHalf
            | Self::FaultSwitchFull
            | Self::FaultDuty
            | Self::FaultStartup
            | Self::FaultReverse
            | Self::FaultQuickstop
            | Self::Disabled => true,
            Self::Startup
            | Self::Running
            | Self::RunningTiltback
            | Self::RunningWheelslip
            | Self::RunningUpsideDown
            | Self::RunningFlywheel
            | Self::Charging => false,
        }
    }
}

vesc_protocol::wire_enum! {
    /// Two-bit footpad sensor contact state (`FootpadSensorState` in `src/footpad_sensor.h`).
    #[derive(Default)]
    pub enum FootpadState {
        /// Neither footpad sensor pressed (`0b00`).
        #[default]
        None = 0,
        /// Left footpad sensor pressed (`0b01`).
        Left = 1,
        /// Right footpad sensor pressed (`0b10`).
        Right = 2,
        /// Both footpad sensors pressed (`0b11`).
        Both = 3,
    }
}

impl FootpadState {
    /// Classify footpad contact from left (`ADC1`) and right (`ADC2`) voltages.
    ///
    /// Fails closed to [`Self::Both`] when either reading is missing,
    /// non-finite, or negative, or when `threshold_volts` is non-finite or
    /// negative. A sensor counts as pressed when its voltage is `>= threshold_volts`.
    #[inline]
    #[must_use]
    pub fn from_adc(
        adc1_volts: Option<f32>,
        adc2_volts: Option<f32>,
        threshold_volts: f32,
    ) -> Self {
        let (Some(left), Some(right)) = (adc1_volts, adc2_volts) else {
            return Self::Both;
        };
        if !left.is_finite()
            || !right.is_finite()
            || !threshold_volts.is_finite()
            || left < 0.0
            || right < 0.0
            || threshold_volts < 0.0
        {
            return Self::Both;
        }
        match (left >= threshold_volts, right >= threshold_volts) {
            (false, false) => Self::None,
            (true, false) => Self::Left,
            (false, true) => Self::Right,
            (true, true) => Self::Both,
        }
    }

    /// Return `true` when neither footpad sensor is engaged.
    #[inline]
    #[must_use]
    pub const fn is_clear(self) -> bool {
        match self {
            Self::None => true,
            Self::Left | Self::Right | Self::Both => false,
        }
    }

    /// Convert to legacy Float switch compatibility code (`0 = off`, `1 = half`, `2 = both`).
    #[inline]
    #[must_use]
    pub const fn to_switch_compat(self) -> u8 {
        match self {
            Self::None => 0,
            Self::Left | Self::Right => 1,
            Self::Both => 2,
        }
    }
}

vesc_protocol::wire_enum! {
    /// Primary Refloat state machine phase (`RunState` in `src/state.h`).
    pub enum RunState {
        /// Package disabled (`STATE_DISABLED = 0`).
        Disabled = 0,
        /// Booting / waiting for IMU (`STATE_STARTUP = 1`).
        Startup = 1,
        /// Armed and ready to engage (`STATE_READY = 2`).
        Ready = 2,
        /// Actively balancing (`STATE_RUNNING = 3`).
        Running = 3,
    }
}

vesc_protocol::wire_enum! {
    /// Refloat operating mode (`Mode` in `src/state.h`).
    #[derive(Default)]
    pub enum Mode {
        /// Normal riding (`MODE_NORMAL = 0`).
        #[default]
        Normal = 0,
        /// Limited-current bench handtest (`MODE_HANDTEST = 1`).
        Handtest = 1,
        /// Stationary flywheel balance mode (`MODE_FLYWHEEL = 2`).
        Flywheel = 2,
    }
}

vesc_protocol::wire_enum! {
    /// Last stop condition reported by Refloat (`StopCondition` in `src/state.h`).
    #[derive(Default)]
    pub enum StopCondition {
        /// No stop condition (`STOP_NONE = 0`).
        #[default]
        None = 0,
        /// Pitch angle limit exceeded (`STOP_PITCH = 1`).
        Pitch = 1,
        /// Roll angle limit exceeded (`STOP_ROLL = 2`).
        Roll = 2,
        /// Half footpad switch release (`STOP_SWITCH_HALF = 3`).
        SwitchHalf = 3,
        /// Full footpad switch release (`STOP_SWITCH_FULL = 4`).
        SwitchFull = 4,
        /// Reverse stop triggered (`STOP_REVERSE_STOP = 5`).
        ReverseStop = 5,
        /// Quickstop triggered (`STOP_QUICKSTOP = 6`).
        Quickstop = 6,
        /// IMU sample timeout (`STOP_IMU_TIMEOUT = 7`).
        ImuTimeout = 7,
    }
}

vesc_protocol::wire_enum! {
    /// Setpoint adjustment / pushback reason (`SetpointAdjustmentType` in `src/state.h`).
    #[derive(Default)]
    pub enum SetpointAdjustmentType {
        /// No adjustment (`SAT_NONE = 0`).
        #[default]
        None = 0,
        /// Startup nose leveling (`SAT_CENTERING = 1`).
        Centering = 1,
        /// Reverse stop tilt (`SAT_REVERSESTOP = 2`).
        ReverseStop = 2,
        /// Speed pushback (`SAT_PB_SPEED = 5`).
        PushbackSpeed = 5,
        /// Duty cycle pushback (`SAT_PB_DUTY = 6`).
        PushbackDuty = 6,
        /// Error pushback (`SAT_PB_ERROR = 7`).
        PushbackError = 7,
        /// High-voltage pushback (`SAT_PB_HIGH_VOLTAGE = 10`).
        PushbackHighVoltage = 10,
        /// Low-voltage pushback (`SAT_PB_LOW_VOLTAGE = 11`).
        PushbackLowVoltage = 11,
        /// Over-temperature pushback (`SAT_PB_TEMPERATURE = 12`).
        PushbackTemperature = 12,
    }
}

impl SetpointAdjustmentType {
    /// Return `true` when any pushback condition owns the setpoint.
    #[inline]
    #[must_use]
    pub const fn is_pushback(self) -> bool {
        match self {
            Self::PushbackSpeed
            | Self::PushbackDuty
            | Self::PushbackError
            | Self::PushbackHighVoltage
            | Self::PushbackLowVoltage
            | Self::PushbackTemperature => true,
            Self::None | Self::Centering | Self::ReverseStop => false,
        }
    }

    /// Convert to legacy Float `sat_compat` code (`src/state.c`).
    #[inline]
    #[must_use]
    pub const fn to_compat(self) -> u8 {
        match self {
            Self::Centering => 0,
            Self::ReverseStop => 1,
            Self::None => 2,
            Self::PushbackDuty => 3,
            Self::PushbackHighVoltage => 4,
            Self::PushbackLowVoltage => 5,
            Self::PushbackTemperature => 6,
            Self::PushbackSpeed => 7,
            Self::PushbackError => 8,
        }
    }
}

vesc_protocol::wire_enum! {
    /// Active beeper alert reason (`BeepReason` in `src/main.c`).
    #[derive(Default)]
    pub enum BeepReason {
        /// No beep (`BEEP_NONE = 0`).
        #[default]
        None = 0,
        /// Pack low voltage (`BEEP_LV = 1`).
        LowVoltage = 1,
        /// Pack high voltage (`BEEP_HV = 2`).
        HighVoltage = 2,
        /// MOSFET over-temperature (`BEEP_TEMPFET = 3`).
        TempFet = 3,
        /// Motor over-temperature (`BEEP_TEMPMOT = 4`).
        TempMotor = 4,
        /// Over-current (`BEEP_CURRENT = 5`).
        Current = 5,
        /// Duty cycle limit (`BEEP_DUTY = 6`).
        Duty = 6,
        /// Footpad sensor warning (`BEEP_SENSORS = 7`).
        Sensors = 7,
        /// Low battery (`BEEP_LOWBATT = 8`).
        LowBattery = 8,
        /// Board idle timeout (`BEEP_IDLE = 9`).
        Idle = 9,
        /// Generic error (`BEEP_ERROR = 10`).
        Error = 10,
        /// Speed pushback (`BEEP_SPEED = 11`).
        Speed = 11,
        /// BMS cell under-temperature (`BEEP_TEMP_CELL_UNDER = 12`).
        TempCellUnder = 12,
        /// BMS cell over-temperature (`BEEP_TEMP_CELL_OVER = 13`).
        TempCellOver = 13,
        /// BMS cell low voltage (`BEEP_CELL_LV = 14`).
        CellLowVoltage = 14,
        /// BMS cell high voltage (`BEEP_CELL_HV = 15`).
        CellHighVoltage = 15,
        /// BMS cell imbalance (`BEEP_CELL_BALANCE = 16`).
        CellBalance = 16,
        /// BMS connection lost (`BEEP_BMS_CONNECTION = 17`).
        BmsConnection = 17,
        /// BMS over-temperature (`BEEP_BMS_TEMP_OVER = 18`).
        BmsTempOver = 18,
        /// VESC firmware fault (`BEEP_FW_FAULT = 19`).
        FirmwareFault = 19,
    }
}

vesc_protocol::wire_enum! {
    /// Alert severity category (`AlertType` in `src/alert_tracker.h`).
    pub enum AlertType {
        /// Persistent fatal fault (`ATYPE_FATAL = 1`).
        Fatal = 1,
        /// Recoverable error (`ATYPE_ERROR = 2`).
        Error = 2,
        /// Advisory warning (`ATYPE_WARNING = 3`).
        Warning = 3,
    }
}

vesc_protocol::wire_enum! {
    /// Alert identifier (`AlertId` in `src/alert_tracker.h`).
    pub enum AlertId {
        /// No alert (`ALERT_NONE = 0`).
        None = 0,
        /// Motor controller firmware fault (`ALERT_FW_FAULT = 1`).
        FirmwareFault = 1,
        /// IMU loop timeout (`ALERT_IMU_TIMEOUT = 2`).
        ImuTimeout = 2,
    }
}

vesc_protocol::wire_enum! {
    /// BMS fault code (`BMSFaultCode` in `src/bms.h`).
    pub enum BmsFaultCode {
        /// No BMS fault (`BMSF_NONE = 0`).
        None = 0,
        /// BMS communication timeout (`BMSF_CONNECTION = 1`).
        Connection = 1,
        /// BMS board over-temperature (`BMSF_OVER_TEMP = 2`).
        OverTemp = 2,
        /// Cell over-voltage (`BMSF_CELL_OVER_VOLTAGE = 3`).
        CellOverVoltage = 3,
        /// Cell under-voltage (`BMSF_CELL_UNDER_VOLTAGE = 4`).
        CellUnderVoltage = 4,
        /// Cell over-temperature (`BMSF_CELL_OVER_TEMP = 5`).
        CellOverTemp = 5,
        /// Cell under-temperature (`BMSF_CELL_UNDER_TEMP = 6`).
        CellUnderTemp = 6,
        /// Cell voltage imbalance (`BMSF_CELL_BALANCE = 7`).
        CellBalance = 7,
    }
}

vesc_protocol::wire_enum! {
    /// Haptic buzz feedback pattern (`HapticFeedbackType` in `src/haptic_feedback.h`).
    pub enum HapticFeedbackType {
        /// No haptic buzz (`HAPTIC_FEEDBACK_NONE = 0`).
        None = 0,
        /// Duty/speed warning buzz (`HAPTIC_FEEDBACK_DUTY_SPEED = 1`).
        DutySpeed = 1,
        /// Continuous high-duty buzz (`HAPTIC_FEEDBACK_DUTY_CONTINUOUS = 2`).
        DutyContinuous = 2,
        /// Temperature error buzz (`HAPTIC_FEEDBACK_ERROR_TEMPERATURE = 3`).
        ErrorTemperature = 3,
        /// Voltage error buzz (`HAPTIC_FEEDBACK_ERROR_VOLTAGE = 4`).
        ErrorVoltage = 4,
        /// Fatal error buzz (`HAPTIC_FEEDBACK_ERROR_FATAL = 5`).
        ErrorFatal = 5,
    }
}

bitflags! {
    /// Boolean status bits inside Refloat's packed 32-bit `encode_state_flags` word.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct StateStatusBits: u32 {
        /// Wheelslip detected (`bit 16`).
        const WHEELSLIP = 1 << 16;
        /// Upside-down darkride active (`bit 17`).
        const DARKRIDE = 1 << 17;
        /// Persistent fatal error active in `AlertTracker` (`bit 20`).
        const FATAL_ERROR = 1 << 20;
        /// Charger active (`bit 21`).
        const CHARGING = 1 << 21;
    }
}

/// Packed 32-bit Refloat realtime state flags (`encode_state_flags` in `src/main.c`).
///
/// Bit layout (MSB to LSB):
/// - `31..=28`: [`Mode`] (`mode << 28`)
/// - `27..=24`: [`RunState`] (`state << 24`)
/// - `23..=22`: [`FootpadState`] (`footpad << 22`)
/// - `21 | 20 | 17 | 16`: [`StateStatusBits`] (`charging`, `fatal_error`, `darkride`, `wheelslip`)
/// - `15..=12`: [`SetpointAdjustmentType`] (`sat << 12`)
/// - `11..=8`: [`StopCondition`] (`stop_condition << 8`)
/// - `7..=0`: [`BeepReason`] (`beep_reason`)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StateFlags {
    /// Operating mode (`Normal`, `Handtest`, `Flywheel`).
    pub mode: Mode,
    /// Primary run state (`Disabled`, `Startup`, `Ready`, `Running`).
    pub run_state: RunState,
    /// Footpad sensor contact state.
    pub footpad: FootpadState,
    /// Boolean status flags (`CHARGING`, `FATAL_ERROR`, `DARKRIDE`, `WHEELSLIP`).
    pub status: StateStatusBits,
    /// Active setpoint adjustment / pushback reason.
    pub sat: SetpointAdjustmentType,
    /// Last stop condition.
    pub stop_condition: StopCondition,
    /// Active beeper reason.
    pub beep_reason: BeepReason,
}

impl StateFlags {
    /// Encode into the big-endian 32-bit wire word produced by `encode_state_flags`.
    #[inline]
    #[must_use]
    pub const fn encode(self) -> u32 {
        let fields = u32::from_be_bytes([
            self.mode.id() << 4 | self.run_state.id(),
            self.footpad.id() << 6,
            self.sat.id() << 4 | self.stop_condition.id(),
            self.beep_reason.id(),
        ]);
        fields | self.status.intersection(StateStatusBits::all()).bits()
    }

    /// Decode a packed 32-bit `encode_state_flags` word.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError::InvalidFlags`] if any reserved bit is set or any
    /// enum subfield carries an unknown wire ID.
    #[inline]
    pub fn decode(raw: u32) -> Result<Self, DecodeError> {
        let [run, pads, adjustment, beep] = raw.to_be_bytes();
        // Include both reserved bits so from_bits rejects them.
        let status =
            StateStatusBits::from_bits(raw & (0x3f << 16)).ok_or(DecodeError::InvalidFlags)?;
        Ok(Self {
            mode: Mode::try_from(run >> 4)?,
            run_state: RunState::try_from(run & 0x0f)?,
            footpad: FootpadState::try_from(pads >> 6)?,
            status,
            sat: SetpointAdjustmentType::try_from(adjustment >> 4)?,
            stop_condition: StopCondition::try_from(adjustment & 0x0f)?,
            beep_reason: BeepReason::try_from(beep)?,
        })
    }

    /// Return `true` when the charging status bit is set.
    #[inline]
    #[must_use]
    pub const fn is_charging(self) -> bool {
        self.status.contains(StateStatusBits::CHARGING)
    }

    /// Return `true` when the persistent fatal error bit is set.
    #[inline]
    #[must_use]
    pub const fn has_fatal_error(self) -> bool {
        self.status.contains(StateStatusBits::FATAL_ERROR)
    }

    /// Return `true` when darkride is active.
    #[inline]
    #[must_use]
    pub const fn is_darkride(self) -> bool {
        self.status.contains(StateStatusBits::DARKRIDE)
    }

    /// Return `true` when wheelslip is active.
    #[inline]
    #[must_use]
    pub const fn is_wheelslip(self) -> bool {
        self.status.contains(StateStatusBits::WHEELSLIP)
    }

    /// Project onto the 4-bit [`RefloatState`] compatibility enum, matching
    /// `state_compat()` in `lukash/refloat` `src/state.c`.
    #[inline]
    #[must_use]
    pub const fn to_compat_state(self) -> RefloatState {
        if self.is_charging() {
            return RefloatState::Charging;
        }
        match self.run_state {
            RunState::Disabled => RefloatState::Disabled,
            RunState::Startup => RefloatState::Startup,
            RunState::Ready => match self.stop_condition {
                StopCondition::None | StopCondition::ImuTimeout => RefloatState::FaultStartup,
                StopCondition::Pitch => RefloatState::FaultAnglePitch,
                StopCondition::Roll => RefloatState::FaultAngleRoll,
                StopCondition::SwitchHalf => RefloatState::FaultSwitchHalf,
                StopCondition::SwitchFull => RefloatState::FaultSwitchFull,
                StopCondition::ReverseStop => RefloatState::FaultReverse,
                StopCondition::Quickstop => RefloatState::FaultQuickstop,
            },
            RunState::Running => {
                if self.sat.id() > SetpointAdjustmentType::PushbackDuty.id() {
                    RefloatState::RunningTiltback
                } else if self.is_wheelslip() {
                    RefloatState::RunningWheelslip
                } else if self.is_darkride() {
                    RefloatState::RunningUpsideDown
                } else {
                    match self.mode {
                        Mode::Flywheel => RefloatState::RunningFlywheel,
                        Mode::Normal | Mode::Handtest => RefloatState::Running,
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn refloat_state_covers_all_16_nibbles_with_canonical_classification() {
        for raw in 0u8..16 {
            let state = RefloatState::from_nibble(raw).expect("valid 4-bit state");
            assert_eq!(state.as_u8(), raw);
            assert_eq!(state.is_riding(), (1..=5).contains(&raw));
            assert_eq!(state.is_darkride(), raw == 4);
            assert_eq!(
                state.allows_shutdown(),
                (6..=13).contains(&raw) || raw == 15
            );
        }
        for raw in 16u8..=u8::MAX {
            assert_eq!(RefloatState::from_nibble(raw), None);
        }
    }

    #[test]
    fn footpad_state_round_trips_and_maps_switch_compat() {
        assert_eq!(FootpadState::from_wire_id(0), Some(FootpadState::None));
        assert!(FootpadState::None.is_clear());
        assert_eq!(FootpadState::None.to_switch_compat(), 0);
        assert_eq!(FootpadState::Left.to_switch_compat(), 1);
        assert_eq!(FootpadState::Right.to_switch_compat(), 1);
        assert_eq!(FootpadState::Both.to_switch_compat(), 2);
        assert_eq!(FootpadState::from_wire_id(4), None);
    }

    #[test]
    fn footpad_state_from_adc_applies_threshold_and_fails_closed() {
        assert_eq!(
            FootpadState::from_adc(Some(0.2), Some(0.2), 1.5),
            FootpadState::None
        );
        assert_eq!(
            FootpadState::from_adc(Some(1.5), Some(1.49), 1.5),
            FootpadState::Left
        );
        assert_eq!(
            FootpadState::from_adc(Some(1.49), Some(1.5), 1.5),
            FootpadState::Right
        );
        assert_eq!(
            FootpadState::from_adc(Some(2.1), Some(2.2), 1.5),
            FootpadState::Both
        );

        for invalid in [
            (None, Some(0.0), 1.5),
            (Some(0.0), None, 1.5),
            (Some(f32::NAN), Some(0.0), 1.5),
            (Some(0.0), Some(f32::INFINITY), 1.5),
            (Some(-0.1), Some(0.0), 1.5),
            (Some(0.0), Some(-0.1), 1.5),
            (Some(0.0), Some(0.0), f32::NAN),
            (Some(0.0), Some(0.0), -1.0),
        ] {
            assert_eq!(
                FootpadState::from_adc(invalid.0, invalid.1, invalid.2),
                FootpadState::Both
            );
        }
    }

    #[test]
    fn state_flags_round_trip_and_match_refloat_state_compat() {
        let base = StateFlags {
            mode: Mode::Normal,
            run_state: RunState::Running,
            footpad: FootpadState::Both,
            status: StateStatusBits::DARKRIDE,
            sat: SetpointAdjustmentType::PushbackDuty,
            stop_condition: StopCondition::None,
            beep_reason: BeepReason::Duty,
        };
        let encoded = base.encode();
        assert_eq!(encoded, 0x03c2_6006);
        let untrusted = StateFlags {
            status: StateStatusBits::from_bits_retain(0xffce_ffff),
            ..base
        };
        assert_eq!(
            untrusted.encode(),
            encoded,
            "status cannot overwrite adjacent fields"
        );
        for invalid in [0x3000_0000, 0x0400_0000, 0x3000, 0x0800, 20] {
            assert_eq!(StateFlags::decode(invalid), Err(DecodeError::InvalidFlags));
        }
        assert_eq!(StateFlags::decode(encoded), Ok(base));
        assert_eq!(base.to_compat_state(), RefloatState::RunningUpsideDown);

        // Tiltback priority (sat > SAT_PB_DUTY) beats wheelslip & darkride.
        let tiltback = StateFlags {
            sat: SetpointAdjustmentType::PushbackHighVoltage,
            status: StateStatusBits::DARKRIDE | StateStatusBits::WHEELSLIP,
            ..base
        };
        assert_eq!(tiltback.to_compat_state(), RefloatState::RunningTiltback);

        // Charging overrides all run states.
        let charging = StateFlags {
            status: StateStatusBits::CHARGING,
            ..base
        };
        assert_eq!(charging.to_compat_state(), RefloatState::Charging);

        // Reserved bits 18 and 19 rejected.
        assert_eq!(
            StateFlags::decode(encoded | (1 << 18)),
            Err(DecodeError::InvalidFlags)
        );
        assert_eq!(
            StateFlags::decode(encoded | (1 << 19)),
            Err(DecodeError::InvalidFlags)
        );

        // Unknown bits retained in StateStatusBits must not clobber other fields on encode.
        let polluted = StateFlags {
            status: StateStatusBits::from_bits_retain(u32::MAX),
            ..base
        };
        let polluted_word = polluted.encode();
        assert_eq!(
            polluted_word,
            StateFlags {
                status: StateStatusBits::all(),
                ..base
            }
            .encode()
        );
        assert_eq!(
            StateFlags::decode(polluted_word),
            Ok(StateFlags {
                status: StateStatusBits::all(),
                ..base
            })
        );
    }

    #[cfg(not(target_arch = "arm"))]
    proptest::proptest! {
        #[test]
        fn footpad_from_adc_matches_threshold_or_fails_closed(
            adc1 in proptest::option::of(-10.0_f32..=10.0_f32),
            adc2 in proptest::option::of(-10.0_f32..=10.0_f32),
            threshold in -2.0_f32..=5.0_f32,
        ) {
            let expected = match (adc1, adc2) {
                (Some(left), Some(right))
                    if left.is_finite()
                        && right.is_finite()
                        && threshold.is_finite()
                        && left >= 0.0
                        && right >= 0.0
                        && threshold >= 0.0 =>
                {
                    match (left >= threshold, right >= threshold) {
                        (false, false) => FootpadState::None,
                        (true, false) => FootpadState::Left,
                        (false, true) => FootpadState::Right,
                        (true, true) => FootpadState::Both,
                    }
                }
                _ => FootpadState::Both,
            };
            proptest::prop_assert_eq!(FootpadState::from_adc(adc1, adc2, threshold), expected);
        }
    }
}
