//! Standard VESC telemetry payloads, including the command byte but excluding UART framing.

use crate::comm::{COMM_GET_IMU_DATA, COMM_GET_VALUES, COMM_GET_VALUES_SETUP_SELECTIVE};
use crate::{SHORT_FRAME_OVERHEAD, parse_short_frame, seal_short_frame};
use vesc_units::{CentiampCurrent, DecivoltVoltage};

/// `COMM_GET_VALUES_SETUP_SELECTIVE` mask bit for filtered input current (`i32`, ×100 A).
pub const VALUES_SETUP_MASK_CURR_IN: u32 = 1 << 3;
/// `COMM_GET_VALUES_SETUP_SELECTIVE` mask bit for duty cycle (`i16`, ×1000).
pub const VALUES_SETUP_MASK_DUTY_NOW: u32 = 1 << 4;
/// `COMM_GET_VALUES_SETUP_SELECTIVE` mask bit for electrical RPM (`i32`, ×1).
pub const VALUES_SETUP_MASK_RPM: u32 = 1 << 5;
/// `COMM_GET_VALUES_SETUP_SELECTIVE` mask bit for input voltage (`u16`/`i16`, ×10 V).
pub const VALUES_SETUP_MASK_V_IN: u32 = 1 << 7;
/// `COMM_GET_VALUES_SETUP_SELECTIVE` mask bit for battery level (`u16`, ×1000).
pub const VALUES_SETUP_MASK_BATTERY_LEVEL: u32 = 1 << 8;
/// `COMM_GET_VALUES_SETUP_SELECTIVE` mask bit for controller fault code (`u8`).
pub const VALUES_SETUP_MASK_FAULT_CODE: u32 = 1 << 16;
/// `COMM_GET_VALUES_SETUP_SELECTIVE` mask polled by the universal LCM app (`0x0001_01b8`).
pub const VALUES_SETUP_LCM_MASK: u32 = VALUES_SETUP_MASK_CURR_IN
    | VALUES_SETUP_MASK_DUTY_NOW
    | VALUES_SETUP_MASK_RPM
    | VALUES_SETUP_MASK_V_IN
    | VALUES_SETUP_MASK_BATTERY_LEVEL
    | VALUES_SETUP_MASK_FAULT_CODE;
/// Payload length of a `COMM_GET_VALUES_SETUP_SELECTIVE` reply for [`VALUES_SETUP_LCM_MASK`] (`20` bytes).
pub const VALUES_SETUP_LCM_PAYLOAD_LEN: usize = 20;
/// Short UART frame length of a `COMM_GET_VALUES_SETUP_SELECTIVE` reply for [`VALUES_SETUP_LCM_MASK`] (`25` bytes).
pub const VALUES_SETUP_LCM_FRAME_LEN: usize = VALUES_SETUP_LCM_PAYLOAD_LEN + SHORT_FRAME_OVERHEAD;
/// `COMM_GET_VALUES_SETUP_SELECTIVE` request payload for [`VALUES_SETUP_LCM_MASK`] (`[51, 0, 1, 1, 0xb8]`).
pub const VALUES_SETUP_LCM_REQUEST: [u8; 5] = {
    let [m0, m1, m2, m3] = VALUES_SETUP_LCM_MASK.to_be_bytes();
    [COMM_GET_VALUES_SETUP_SELECTIVE, m0, m1, m2, m3]
};
/// Pre-sealed short UART frame requesting [`VALUES_SETUP_LCM_MASK`] (`10` bytes).
pub const VALUES_SETUP_LCM_REQUEST_FRAME: [u8; 10] = {
    let [cmd, m0, m1, m2, m3] = VALUES_SETUP_LCM_REQUEST;
    let mut frame = [0, 0, cmd, m0, m1, m2, m3, 0, 0, 0];
    let _ = seal_short_frame(&mut frame);
    frame
};

/// Normalize a firmware fault flag and wire code into a non-zero wire byte when active.
#[inline]
#[must_use]
pub const fn normalize_fault_code(active: bool, wire_code: u8) -> u8 {
    if active && wire_code == 0 {
        1
    } else {
        wire_code
    }
}

/// Wire-unit fields for a `COMM_GET_VALUES_SETUP_SELECTIVE` (`cmd 51`, mask `0x0001_01b8`) reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SelectiveValuesLcm {
    /// Filtered input current in hundredths of an ampere (`curr_in * 100`).
    pub input_centiamps: i32,
    /// Duty cycle in thousandths (`duty_now * 1000`).
    pub duty_permille: i16,
    /// Signed electrical revolutions per minute (`rpm`).
    pub erpm: i32,
    /// Input voltage in tenths of a volt (`v_in * 10`).
    pub decivolts: u16,
    /// Battery level in thousandths (`0..=1000`), or `u16::MAX` when unavailable.
    pub battery_permille: u16,
    /// Raw controller fault code (`0` when healthy).
    pub fault: u8,
}

impl SelectiveValuesLcm {
    /// Validate and quantize float motor telemetry into [`SelectiveValuesLcm`] wire units.
    ///
    /// Returns `None` if `input_current_amps`, `duty_ratio`, `erpm`, or `input_volts`
    /// is non-finite. A non-finite or out-of-range (`!(0.0..=1.0)`) `battery_fraction`
    /// encodes as `u16::MAX`. When `fault_active` is `true` and `fault_wire_code == 0`,
    /// the fault byte is normalized to `1`.
    #[must_use]
    pub fn try_from_telemetry_f32(
        input_current_amps: f32,
        duty_ratio: f32,
        erpm: f32,
        input_volts: f32,
        battery_fraction: f32,
        fault_active: bool,
        fault_wire_code: u8,
    ) -> Option<Self> {
        if !input_current_amps.is_finite()
            || !duty_ratio.is_finite()
            || !erpm.is_finite()
            || !input_volts.is_finite()
        {
            return None;
        }
        let battery_permille =
            if battery_fraction.is_finite() && (0.0_f32..=1.0_f32).contains(&battery_fraction) {
                crate::buffer::saturating_round_f32_to_u16(battery_fraction * 1000.0_f32)
            } else {
                u16::MAX
            };
        Some(Self {
            input_centiamps: crate::buffer::saturating_round_f32_to_i32(
                input_current_amps * 100.0_f32,
            ),
            duty_permille: crate::buffer::saturating_round_f32_to_i16(duty_ratio * 1000.0_f32),
            erpm: crate::buffer::saturating_round_f32_to_i32(erpm),
            decivolts: crate::buffer::saturating_round_f32_to_u16(input_volts * 10.0_f32),
            battery_permille,
            fault: normalize_fault_code(fault_active, fault_wire_code),
        })
    }

    /// Encode this reply as a 20-byte `COMM_GET_VALUES_SETUP_SELECTIVE` payload.
    #[must_use]
    pub const fn encode(&self) -> [u8; VALUES_SETUP_LCM_PAYLOAD_LEN] {
        let [m0, m1, m2, m3] = VALUES_SETUP_LCM_MASK.to_be_bytes();
        let [ic0, ic1, ic2, ic3] = self.input_centiamps.to_be_bytes();
        let [d0, d1] = self.duty_permille.to_be_bytes();
        let [e0, e1, e2, e3] = self.erpm.to_be_bytes();
        let [v0, v1] = self.decivolts.to_be_bytes();
        let [b0, b1] = self.battery_permille.to_be_bytes();
        [
            COMM_GET_VALUES_SETUP_SELECTIVE,
            m0,
            m1,
            m2,
            m3,
            ic0,
            ic1,
            ic2,
            ic3,
            d0,
            d1,
            e0,
            e1,
            e2,
            e3,
            v0,
            v1,
            b0,
            b1,
            self.fault,
        ]
    }

    /// Encode this reply as a sealed 25-byte short UART frame.
    #[must_use]
    pub const fn encode_frame(&self) -> [u8; VALUES_SETUP_LCM_FRAME_LEN] {
        let p = self.encode();
        let mut frame = [
            0, 0, p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8], p[9], p[10], p[11], p[12],
            p[13], p[14], p[15], p[16], p[17], p[18], p[19], 0, 0, 0,
        ];
        let _ = seal_short_frame(&mut frame);
        frame
    }
}
/// IMU channel mask bit for roll (radians).
pub const IMU_MASK_ROLL: u16 = 0x0001;
/// IMU channel mask bit for pitch (radians).
pub const IMU_MASK_PITCH: u16 = 0x0002;
/// IMU channel mask requesting roll and pitch (`0x0003`).
pub const IMU_MASK_ROLL_PITCH: u16 = IMU_MASK_ROLL | IMU_MASK_PITCH;
/// Request roll and pitch only (big-endian mask `0x0003`).
pub const IMU_ROLL_PITCH_REQUEST: [u8; 3] = {
    let [hi, lo] = IMU_MASK_ROLL_PITCH.to_be_bytes();
    [COMM_GET_IMU_DATA, hi, lo]
};
/// Pre-sealed short UART frame requesting `COMM_GET_VALUES` (`[2, 1, 4, 0x40, 0x84, 3]`).
pub const VALUES_REQUEST_FRAME: [u8; 6] = {
    let mut frame = [0, 0, COMM_GET_VALUES, 0, 0, 0];
    let _ = seal_short_frame(&mut frame);
    frame
};
/// Pre-sealed short UART frame requesting roll and pitch (`[2, 3, 65, 0, 3, 0x1a, 0xfe, 3]`).
pub const IMU_ROLL_PITCH_REQUEST_FRAME: [u8; 8] = {
    let [cmd, hi, lo] = IMU_ROLL_PITCH_REQUEST;
    let mut frame = [0, 0, cmd, hi, lo, 0, 0, 0];
    let _ = seal_short_frame(&mut frame);
    frame
};

/// The first 54 bytes of a `COMM_GET_VALUES` reply, in integer wire units.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Values {
    /// FET temperature in tenths of a degree Celsius.
    pub fet_decicelsius: i16,
    /// Motor temperature in tenths of a degree Celsius.
    pub motor_decicelsius: i16,
    /// Average motor current in hundredths of an ampere.
    pub motor_centiamps: i32,
    /// Average input current in hundredths of an ampere.
    pub input_centiamps: i32,
    /// Average d-axis current in hundredths of an ampere.
    pub d_centiamps: i32,
    /// Average q-axis current in hundredths of an ampere.
    pub q_centiamps: i32,
    duty_permille: i16,
    /// Signed electrical revolutions per minute.
    pub erpm: i32,
    /// Positive input voltage in tenths of a volt.
    pub decivolts: i16,
    /// Discharged amp-hours multiplied by 10,000.
    pub amp_hours_1e4: i32,
    /// Charged amp-hours multiplied by 10,000.
    pub amp_hours_charged_1e4: i32,
    /// Discharged watt-hours multiplied by 10,000.
    pub watt_hours_1e4: i32,
    /// Charged watt-hours multiplied by 10,000.
    pub watt_hours_charged_1e4: i32,
    /// Directional tachometer count.
    pub tachometer: i32,
    /// Absolute tachometer count, transmitted as a signed integer.
    pub tachometer_abs: i32,
    /// Raw controller fault code (zero when healthy).
    pub fault: u8,
}

impl Values {
    /// All-zero `COMM_GET_VALUES` prefix (`duty_permille == 0`, `fault == 0`).
    pub const ZERO: Self = Self {
        fet_decicelsius: 0,
        motor_decicelsius: 0,
        motor_centiamps: 0,
        input_centiamps: 0,
        d_centiamps: 0,
        q_centiamps: 0,
        duty_permille: 0,
        erpm: 0,
        decivolts: 0,
        amp_hours_1e4: 0,
        amp_hours_charged_1e4: 0,
        watt_hours_1e4: 0,
        watt_hours_charged_1e4: 0,
        tachometer: 0,
        tachometer_abs: 0,
        fault: 0,
    };

    /// Signed duty in thousandths, in `-1000..=1000`.
    #[must_use]
    pub const fn duty_permille(&self) -> i16 {
        self.duty_permille
    }

    /// Return a copy with `duty_permille` replaced if it is within `-1000..=1000`.
    #[inline]
    #[must_use]
    pub const fn with_duty_permille(mut self, duty_permille: i16) -> Option<Self> {
        if duty_permille.unsigned_abs() <= 1000 {
            self.duty_permille = duty_permille;
            Some(self)
        } else {
            None
        }
    }

    /// Absolute duty as a whole percentage, rounded down.
    #[inline]
    #[must_use]
    pub const fn duty_percent(&self) -> u8 {
        duty_percent_from_permille(self.duty_permille)
    }

    /// Average motor current as a typed [`CentiampCurrent`].
    #[inline]
    #[must_use]
    pub const fn motor_current(&self) -> CentiampCurrent {
        CentiampCurrent::from_centiamps(self.motor_centiamps)
    }

    /// Average input current as a typed [`CentiampCurrent`].
    #[inline]
    #[must_use]
    pub const fn input_current(&self) -> CentiampCurrent {
        CentiampCurrent::from_centiamps(self.input_centiamps)
    }

    /// Average d-axis current as a typed [`CentiampCurrent`].
    #[inline]
    #[must_use]
    pub const fn d_current(&self) -> CentiampCurrent {
        CentiampCurrent::from_centiamps(self.d_centiamps)
    }

    /// Average q-axis current as a typed [`CentiampCurrent`].
    #[inline]
    #[must_use]
    pub const fn q_current(&self) -> CentiampCurrent {
        CentiampCurrent::from_centiamps(self.q_centiamps)
    }

    /// Input voltage as a typed [`DecivoltVoltage`].
    #[inline]
    #[must_use]
    pub const fn voltage(&self) -> DecivoltVoltage {
        DecivoltVoltage::from_decivolts(self.decivolts)
    }

    /// Return `true` when the raw controller fault code is zero.
    #[inline]
    #[must_use]
    pub const fn is_healthy(&self) -> bool {
        self.fault == 0
    }

    /// Encode this prefix back into its canonical 54-byte `COMM_GET_VALUES` wire form.
    #[must_use]
    pub const fn encode(&self) -> [u8; 54] {
        let [fet0, fet1] = self.fet_decicelsius.to_be_bytes();
        let [mot0, mot1] = self.motor_decicelsius.to_be_bytes();
        let [mc0, mc1, mc2, mc3] = self.motor_centiamps.to_be_bytes();
        let [ic0, ic1, ic2, ic3] = self.input_centiamps.to_be_bytes();
        let [dc0, dc1, dc2, dc3] = self.d_centiamps.to_be_bytes();
        let [qc0, qc1, qc2, qc3] = self.q_centiamps.to_be_bytes();
        let [d0, d1] = self.duty_permille.to_be_bytes();
        let [e0, e1, e2, e3] = self.erpm.to_be_bytes();
        let [v0, v1] = self.decivolts.to_be_bytes();
        let [ah0, ah1, ah2, ah3] = self.amp_hours_1e4.to_be_bytes();
        let [ca0, ca1, ca2, ca3] = self.amp_hours_charged_1e4.to_be_bytes();
        let [wh0, wh1, wh2, wh3] = self.watt_hours_1e4.to_be_bytes();
        let [cw0, cw1, cw2, cw3] = self.watt_hours_charged_1e4.to_be_bytes();
        let [t0, t1, t2, t3] = self.tachometer.to_be_bytes();
        let [ta0, ta1, ta2, ta3] = self.tachometer_abs.to_be_bytes();
        [
            COMM_GET_VALUES,
            fet0,
            fet1,
            mot0,
            mot1,
            mc0,
            mc1,
            mc2,
            mc3,
            ic0,
            ic1,
            ic2,
            ic3,
            dc0,
            dc1,
            dc2,
            dc3,
            qc0,
            qc1,
            qc2,
            qc3,
            d0,
            d1,
            e0,
            e1,
            e2,
            e3,
            v0,
            v1,
            ah0,
            ah1,
            ah2,
            ah3,
            ca0,
            ca1,
            ca2,
            ca3,
            wh0,
            wh1,
            wh2,
            wh3,
            cw0,
            cw1,
            cw2,
            cw3,
            t0,
            t1,
            t2,
            t3,
            ta0,
            ta1,
            ta2,
            ta3,
            self.fault,
        ]
    }
}

#[inline]
const fn duty_percent_from_permille(duty_permille: i16) -> u8 {
    let [lo, hi] = duty_permille.unsigned_abs().to_le_bytes();
    vesc_math::scale_ratio_floor::<1, 10, 1_000>(u32::from_le_bytes([lo, hi, 0, 0])).to_le_bytes()
        [0]
}

/// Zero-copy view over a validated 54-byte `COMM_GET_VALUES` reply prefix.
///
/// Validates command byte `4`, `duty_permille` in `-1000..=1000`, and positive
/// `decivolts` once on construction, then reads individual big-endian fields on
/// demand without materializing a full [`Values`] struct on the stack.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ValuesView<'a>(&'a [u8; 54]);

impl<'a> ValuesView<'a> {
    /// Borrow the underlying validated 54-byte wire prefix.
    #[inline]
    #[must_use]
    pub const fn as_bytes(&self) -> &'a [u8; 54] {
        self.0
    }

    /// FET temperature in tenths of a degree Celsius.
    #[inline]
    #[must_use]
    pub const fn fet_decicelsius(&self) -> i16 {
        i16::from_be_bytes([self.0[1], self.0[2]])
    }

    /// Motor temperature in tenths of a degree Celsius.
    #[inline]
    #[must_use]
    pub const fn motor_decicelsius(&self) -> i16 {
        i16::from_be_bytes([self.0[3], self.0[4]])
    }

    /// Average motor current in hundredths of an ampere.
    #[inline]
    #[must_use]
    pub const fn motor_centiamps(&self) -> i32 {
        i32::from_be_bytes([self.0[5], self.0[6], self.0[7], self.0[8]])
    }

    /// Average input current in hundredths of an ampere.
    #[inline]
    #[must_use]
    pub const fn input_centiamps(&self) -> i32 {
        i32::from_be_bytes([self.0[9], self.0[10], self.0[11], self.0[12]])
    }

    /// Average d-axis current in hundredths of an ampere.
    #[inline]
    #[must_use]
    pub const fn d_centiamps(&self) -> i32 {
        i32::from_be_bytes([self.0[13], self.0[14], self.0[15], self.0[16]])
    }

    /// Average q-axis current in hundredths of an ampere.
    #[inline]
    #[must_use]
    pub const fn q_centiamps(&self) -> i32 {
        i32::from_be_bytes([self.0[17], self.0[18], self.0[19], self.0[20]])
    }

    /// Signed duty in thousandths, in `-1000..=1000`.
    #[inline]
    #[must_use]
    pub const fn duty_permille(&self) -> i16 {
        i16::from_be_bytes([self.0[21], self.0[22]])
    }

    /// Absolute duty as a whole percentage, rounded down.
    #[inline]
    #[must_use]
    pub const fn duty_percent(&self) -> u8 {
        duty_percent_from_permille(self.duty_permille())
    }

    /// Signed electrical revolutions per minute.
    #[inline]
    #[must_use]
    pub const fn erpm(&self) -> i32 {
        i32::from_be_bytes([self.0[23], self.0[24], self.0[25], self.0[26]])
    }

    /// Positive input voltage in tenths of a volt.
    #[inline]
    #[must_use]
    pub const fn decivolts(&self) -> i16 {
        i16::from_be_bytes([self.0[27], self.0[28]])
    }

    /// Input voltage as a typed [`DecivoltVoltage`].
    #[inline]
    #[must_use]
    pub const fn voltage(&self) -> DecivoltVoltage {
        DecivoltVoltage::from_decivolts(self.decivolts())
    }

    /// Average motor current as a typed [`CentiampCurrent`].
    #[inline]
    #[must_use]
    pub const fn motor_current(&self) -> CentiampCurrent {
        CentiampCurrent::from_centiamps(self.motor_centiamps())
    }

    /// Average input current as a typed [`CentiampCurrent`].
    #[inline]
    #[must_use]
    pub const fn input_current(&self) -> CentiampCurrent {
        CentiampCurrent::from_centiamps(self.input_centiamps())
    }

    /// Average d-axis current as a typed [`CentiampCurrent`].
    #[inline]
    #[must_use]
    pub const fn d_current(&self) -> CentiampCurrent {
        CentiampCurrent::from_centiamps(self.d_centiamps())
    }

    /// Average q-axis current as a typed [`CentiampCurrent`].
    #[inline]
    #[must_use]
    pub const fn q_current(&self) -> CentiampCurrent {
        CentiampCurrent::from_centiamps(self.q_centiamps())
    }

    /// Discharged amp-hours multiplied by 10,000.
    #[inline]
    #[must_use]
    pub const fn amp_hours_1e4(&self) -> i32 {
        i32::from_be_bytes([self.0[29], self.0[30], self.0[31], self.0[32]])
    }

    /// Charged amp-hours multiplied by 10,000.
    #[inline]
    #[must_use]
    pub const fn amp_hours_charged_1e4(&self) -> i32 {
        i32::from_be_bytes([self.0[33], self.0[34], self.0[35], self.0[36]])
    }

    /// Discharged watt-hours multiplied by 10,000.
    #[inline]
    #[must_use]
    pub const fn watt_hours_1e4(&self) -> i32 {
        i32::from_be_bytes([self.0[37], self.0[38], self.0[39], self.0[40]])
    }

    /// Charged watt-hours multiplied by 10,000.
    #[inline]
    #[must_use]
    pub const fn watt_hours_charged_1e4(&self) -> i32 {
        i32::from_be_bytes([self.0[41], self.0[42], self.0[43], self.0[44]])
    }

    /// Directional tachometer count.
    #[inline]
    #[must_use]
    pub const fn tachometer(&self) -> i32 {
        i32::from_be_bytes([self.0[45], self.0[46], self.0[47], self.0[48]])
    }

    /// Absolute tachometer count, transmitted as a signed integer.
    #[inline]
    #[must_use]
    pub const fn tachometer_abs(&self) -> i32 {
        i32::from_be_bytes([self.0[49], self.0[50], self.0[51], self.0[52]])
    }

    /// Raw controller fault code (zero when healthy).
    #[inline]
    #[must_use]
    pub const fn fault(&self) -> u8 {
        self.0[53]
    }

    /// Return `true` when the raw controller fault code is zero.
    #[inline]
    #[must_use]
    pub const fn is_healthy(&self) -> bool {
        self.fault() == 0
    }

    /// Materialize all fields into an owned [`Values`].
    #[inline]
    #[must_use]
    pub const fn to_values(&self) -> Values {
        Values {
            fet_decicelsius: self.fet_decicelsius(),
            motor_decicelsius: self.motor_decicelsius(),
            motor_centiamps: self.motor_centiamps(),
            input_centiamps: self.input_centiamps(),
            d_centiamps: self.d_centiamps(),
            q_centiamps: self.q_centiamps(),
            duty_permille: self.duty_permille(),
            erpm: self.erpm(),
            decivolts: self.decivolts(),
            amp_hours_1e4: self.amp_hours_1e4(),
            amp_hours_charged_1e4: self.amp_hours_charged_1e4(),
            watt_hours_1e4: self.watt_hours_1e4(),
            watt_hours_charged_1e4: self.watt_hours_charged_1e4(),
            tachometer: self.tachometer(),
            tachometer_abs: self.tachometer_abs(),
            fault: self.fault(),
        }
    }
}

/// Validate a 54-byte `COMM_GET_VALUES` prefix and return a zero-copy view over it.
/// Reject other commands, short prefixes, duty outside ±1000 and nonpositive voltage.
#[inline]
#[must_use]
pub const fn decode_values_view(payload: &[u8]) -> Option<ValuesView<'_>> {
    let Some(prefix) = payload.first_chunk::<54>() else {
        return None;
    };
    if prefix[0] != COMM_GET_VALUES {
        return None;
    }
    let view = ValuesView(prefix);
    if view.duty_permille().unsigned_abs() <= 1000 && view.decivolts() > 0 {
        Some(view)
    } else {
        None
    }
}

/// Validate a complete short UART frame and return a zero-copy view of its `COMM_GET_VALUES` prefix.
#[inline]
#[must_use]
pub fn decode_values_view_frame(frame: &[u8]) -> Option<ValuesView<'_>> {
    decode_values_view(parse_short_frame(frame)?)
}

/// Decode through the fault byte, ignoring any later firmware extensions.
/// Reject other commands, short prefixes, duty outside ±1000 and nonpositive voltage.
#[inline]
#[must_use]
pub fn decode_values(payload: &[u8]) -> Option<Values> {
    decode_values_view(payload).map(|view| view.to_values())
}

/// Validate a complete short UART frame and decode its `COMM_GET_VALUES` prefix.
#[inline]
#[must_use]
pub fn decode_values_frame(frame: &[u8]) -> Option<Values> {
    decode_values(parse_short_frame(frame)?)
}

/// Roll and pitch rounded to whole degrees in `-180..=180`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ImuRollPitch {
    /// Roll about the longitudinal axis.
    pub roll_degrees: i16,
    /// Pitch about the lateral axis.
    pub pitch_degrees: i16,
    /// Controller ID when appended by the firmware.
    pub controller_id: Option<u8>,
}

/// Decode exactly the requested roll and pitch, with an optional controller ID.
/// Reject a different command or mask, nonfinite angles and out-of-range results.
#[inline]
#[must_use]
pub fn decode_imu_roll_pitch(payload: &[u8]) -> Option<ImuRollPitch> {
    let (reply, tail) = payload.split_first_chunk::<11>()?;
    let (header, rest) = reply.split_first_chunk::<3>()?;
    if *header != IMU_ROLL_PITCH_REQUEST {
        return None;
    }
    let controller_id = match tail {
        [] => None,
        [id] => Some(*id),
        _ => return None,
    };
    let (roll_bytes, rest) = rest.split_first_chunk::<4>()?;
    let pitch_bytes = rest.first_chunk::<4>()?;
    let roll_degrees = radians_bits_to_degrees(u32::from_be_bytes(*roll_bytes))?;
    let pitch_degrees = radians_bits_to_degrees(u32::from_be_bytes(*pitch_bytes))?;
    Some(ImuRollPitch {
        roll_degrees,
        pitch_degrees,
        controller_id,
    })
}

/// Validate a complete short UART frame and decode its roll-and-pitch IMU reply.
#[inline]
#[must_use]
pub fn decode_imu_roll_pitch_frame(frame: &[u8]) -> Option<ImuRollPitch> {
    decode_imu_roll_pitch(parse_short_frame(frame)?)
}

/// Encode an 11-byte `COMM_GET_IMU_DATA` roll-and-pitch reply from raw IEEE binary32 radian bits.
#[inline]
#[must_use]
pub const fn encode_imu_roll_pitch(roll_bits: u32, pitch_bits: u32) -> [u8; 11] {
    let [cmd, hi, lo] = IMU_ROLL_PITCH_REQUEST;
    let [r0, r1, r2, r3] = roll_bits.to_be_bytes();
    let [p0, p1, p2, p3] = pitch_bits.to_be_bytes();
    [cmd, hi, lo, r0, r1, r2, r3, p0, p1, p2, p3]
}

/// Encode a 12-byte `COMM_GET_IMU_DATA` roll-and-pitch reply with a trailing controller ID.
#[inline]
#[must_use]
pub const fn encode_imu_roll_pitch_with_id(
    roll_bits: u32,
    pitch_bits: u32,
    controller_id: u8,
) -> [u8; 12] {
    let [cmd, hi, lo] = IMU_ROLL_PITCH_REQUEST;
    let [r0, r1, r2, r3] = roll_bits.to_be_bytes();
    let [p0, p1, p2, p3] = pitch_bits.to_be_bytes();
    [cmd, hi, lo, r0, r1, r2, r3, p0, p1, p2, p3, controller_id]
}

/// Convert binary32 radian bits to approximate whole degrees without floating point.
/// Reject nonfinite inputs and rounded magnitudes above 180. Truncating the low
/// eight mantissa bits can affect rounding near a half-degree boundary.
#[must_use]
pub fn radians_bits_to_degrees(bits: u32) -> Option<i16> {
    let exponent = (bits >> 23) & 0xff;
    // At exponent 129 the magnitude is already at least four radians.
    if exponent >= 129 {
        return None;
    }
    if exponent <= 119 {
        return Some(0); // Less than 1/128 radian, including subnormals.
    }
    // Keep 16 significant bits. The Q8.8 factor 180/pi restores the
    // eight discarded bits of scale. The product fits in 30 bits.
    let mantissa = ((bits >> 8) & 0x7fff) | 0x8000;
    let product = mantissa.wrapping_mul(14_668);
    let shift = 150_u32.wrapping_sub(exponent);
    let rounded = product.wrapping_add(1 << shift.wrapping_sub(1)) >> shift;
    if rounded > 180 {
        return None;
    }
    let degrees = i16::from(rounded.to_le_bytes()[0]);
    Some(if bits.cast_signed() < 0 {
        degrees.wrapping_neg()
    } else {
        degrees
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn typed_electrical_accessors_match_raw_fields_on_values_and_view() {
        const CONST_VOLTAGE: DecivoltVoltage = Values {
            decivolts: 840,
            ..Values::ZERO
        }
        .voltage();

        let values = Values {
            fet_decicelsius: -10,
            motor_decicelsius: 300,
            motor_centiamps: 4_660,
            input_centiamps: -1_234,
            d_centiamps: 5,
            q_centiamps: -6,
            duty_permille: -751,
            erpm: -1_500,
            decivolts: 504,
            amp_hours_1e4: 1,
            amp_hours_charged_1e4: 2,
            watt_hours_1e4: 3,
            watt_hours_charged_1e4: 4,
            tachometer: -1,
            tachometer_abs: 9,
            fault: 0,
        };
        let encoded = values.encode();
        let view = decode_values_view(&encoded).expect("valid encoded values");

        assert_eq!(values.voltage(), DecivoltVoltage::from_decivolts(504));
        assert_eq!(
            values.motor_current(),
            CentiampCurrent::from_centiamps(4_660)
        );
        assert_eq!(
            values.input_current(),
            CentiampCurrent::from_centiamps(-1_234)
        );
        assert_eq!(values.d_current(), CentiampCurrent::from_centiamps(5));
        assert_eq!(values.q_current(), CentiampCurrent::from_centiamps(-6));

        assert_eq!(view.voltage(), values.voltage());
        assert_eq!(view.motor_current(), values.motor_current());
        assert_eq!(view.input_current(), values.input_current());
        assert_eq!(view.d_current(), values.d_current());
        assert_eq!(view.q_current(), values.q_current());
        assert_eq!(CONST_VOLTAGE.as_decivolts(), 840);
    }

    #[test]
    fn duty_percent_matches_floor_division_across_full_permille_range() {
        for duty in -1_000_i16..=1_000_i16 {
            let expected = (duty.unsigned_abs() / 10).to_le_bytes()[0];
            let values = Values {
                decivolts: 500,
                ..Values::ZERO
            }
            .with_duty_permille(duty)
            .expect("in-range duty");
            let encoded = values.encode();
            let view = decode_values_view(&encoded).expect("valid encoded values");

            assert_eq!(values.duty_percent(), expected, "Values duty={duty}");
            assert_eq!(view.duty_percent(), expected, "ValuesView duty={duty}");
        }
    }

    #[test]
    fn selective_values_lcm_encodes_expected_mask_payload_and_frame() {
        assert_eq!(VALUES_SETUP_LCM_MASK, 0x0001_01b8);
        assert_eq!(VALUES_SETUP_LCM_PAYLOAD_LEN, 20);
        assert_eq!(VALUES_SETUP_LCM_FRAME_LEN, 25);

        let reply =
            SelectiveValuesLcm::try_from_telemetry_f32(-1.25, 0.42, 1500.4, 67.26, 0.75, true, 0)
                .expect("finite telemetry");
        assert_eq!(
            reply,
            SelectiveValuesLcm {
                input_centiamps: -125,
                duty_permille: 420,
                erpm: 1500,
                decivolts: 673,
                battery_permille: 750,
                fault: 1,
            }
        );

        let payload = reply.encode();
        assert_eq!(payload[0], COMM_GET_VALUES_SETUP_SELECTIVE);
        assert_eq!(&payload[1..5], &0x0001_01b8_u32.to_be_bytes());
        assert_eq!(&payload[5..9], &(-125_i32).to_be_bytes());
        assert_eq!(&payload[9..11], &420_i16.to_be_bytes());
        assert_eq!(&payload[11..15], &1500_i32.to_be_bytes());
        assert_eq!(&payload[15..17], &673_u16.to_be_bytes());
        assert_eq!(&payload[17..19], &750_u16.to_be_bytes());
        assert_eq!(payload[19], 1);

        let frame = reply.encode_frame();
        assert_eq!(parse_short_frame(&frame), Some(payload.as_slice()));
    }

    #[test]
    fn selective_values_lcm_rejects_non_finite_and_normalizes_battery_and_fault() {
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(
                SelectiveValuesLcm::try_from_telemetry_f32(bad, 0.0, 0.0, 50.0, 0.5, false, 0),
                None
            );
            assert_eq!(
                SelectiveValuesLcm::try_from_telemetry_f32(0.0, bad, 0.0, 50.0, 0.5, false, 0),
                None
            );
            assert_eq!(
                SelectiveValuesLcm::try_from_telemetry_f32(0.0, 0.0, bad, 50.0, 0.5, false, 0),
                None
            );
            assert_eq!(
                SelectiveValuesLcm::try_from_telemetry_f32(0.0, 0.0, 0.0, bad, 0.5, false, 0),
                None
            );
        }

        for bad_batt in [f32::NAN, f32::INFINITY, -0.01, 1.01] {
            let reply =
                SelectiveValuesLcm::try_from_telemetry_f32(0.0, 0.0, 0.0, 50.0, bad_batt, false, 0)
                    .expect("battery sentinel keeps reply valid");
            assert_eq!(reply.battery_permille, u16::MAX);
        }

        assert_eq!(normalize_fault_code(false, 0), 0);
        assert_eq!(normalize_fault_code(false, 3), 3);
        assert_eq!(normalize_fault_code(true, 0), 1);
        assert_eq!(normalize_fault_code(true, 5), 5);
        assert_eq!(
            parse_short_frame(&VALUES_SETUP_LCM_REQUEST_FRAME),
            Some(VALUES_SETUP_LCM_REQUEST.as_slice())
        );
    }

    #[cfg(not(target_arch = "arm"))]
    proptest::proptest! {
        #[test]
        fn selective_values_lcm_round_trips_arbitrary_wire_fields(
            input_centiamps in proptest::prelude::any::<i32>(),
            duty_permille in proptest::prelude::any::<i16>(),
            erpm in proptest::prelude::any::<i32>(),
            decivolts in proptest::prelude::any::<u16>(),
            battery_permille in proptest::prelude::any::<u16>(),
            fault in proptest::prelude::any::<u8>(),
        ) {
            let reply = SelectiveValuesLcm {
                input_centiamps,
                duty_permille,
                erpm,
                decivolts,
                battery_permille,
                fault,
            };
            let payload = reply.encode();
            let frame = reply.encode_frame();
            proptest::prop_assert_eq!(
                parse_short_frame(&frame),
                Some(payload.as_slice())
            );
            proptest::prop_assert_eq!(payload[0], COMM_GET_VALUES_SETUP_SELECTIVE);
            proptest::prop_assert_eq!(&payload[1..5], &VALUES_SETUP_LCM_MASK.to_be_bytes());
            proptest::prop_assert_eq!(&payload[5..9], &input_centiamps.to_be_bytes());
            proptest::prop_assert_eq!(&payload[9..11], &duty_permille.to_be_bytes());
            proptest::prop_assert_eq!(&payload[11..15], &erpm.to_be_bytes());
            proptest::prop_assert_eq!(&payload[15..17], &decivolts.to_be_bytes());
            proptest::prop_assert_eq!(&payload[17..19], &battery_permille.to_be_bytes());
            proptest::prop_assert_eq!(payload[19], fault);
        }

        #[test]
        fn selective_values_lcm_normalizes_fault_and_battery_fraction(
            input_current_amps in -500.0_f32..=500.0_f32,
            duty_ratio in -2.0_f32..=2.0_f32,
            erpm in -200_000.0_f32..=200_000.0_f32,
            input_volts in 0.0_f32..=200.0_f32,
            battery_fraction in -2.0_f32..=2.0_f32,
            fault_active in proptest::prelude::any::<bool>(),
            fault_wire_code in proptest::prelude::any::<u8>(),
        ) {
            let reply = SelectiveValuesLcm::try_from_telemetry_f32(
                input_current_amps,
                duty_ratio,
                erpm,
                input_volts,
                battery_fraction,
                fault_active,
                fault_wire_code,
            )
            .expect("finite inputs succeed");
            if (0.0_f32..=1.0_f32).contains(&battery_fraction) {
                proptest::prop_assert!(reply.battery_permille <= 1_000);
            } else {
                proptest::prop_assert_eq!(reply.battery_permille, u16::MAX);
            }
            if fault_active {
                proptest::prop_assert_ne!(reply.fault, 0);
            } else {
                proptest::prop_assert_eq!(reply.fault, fault_wire_code);
            }
        }
    }
}
