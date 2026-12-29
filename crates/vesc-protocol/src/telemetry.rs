//! Standard VESC telemetry payloads, including the command byte but excluding UART framing.

use crate::{BeReader, parse_short_frame, seal_short_frame};

/// Single-byte request for the standard, non-selective values reply.
pub const COMM_GET_VALUES: u8 = 4;
/// IMU telemetry command.
pub const COMM_GET_IMU_DATA: u8 = 65;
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
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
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
    /// Signed duty in thousandths, in `-1000..=1000`.
    #[must_use]
    pub const fn duty_permille(&self) -> i16 {
        self.duty_permille
    }

    /// Absolute duty as a whole percentage, rounded down.
    #[inline]
    #[must_use]
    pub fn duty_percent(&self) -> u8 {
        // Exact division by ten on 0..=1000 without a Thumb-1 division helper.
        let magnitude = u32::from(self.duty_permille.unsigned_abs());
        (magnitude.wrapping_mul(205) >> 11).to_le_bytes()[0]
    }

    /// Return `true` when the raw controller fault code is zero.
    #[inline]
    #[must_use]
    pub const fn is_healthy(&self) -> bool {
        self.fault == 0
    }
}

/// Decode through the fault byte, ignoring any later firmware extensions.
/// Reject other commands, short prefixes, duty outside ±1000 and nonpositive voltage.
#[inline]
#[must_use]
pub fn decode_values(payload: &[u8]) -> Option<Values> {
    let [COMM_GET_VALUES, body @ ..] = payload.first_chunk::<54>()? else {
        return None;
    };
    let mut r = BeReader::new(body);
    let values = Values {
        fet_decicelsius: r.read_i16().ok()?,
        motor_decicelsius: r.read_i16().ok()?,
        motor_centiamps: r.read_i32().ok()?,
        input_centiamps: r.read_i32().ok()?,
        d_centiamps: r.read_i32().ok()?,
        q_centiamps: r.read_i32().ok()?,
        duty_permille: r.read_i16().ok()?,
        erpm: r.read_i32().ok()?,
        decivolts: r.read_i16().ok()?,
        amp_hours_1e4: r.read_i32().ok()?,
        amp_hours_charged_1e4: r.read_i32().ok()?,
        watt_hours_1e4: r.read_i32().ok()?,
        watt_hours_charged_1e4: r.read_i32().ok()?,
        tachometer: r.read_i32().ok()?,
        tachometer_abs: r.read_i32().ok()?,
        fault: r.read_u8().ok()?,
    };
    (values.duty_permille.unsigned_abs() <= 1000 && values.decivolts > 0).then_some(values)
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
    let (header, body) = reply.split_first_chunk::<3>()?;
    if *header != IMU_ROLL_PITCH_REQUEST {
        return None;
    }
    let mut r = BeReader::new(body);
    let roll_degrees = radians_bits_to_degrees(r.read_u32().ok()?)?;
    let pitch_degrees = radians_bits_to_degrees(r.read_u32().ok()?)?;
    let controller_id = match tail {
        [] => None,
        [id] => Some(*id),
        _ => return None,
    };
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
