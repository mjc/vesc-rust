//! Refloat external light module polling compatibility.

use super::super::{ArmedMode, ControlState, Reading};
use crate::channels::{ReadingEnvelope, TelemetrySnapshot};
use crate::control::IdleStage;
use refloat_protocol::{
    Command, LcmBrightness, LcmDeviceInfo, LcmLightInfo, LcmPollTelemetry,
    MAX_LCM_NAME_LENGTH as NAME_CAPACITY, PACKAGE_ID, Percent,
};
use vesc_protocol::buffer::saturating_trunc_f32_to_i16;
use vescpkg_rs::{FirmwareFaultWireCode, FirmwareMotorTelemetry};

const POLL: u8 = Command::LcmPoll.id();
const LIGHT_INFO: u8 = Command::LcmLightInfo.id();
const DEVICE_INFO: u8 = Command::LcmDeviceInfo.id();
const BRIGHTNESS: LcmBrightness =
    match LcmBrightness::parse([50, 50, crate::leds::STATUS_BRIGHTNESS_PERCENT]) {
        Ok(brightness) => brightness,
        Err(_) => LcmBrightness::new(Percent::MIN, Percent::MIN, Percent::MIN),
    };
const _: () =
    assert!(LcmBrightness::parse([50, 50, crate::leds::STATUS_BRIGHTNESS_PERCENT]).is_ok());

pub(super) enum Response {
    Poll(Option<PollSnapshot>),
    DeviceInfo(DeviceInfo),
    LightInfo([u8; 12]),
}

pub(super) enum Request<'a> {
    Poll(&'a [u8]),
    DeviceInfo,
    LightInfo,
}

impl<'a> Request<'a> {
    pub(super) fn parse(packet: &'a [u8]) -> Option<Self> {
        match packet {
            [PACKAGE_ID, POLL, name @ ..] => Some(Self::Poll(name)),
            [PACKAGE_ID, DEVICE_INFO] => Some(Self::DeviceInfo),
            [PACKAGE_ID, LIGHT_INFO] => Some(Self::LightInfo),
            _ => None,
        }
    }
}

pub(super) struct PollSnapshot {
    state: u8,
    duty_or_pitch: u8,
}

pub(super) struct DeviceInfo {
    bytes: [u8; NAME_CAPACITY + 2],
    len: usize,
}

#[derive(Clone, Copy)]
pub(super) struct Telemetry {
    fault: FirmwareFaultWireCode,
    erpm: f32,
    input_current: f32,
    voltage: f32,
}

impl Telemetry {
    pub(super) fn sample(telemetry: FirmwareMotorTelemetry) -> Self {
        let (_, fault) = telemetry.firmware_fault().active_and_wire_code();
        Self {
            fault,
            erpm: telemetry
                .electrical_speed()
                .rpm()
                .as_revolutions_per_minute(),
            input_current: telemetry.battery_current_unfiltered().current().as_amps(),
            voltage: telemetry.input_voltage().voltage().as_volts(),
        }
    }
}

pub(super) fn handle_request(
    lcm_name: &mut [u8; NAME_CAPACITY],
    telemetry: Option<&TelemetrySnapshot>,
    reading_env: Option<&ReadingEnvelope>,
    request: &Request<'_>,
) -> Response {
    match request {
        Request::Poll(name) => {
            if !name.is_empty() {
                lcm_name.fill(0);
                let name = nul_prefix(name);
                let count = name.len().min(NAME_CAPACITY - 1);
                if let Some(destination) = lcm_name.get_mut(..count) {
                    for (slot, byte) in destination.iter_mut().zip(name.iter()).take(count) {
                        *slot = *byte;
                    }
                }
            }
            Response::Poll(reading_env.map(|env| {
                let reading = env.to_reading();
                let control = telemetry.map_or_else(
                    || ControlState::waiting(ArmedMode::Ride),
                    TelemetrySnapshot::effective_control,
                );
                let is_braking = telemetry.is_some_and(TelemetrySnapshot::is_braking);
                let driving = telemetry.is_some_and(TelemetrySnapshot::is_driving);
                let mode =
                    telemetry.map_or(Some(ArmedMode::Ride), TelemetrySnapshot::effective_mode);
                let footpad = crate::leds::FootpadState::from_adc(reading.adc);
                let raw_state = if is_braking {
                    if reading.frame.pads == keel_core::lifecycle::Pads::One {
                        8
                    } else {
                        9
                    }
                } else {
                    compatibility_state(control, reading, footpad)
                };
                let mut state = raw_state & 0x0f;
                state |= footpad.bits() << 4;
                if mode == Some(ArmedMode::Handtest) {
                    state |= 0x80;
                }
                let duty_or_pitch = if driving {
                    vesc_protocol::buffer::saturating_trunc_f32_to_u8(
                        (reading.duty.as_ratio().abs() * 100.0).clamp(0.0, 100.0),
                    )
                } else {
                    vesc_protocol::buffer::saturating_trunc_f32_to_u8(
                        reading.frame.sample.pitch.as_degrees().abs(),
                    )
                };
                PollSnapshot {
                    state,
                    duty_or_pitch,
                }
            }))
        }
        Request::DeviceInfo => {
            let mut bytes = [0; NAME_CAPACITY + 2];
            if let Some(header) = bytes.get_mut(..2) {
                header.copy_from_slice(&[PACKAGE_ID, DEVICE_INFO]);
            }
            let name = LcmDeviceInfo::decode(lcm_name).name_bytes;
            let name_len = name.len().min(NAME_CAPACITY - 1);
            if let Some(destination) = bytes.get_mut(2..2_usize.saturating_add(name_len)) {
                for (slot, byte) in destination.iter_mut().zip(name.iter()).take(name_len) {
                    *slot = *byte;
                }
            }
            Response::DeviceInfo(DeviceInfo {
                bytes,
                len: name_len.saturating_add(3),
            })
        }
        Request::LightInfo => {
            let mut bytes = [0; 12];
            let _ = LcmLightInfo::External {
                brightness: BRIGHTNESS,
            }
            .encode_app_data_into(&mut bytes);
            Response::LightInfo(bytes)
        }
    }
}

impl PollSnapshot {
    pub(super) fn encode(self, telemetry: Telemetry) -> [u8; 14] {
        encode_poll(self.state, self.duty_or_pitch, telemetry)
    }
}

fn encode_poll(state: u8, duty_or_pitch: u8, telemetry: Telemetry) -> [u8; 14] {
    LcmPollTelemetry {
        flags: state,
        fault: telemetry.fault.wire_code(),
        level: duty_or_pitch,
        erpm: saturating_trunc_f32_to_i16(telemetry.erpm),
        input_amps: saturating_trunc_f32_to_i16(telemetry.input_current),
        decivolts: saturating_trunc_f32_to_i16(telemetry.voltage * 10.0),
    }
    .with_brightness(BRIGHTNESS.as_array())
}

fn compatibility_state(
    control: ControlState,
    reading: Reading,
    footpad: crate::leds::FootpadState,
) -> u8 {
    match control {
        ControlState::Disarmed { .. } => {
            if footpad == crate::leds::FootpadState::None {
                15
            } else {
                11
            }
        }
        ControlState::Driving { .. } => 1,
        ControlState::Braking { .. } => {
            if reading.frame.pads == keel_core::lifecycle::Pads::One {
                8
            } else {
                9
            }
        }
        ControlState::ArmedIdle { stage, .. } => idle_compatibility_state(stage, reading, footpad),
    }
}

fn idle_compatibility_state(
    stage: IdleStage,
    reading: Reading,
    footpad: crate::leds::FootpadState,
) -> u8 {
    match stage {
        IdleStage::Stopped(keel_core::lifecycle::Stop::Contact) => {
            if reading.frame.pads == keel_core::lifecycle::Pads::One {
                8
            } else {
                9
            }
        }
        IdleStage::Stopped(keel_core::lifecycle::Stop::Attitude) => {
            if reading.frame.sample.pitch.as_degrees().abs()
                >= reading.frame.roll.as_degrees().abs()
            {
                6
            } else {
                7
            }
        }
        IdleStage::Ready
        | IdleStage::Stopped(
            keel_core::lifecycle::Stop::Timing
            | keel_core::lifecycle::Stop::Sensor
            | keel_core::lifecycle::Stop::Limit(_)
            | keel_core::lifecycle::Stop::Speed,
        ) => 11,
        IdleStage::Waiting | IdleStage::Settling | IdleStage::OutputFailed => {
            if footpad == crate::leds::FootpadState::None {
                0
            } else {
                11
            }
        }
    }
}

impl DeviceInfo {
    pub(super) fn as_slice(&self) -> &[u8] {
        self.bytes.get(..self.len).unwrap_or(&[])
    }
}

fn nul_prefix(bytes: &[u8]) -> &[u8] {
    let len = bytes
        .iter()
        .position(|byte| *byte == 0)
        .unwrap_or(bytes.len());
    bytes.get(..len).unwrap_or(&[])
}

#[cfg(test)]
mod tests {
    use super::{
        DEVICE_INFO, LIGHT_INFO, PACKAGE_ID, POLL, Request, Response, Telemetry, encode_poll,
        handle_request,
    };
    use vescpkg_rs::FirmwareFaultWireCode;

    fn telemetry() -> Telemetry {
        Telemetry {
            fault: FirmwareFaultWireCode::from_wire_code(0),
            erpm: 1234.0,
            input_current: -3.0,
            voltage: 57.9,
        }
    }

    #[test]
    fn poll_bytes_match_refloat_golden_with_each_footpad_and_run_state() {
        let duty = 25;
        let adc_cases = [
            ([0.0, 0.0], 0x01),
            ([2.0, 0.0], 0x01),
            ([2.001, 0.0], 0x11),
            ([0.0, 2.001], 0x21),
            ([2.001, 2.001], 0x31),
        ];
        for (adc_volts, expected) in adc_cases {
            let adc = adc_volts.map(vescpkg_rs::Voltage::from_volts);
            let footpad = crate::leds::FootpadState::from_adc(adc);
            let state = 1 | (footpad.bits() << 4);
            assert_eq!(
                encode_poll(state, duty, telemetry()),
                [
                    0x65, 0x18, expected, 0, duty, 0x04, 0xd2, 0xff, 0xfd, 0x02, 0x43, 50, 50, 20
                ]
            );
        }
        assert_eq!(encode_poll(0x0b, 4, telemetry())[2..5], [0x0b, 0, 4]);
        assert_eq!(encode_poll(0x81, duty, telemetry())[2], 0x81);
    }

    #[test]
    fn poll_truncates_signed_fields_and_preserves_raw_limits() {
        let mut sample = Telemetry {
            fault: FirmwareFaultWireCode::from_wire_code(7),
            erpm: -1500.9,
            input_current: 10.9,
            voltage: 75.19,
        };
        assert_eq!(
            encode_poll(0xb1, 42, sample),
            [101, 24, 0xb1, 7, 42, 0xfa, 0x24, 0, 10, 2, 0xef, 50, 50, 20]
        );
        sample.erpm = f32::INFINITY;
        sample.input_current = -40_000.0;
        sample.voltage = f32::NAN;
        assert_eq!(
            encode_poll(11, 255, sample),
            [101, 24, 11, 7, 255, 0x7f, 0xff, 0x80, 0, 0, 0, 50, 50, 20]
        );
    }

    #[test]
    fn lcm_name_is_bounded_and_device_info_has_one_nul_terminator() {
        let mut lcm_name = [0; super::NAME_CAPACITY];
        let request = [PACKAGE_ID, POLL, b'R', b'e', b'f', 0, b'x'];
        let Some(parsed) = Request::parse(&request) else {
            panic!("poll request must parse");
        };
        assert!(matches!(
            handle_request(&mut lcm_name, None, None, &parsed),
            Response::Poll(None)
        ));
        let Some(info_request) = Request::parse(&[PACKAGE_ID, DEVICE_INFO]) else {
            panic!("device info request must parse");
        };
        let Response::DeviceInfo(info) = handle_request(&mut lcm_name, None, None, &info_request)
        else {
            panic!("device info request must respond");
        };
        assert_eq!(
            info.as_slice(),
            &[PACKAGE_ID, DEVICE_INFO, b'R', b'e', b'f', 0]
        );

        let Some(without_name) = Request::parse(&[PACKAGE_ID, POLL]) else {
            panic!("poll without firmware id must parse");
        };
        let _ = handle_request(&mut lcm_name, None, None, &without_name);
        let Some(info_request) = Request::parse(&[PACKAGE_ID, DEVICE_INFO]) else {
            panic!("device info request must parse");
        };
        let Response::DeviceInfo(info) = handle_request(&mut lcm_name, None, None, &info_request)
        else {
            panic!("device info request must respond");
        };
        assert_eq!(
            info.as_slice(),
            &[PACKAGE_ID, DEVICE_INFO, b'R', b'e', b'f', 0]
        );

        let Some(light_request) = Request::parse(&[PACKAGE_ID, LIGHT_INFO]) else {
            panic!("light info request must parse");
        };
        let Response::LightInfo(bytes) = handle_request(&mut lcm_name, None, None, &light_request)
        else {
            panic!("light info request must respond");
        };
        assert_eq!(
            bytes,
            [PACKAGE_ID, LIGHT_INFO, 3, 50, 50, 20, 0, 0, 0, 0, 0, 0]
        );
        let Some(poll_request) = Request::parse(&[PACKAGE_ID, POLL]) else {
            panic!("empty poll request must parse");
        };
        assert!(matches!(
            handle_request(&mut lcm_name, None, None, &poll_request),
            Response::Poll(None)
        ));
        assert_eq!(POLL, 24);
        assert_eq!(LIGHT_INFO, 25);
        assert_eq!(DEVICE_INFO, 27);
    }

    #[test]
    fn device_info_empty_and_max_length_names_preserve_single_nul_terminator() {
        let mut lcm_name = [0; super::NAME_CAPACITY];
        let Some(info_request) = Request::parse(&[PACKAGE_ID, DEVICE_INFO]) else {
            panic!("device info request must parse");
        };
        let Response::DeviceInfo(empty) = handle_request(&mut lcm_name, None, None, &info_request)
        else {
            panic!("device info request must respond");
        };
        assert_eq!(empty.as_slice(), &[PACKAGE_ID, DEVICE_INFO, 0]);

        for extra_len in [19_u8, 20, 25] {
            let mut poll = [0_u8; 27];
            poll[0] = PACKAGE_ID;
            poll[1] = POLL;
            for (i, slot) in poll[2..2 + usize::from(extra_len)].iter_mut().enumerate() {
                *slot = b'A' + u8::try_from(i).expect("index fits in u8");
            }
            let Some(parsed) = Request::parse(&poll[..2 + usize::from(extra_len)]) else {
                panic!("poll request must parse");
            };
            let _ = handle_request(&mut lcm_name, None, None, &parsed);
            let Response::DeviceInfo(info) =
                handle_request(&mut lcm_name, None, None, &info_request)
            else {
                panic!("device info request must respond");
            };
            let mut expected = [0_u8; super::NAME_CAPACITY + 2];
            expected[0] = PACKAGE_ID;
            expected[1] = DEVICE_INFO;
            for (i, slot) in expected[2..2 + super::NAME_CAPACITY - 1]
                .iter_mut()
                .enumerate()
            {
                *slot = b'A' + u8::try_from(i).expect("index fits in u8");
            }
            assert_eq!(info.as_slice(), &expected);
            assert_eq!(info.as_slice()[super::NAME_CAPACITY + 1], 0);
        }

        // Defensive boundary: even if storage lacks a NUL byte, output still terminates once.
        lcm_name.fill(b'Z');
        let Response::DeviceInfo(info) = handle_request(&mut lcm_name, None, None, &info_request)
        else {
            panic!("device info request must respond");
        };
        let mut expected = [b'Z'; super::NAME_CAPACITY + 2];
        expected[0] = PACKAGE_ID;
        expected[1] = DEVICE_INFO;
        expected[super::NAME_CAPACITY + 1] = 0;
        assert_eq!(info.as_slice(), &expected);
    }

    #[test]
    fn light_info_wire_bytes_match_golden_and_round_trip_refloat_protocol() {
        let mut lcm_name = [0; super::NAME_CAPACITY];
        let Some(light_request) = Request::parse(&[PACKAGE_ID, LIGHT_INFO]) else {
            panic!("light info request must parse");
        };
        let Response::LightInfo(bytes) = handle_request(&mut lcm_name, None, None, &light_request)
        else {
            panic!("light info request must respond");
        };
        assert_eq!(bytes, [101, 25, 3, 50, 50, 20, 0, 0, 0, 0, 0, 0]);
        assert_eq!(
            refloat_protocol::LcmLightInfo::decode_app_data(&bytes),
            Ok(refloat_protocol::LcmLightInfo::External {
                brightness: super::BRIGHTNESS,
            })
        );
    }
}
