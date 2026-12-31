//! Cortex-M0 link smoke binary exercising the portable integer and wire surface
//! of `vesc-leds`, `vesc-math`, `vesc-units`, `vesc-protocol`, and `refloat-protocol`.
//!
//! Linked with `link.ld` on `thumbv6m-none-eabi` under release LTO so the linker
//! itself enforces the 16 KiB flash ceiling and rejects `__aeabi_*` division,
//! 64-bit multiply, and soft-float libcalls across real monomorphized generics.

#![cfg_attr(target_os = "none", no_std)]
#![cfg_attr(target_os = "none", no_main)]

use core::hint::black_box;
use core::time::Duration;

use refloat_protocol::info::{InfoReply, decode_info_body};
use refloat_protocol::lcm::{
    ChargingState, LcmPollReply, decode_lcm_poll_body, encode_lcm_poll_reply,
};
use vesc_leds::{Color, Gauge, Grb, LedStrip, Pattern, Ws2812};
use vesc_math::{
    By, DivConst, FixedRingIndex, floor, fmod, round, scale_ratio_floor, scale_ratio_round,
    scale_u8, slew_toward_i8, sqrt,
};
use vesc_protocol::crc::{crc16, crc32_ieee};
use vesc_protocol::short_frame::{parse_short_frame, seal_short_frame};
use vesc_protocol::telemetry::{decode_imu_roll_pitch, decode_values_view};
use vesc_units::{
    CentiampCurrent, DeciampCurrent, DecivoltVoltage, MilliohmResistance, TickDuration,
};

fn exercise(seed: u32) -> u32 {
    let b = seed.to_le_bytes()[0];
    let (q8, _) = b.div_rem_const::<10>();
    exercise_math_and_units(seed)
        .wrapping_add(exercise_protocols(b, q8))
        .wrapping_add(exercise_leds(b))
}

fn exercise_leds(phase: u8) -> u32 {
    // Observe every wire byte without requiring a board-specific output pin.
    struct Checksum(u16);
    impl LedStrip for Checksum {
        type Error = core::convert::Infallible;

        fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), Self::Error> {
            self.0 = crc16(bytes);
            Ok(())
        }
    }

    let scene = Gauge::from_percent(phase, 10, Color::CYAN).brightness(51);
    let mut output = Checksum(0);
    let mut scratch = [0; 30];
    match output
        .buffered(&mut scratch)
        .write_pattern::<Grb>(&scene, 10, phase)
    {
        Ok(()) => u32::from(output.0),
        Err(_) => 0,
    }
}

fn exercise_math_and_units(seed: u32) -> u32 {
    let b = seed.to_le_bytes()[0];
    let h = u16::from_le_bytes([b, seed.to_le_bytes()[1]]);
    let signed = i32::from_le_bytes(seed.to_le_bytes());

    // vesc-math: constant division (MulShift, Split, MulHi), bounded ratios, fixed-point, ring
    let (q8, r8) = b.div_rem_const::<10>();
    let q16 = h.div_ceil_const::<10>();
    let mut acc = u32::from(q8)
        .wrapping_add(u32::from(r8))
        .wrapping_add(u32::from(q16))
        .wrapping_add(seed / By::<3>)
        .wrapping_add(seed / By::<18>)
        .wrapping_add(seed / By::<43>)
        .wrapping_add(seed / By::<10_000>)
        .wrapping_add(seed / By::<65_537>)
        .wrapping_add(seed / By::<1_000_003>)
        .wrapping_add(scale_ratio_floor::<180, 10_000, 5_000>(seed))
        .wrapping_add(scale_ratio_round::<1, 3, 1_000>(seed))
        .wrapping_add(scale_ratio_floor::<2_000, 10_000, 3_000_000>(seed))
        .wrapping_add(scale_ratio_floor::<1, 10, 1_000>(u32::from(h)))
        .wrapping_add(u32::from(scale_u8(b, q8)))
        .wrapping_add(u32::from(
            slew_toward_i8(i8::from_le_bytes([b]), 100, 7).unsigned_abs(),
        ));

    let mut ring = FixedRingIndex::<4>::default();
    let mut slots = [0_u8; 4];
    let f = f32::from_bits(seed);
    let m = f32::from_bits(seed.rotate_left(13) | 1);
    acc = acc
        .wrapping_add(u32::from(ring.replace_and_advance(&mut slots, b)))
        .wrapping_add(floor(f).to_bits())
        .wrapping_add(round(f).to_bits())
        .wrapping_add(fmod(f, m).to_bits())
        .wrapping_add(sqrt(f).to_bits());

    // vesc-units: integer electrical units + TickDuration
    let current = CentiampCurrent::from_centiamps(signed);
    let resistance = MilliohmResistance::from_milliohms(h);
    let sag_floor = current
        .clamped_to::<5_000>()
        .voltage_drop_floor::<180>()
        .clamp(
            DecivoltVoltage::from_decivolts(-150),
            DecivoltVoltage::from_decivolts(150),
        );
    let sag_round = current.clamped_to::<5_000>().voltage_drop_round::<220>();
    let sag_dyn = (current * resistance).saturating_add(current.voltage_drop_round_by(resistance));
    let pack = DecivoltVoltage::from_decivolts(504)
        .saturating_add(sag_floor)
        .saturating_sub(sag_round)
        .saturating_add(sag_dyn);
    let deci = current.as_deciamps_floor();
    let back_ca = DeciampCurrent::from_deciamps(deci.as_deciamps()).as_centiamps();
    let ticks = TickDuration::from_ticks(seed);
    let dur = Duration::from(ticks);
    let round_trip = TickDuration::checked_from_duration(dur).unwrap_or(TickDuration::ZERO);
    acc.wrapping_add(u32::from(pack.as_decivolts().unsigned_abs()))
        .wrapping_add(back_ca.as_centiamps().unsigned_abs())
        .wrapping_add(ticks.as_millis())
        .wrapping_add(round_trip.as_ticks())
}

fn exercise_protocols(b: u8, q8: u8) -> u32 {
    let mut acc = 0_u32;

    // vesc-protocol: telemetry view, IMU integer decode, short framing, CRC-16/32
    let mut raw_values = [0_u8; 54];
    raw_values[0] = 4;
    raw_values[27] = 1;
    raw_values[28] = 248;
    if let Some(view) = decode_values_view(black_box(&raw_values)) {
        acc = acc
            .wrapping_add(u32::from(view.duty_percent()))
            .wrapping_add(u32::from(view.voltage().as_decivolts().unsigned_abs()))
            .wrapping_add(view.motor_current().as_centiamps().unsigned_abs());
    }
    let imu_reply = black_box([65_u8, 0, 3, 0, 0, 0, 0, 0, 0, 0, 0]);
    if let Some(imu) = decode_imu_roll_pitch(&imu_reply) {
        acc = acc.wrapping_add(u32::from(imu.roll_degrees.unsigned_abs()));
    }
    let mut frame = [0_u8; 8];
    frame[2] = 4;
    frame[3] = b;
    frame[4] = q8;
    if seal_short_frame(&mut frame)
        && let Some(payload) = parse_short_frame(black_box(&frame))
    {
        acc = acc
            .wrapping_add(u32::from(crc16(payload)))
            .wrapping_add(crc32_ieee(payload));
    }

    // refloat-protocol: info v1 decode (uses div_rem_const_u8::<10>) + LCM poll decode/encode
    let info_v1 = black_box([b, 0_u8]);
    if let Ok(InfoReply::V1(info)) = decode_info_body(&info_v1) {
        acc = acc
            .wrapping_add(u32::from(info.major))
            .wrapping_add(u32::from(info.minor));
    }
    let poll_body = black_box([0_u8, 0, 50, 0, 10, 0, 5, 1, 248]);
    let mut reply_buf = [0_u8; 20];
    if let Ok(reply) = decode_lcm_poll_body(&poll_body) {
        if let LcmPollReply::Active(sample) = reply {
            acc = acc.wrapping_add(u32::from(
                sample
                    .voltage()
                    .as_decivolt_voltage()
                    .as_decivolts()
                    .unsigned_abs(),
            ));
        }
        if let Ok(len) = encode_lcm_poll_reply(&reply, &mut reply_buf) {
            acc = acc.wrapping_add(u32::try_from(len).unwrap_or(0));
        }
    }
    let charging = black_box(ChargingState {
        active: true,
        decivolts: 504,
        deciamps: 25,
    });
    acc = acc
        .wrapping_add(u32::from(charging.voltage().as_decivolts().unsigned_abs()))
        .wrapping_add(u32::from(charging.current().as_deciamps().unsigned_abs()));

    acc
}

#[cfg(target_os = "none")]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo<'_>) -> ! {
    loop {}
}

/// Bare-metal Cortex-M0 link smoke entry point.
#[cfg(target_os = "none")]
#[unsafe(no_mangle)]
pub extern "C" fn _start() -> ! {
    let result = exercise(black_box(0x1234_5678));
    let _ = black_box(result);
    loop {}
}

#[cfg(not(target_os = "none"))]
fn main() {
    let _ = black_box(exercise(black_box(0x1234_5678)));
}
