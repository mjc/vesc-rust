#![cfg(not(target_arch = "arm"))]
//! Property-based tests for `vesc-protocol` wire cursors, numeric codecs, and `FixedBuffer`.

use proptest::prelude::*;
use proptest::test_runner::TestCaseError;
use vesc_protocol::__wire_support::{
    decode_float32_auto, saturating_round_f32_to_i8, saturating_round_f32_to_i32,
    saturating_round_f32_to_u8, saturating_round_f32_to_u16, saturating_round_f32_to_u32,
};
use vesc_protocol::buffer::{
    BeReader, BeWriter, CursorError, FixedBuffer, LeReader, LeWriter, Overflow, ReadBoolError,
    append_float32_auto, float16_auto_bits, float32_auto_bits, read_float32_auto,
    saturating_round_f32_to_i16, saturating_trunc_f32_to_i16, saturating_trunc_f32_to_u8,
    saturating_trunc_f32_to_u32,
};

fn ok_or_fail<T, E: core::fmt::Debug>(res: Result<T, E>) -> Result<T, TestCaseError> {
    res.map_err(|err| TestCaseError::fail(format!("{err:?}")))
}

fn prop_config() -> ProptestConfig {
    ProptestConfig {
        cases: 192,
        failure_persistence: None,
        ..ProptestConfig::default()
    }
}

#[derive(Debug, Clone)]
enum CursorOp {
    U8(u8),
    I8(i8),
    Bool(bool),
    U16(u16),
    I16(i16),
    U32(u32),
    I32(i32),
    F32Bits(u32),
    Bytes(Vec<u8>),
}

impl CursorOp {
    fn byte_len(&self) -> usize {
        match self {
            Self::U8(_) | Self::I8(_) | Self::Bool(_) => 1,
            Self::U16(_) | Self::I16(_) => 2,
            Self::U32(_) | Self::I32(_) | Self::F32Bits(_) => 4,
            Self::Bytes(slice) => slice.len(),
        }
    }
}

fn arb_cursor_op() -> impl Strategy<Value = CursorOp> {
    prop_oneof![
        any::<u8>().prop_map(CursorOp::U8),
        any::<i8>().prop_map(CursorOp::I8),
        any::<bool>().prop_map(CursorOp::Bool),
        any::<u16>().prop_map(CursorOp::U16),
        any::<i16>().prop_map(CursorOp::I16),
        any::<u32>().prop_map(CursorOp::U32),
        any::<i32>().prop_map(CursorOp::I32),
        any::<u32>().prop_map(CursorOp::F32Bits),
        proptest::collection::vec(any::<u8>(), 0..=16).prop_map(CursorOp::Bytes),
    ]
}

fn write_be_op(writer: &mut BeWriter<'_>, op: &CursorOp) -> Result<(), CursorError> {
    match op {
        CursorOp::U8(v) => writer.write_u8(*v),
        CursorOp::I8(v) => writer.write_i8(*v),
        CursorOp::Bool(v) => writer.write_bool(*v),
        CursorOp::U16(v) => writer.write_u16(*v),
        CursorOp::I16(v) => writer.write_i16(*v),
        CursorOp::U32(v) => writer.write_u32(*v),
        CursorOp::I32(v) => writer.write_i32(*v),
        CursorOp::F32Bits(bits) => writer.write_f32(f32::from_bits(*bits)),
        CursorOp::Bytes(slice) => writer.write_bytes(slice),
    }
}

fn write_le_op(writer: &mut LeWriter<'_>, op: &CursorOp) -> Result<(), CursorError> {
    match op {
        CursorOp::U8(v) => writer.write_u8(*v),
        CursorOp::I8(v) => writer.write_i8(*v),
        CursorOp::Bool(v) => writer.write_bool(*v),
        CursorOp::U16(v) => writer.write_u16(*v),
        CursorOp::I16(v) => writer.write_i16(*v),
        CursorOp::U32(v) => writer.write_u32(*v),
        CursorOp::I32(v) => writer.write_i32(*v),
        CursorOp::F32Bits(bits) => writer.write_f32(f32::from_bits(*bits)),
        CursorOp::Bytes(slice) => writer.write_bytes(slice),
    }
}

fn check_be_read_op(reader: &mut BeReader<'_>, op: &CursorOp) -> Result<(), TestCaseError> {
    match op {
        CursorOp::U8(v) => prop_assert_eq!(reader.read_u8(), Ok(*v)),
        CursorOp::I8(v) => prop_assert_eq!(reader.read_i8(), Ok(*v)),
        CursorOp::Bool(v) => prop_assert_eq!(reader.read_bool(), Ok(*v)),
        CursorOp::U16(v) => prop_assert_eq!(reader.read_u16(), Ok(*v)),
        CursorOp::I16(v) => prop_assert_eq!(reader.read_i16(), Ok(*v)),
        CursorOp::U32(v) => prop_assert_eq!(reader.read_u32(), Ok(*v)),
        CursorOp::I32(v) => prop_assert_eq!(reader.read_i32(), Ok(*v)),
        CursorOp::F32Bits(bits) => {
            let decoded = ok_or_fail(reader.read_f32())?;
            prop_assert_eq!(decoded.to_bits(), *bits);
        }
        CursorOp::Bytes(slice) => {
            let decoded = ok_or_fail(reader.read_slice(slice.len()))?;
            prop_assert_eq!(decoded, slice.as_slice());
        }
    }
    Ok(())
}

fn check_le_read_op(reader: &mut LeReader<'_>, op: &CursorOp) -> Result<(), TestCaseError> {
    match op {
        CursorOp::U8(v) => prop_assert_eq!(reader.read_u8(), Ok(*v)),
        CursorOp::I8(v) => prop_assert_eq!(reader.read_i8(), Ok(*v)),
        CursorOp::Bool(v) => prop_assert_eq!(reader.read_bool(), Ok(*v)),
        CursorOp::U16(v) => prop_assert_eq!(reader.read_u16(), Ok(*v)),
        CursorOp::I16(v) => prop_assert_eq!(reader.read_i16(), Ok(*v)),
        CursorOp::U32(v) => prop_assert_eq!(reader.read_u32(), Ok(*v)),
        CursorOp::I32(v) => prop_assert_eq!(reader.read_i32(), Ok(*v)),
        CursorOp::F32Bits(bits) => {
            let decoded = ok_or_fail(reader.read_f32())?;
            prop_assert_eq!(decoded.to_bits(), *bits);
        }
        CursorOp::Bytes(slice) => {
            let decoded = ok_or_fail(reader.read_slice(slice.len()))?;
            prop_assert_eq!(decoded, slice.as_slice());
        }
    }
    Ok(())
}

fn decode_vesc_float16_auto(bits: u16) -> f32 {
    let sign = if (bits & 0x8000) != 0 {
        -1.0_f32
    } else {
        1.0_f32
    };
    let exp = i32::from((bits >> 10) & 0x1f);
    let mant = f32::from(bits & 0x03ff);
    if exp == 0 {
        sign * (mant / 1024.0) * 2.0_f32.powi(-14)
    } else {
        sign * (1.0 + mant / 1024.0) * 2.0_f32.powi(exp - 15)
    }
}

#[derive(Debug, Clone)]
enum FixedBufOp {
    Push(u8),
    Extend(Vec<u8>),
    ExtendFixed4(Vec<u8>),
    ExtendFixed7(Vec<u8>),
    PushU16(u16),
    PushI16(i16),
    PushU32(u32),
    PushFloat32Auto(u32),
    PushFloat16Auto(u32),
}

fn arb_fixed_buf_op() -> impl Strategy<Value = FixedBufOp> {
    prop_oneof![
        any::<u8>().prop_map(FixedBufOp::Push),
        proptest::collection::vec(any::<u8>(), 0..=12).prop_map(FixedBufOp::Extend),
        proptest::collection::vec(any::<u8>(), 0..=8).prop_map(FixedBufOp::ExtendFixed4),
        proptest::collection::vec(any::<u8>(), 0..=10).prop_map(FixedBufOp::ExtendFixed7),
        any::<u16>().prop_map(FixedBufOp::PushU16),
        any::<i16>().prop_map(FixedBufOp::PushI16),
        any::<u32>().prop_map(FixedBufOp::PushU32),
        any::<u32>().prop_map(FixedBufOp::PushFloat32Auto),
        any::<u32>().prop_map(FixedBufOp::PushFloat16Auto),
    ]
}

fn apply_fixed_buf_op<const N: usize>(
    buf: &mut FixedBuffer<N>,
    model: &mut Vec<u8>,
    op: &FixedBufOp,
) {
    match op {
        FixedBufOp::Push(byte) => {
            buf.push(*byte);
            model.push(*byte);
        }
        FixedBufOp::Extend(bytes) => {
            buf.extend(bytes);
            model.extend_from_slice(bytes);
        }
        FixedBufOp::ExtendFixed4(bytes) => {
            buf.extend_fixed::<4>(bytes);
            let copied = bytes.len().min(4);
            model.extend_from_slice(&bytes[..copied]);
            model.resize(model.len() + (4 - copied), 0);
        }
        FixedBufOp::ExtendFixed7(bytes) => {
            buf.extend_fixed::<7>(bytes);
            let copied = bytes.len().min(7);
            model.extend_from_slice(&bytes[..copied]);
            model.resize(model.len() + (7 - copied), 0);
        }
        FixedBufOp::PushU16(val) => {
            buf.push_u16(*val);
            model.extend_from_slice(&val.to_be_bytes());
        }
        FixedBufOp::PushI16(val) => {
            buf.push_i16(*val);
            model.extend_from_slice(&val.to_be_bytes());
        }
        FixedBufOp::PushU32(val) => {
            buf.push_u32(*val);
            model.extend_from_slice(&val.to_be_bytes());
        }
        FixedBufOp::PushFloat32Auto(bits) => {
            let val = f32::from_bits(*bits);
            buf.push_float32_auto(val);
            model.extend_from_slice(&float32_auto_bits(val).to_be_bytes());
        }
        FixedBufOp::PushFloat16Auto(bits) => {
            let val = f32::from_bits(*bits);
            buf.push_float16_auto(val);
            model.extend_from_slice(&float16_auto_bits(val).to_be_bytes());
        }
    }
}

fn check_fixed_buffer_model<const N: usize>(ops: &[FixedBufOp]) -> Result<(), TestCaseError> {
    let mut buf = FixedBuffer::<N>::new();
    let mut model = Vec::new();

    for op in ops {
        apply_fixed_buf_op(&mut buf, &mut model, op);
        let stored = model.len().min(N);
        prop_assert_eq!(buf.stored_len(), stored);
        prop_assert_eq!(buf.attempted_len(), model.len());
        prop_assert_eq!(buf.len(), model.len());
        prop_assert_eq!(buf.is_empty(), model.is_empty());
        prop_assert_eq!(buf.is_overflowed(), model.len() > N);
        prop_assert_eq!(buf.remaining(), N.saturating_sub(stored));
        prop_assert_eq!(buf.as_bytes(), &model[..stored]);

        if model.len() <= N {
            prop_assert_eq!(buf.finish(), Ok(model.as_slice()));
        } else {
            prop_assert_eq!(
                buf.finish(),
                Err(Overflow {
                    capacity: N,
                    stored_len: N,
                    attempted_len: model.len(),
                })
            );
        }
    }
    Ok(())
}

fn assert_finite_monotone<T: Ord + core::fmt::Debug>(
    a: f32,
    b: f32,
    conv: fn(f32) -> T,
    name: &str,
) -> Result<(), TestCaseError> {
    if a.is_finite() && b.is_finite() {
        let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
        let cv_lo = conv(lo);
        let cv_hi = conv(hi);
        prop_assert!(
            cv_lo <= cv_hi,
            "{name} not monotone: f({lo})={cv_lo:?} > f({hi})={cv_hi:?}"
        );
    }
    Ok(())
}

proptest! {
    #![proptest_config(prop_config())]

    #[test]
    fn be_and_le_cursors_round_trip_arbitrary_op_sequences(
        ops in proptest::collection::vec(arb_cursor_op(), 0..=24),
        extra_tail in 0_usize..=8,
    ) {
        let total_len: usize = ops.iter().map(CursorOp::byte_len).sum();
        let mut be_buf = vec![0x5a_u8; total_len + extra_tail];
        let mut le_buf = vec![0xa5_u8; total_len + extra_tail];

        {
            let mut be_writer = BeWriter::new(&mut be_buf);
            let mut le_writer = LeWriter::new(&mut le_buf);
            for op in &ops {
                ok_or_fail(write_be_op(&mut be_writer, op))?;
                ok_or_fail(write_le_op(&mut le_writer, op))?;
            }
            prop_assert_eq!(be_writer.written(), total_len);
            prop_assert_eq!(be_writer.remaining(), extra_tail);
            prop_assert_eq!(be_writer.is_empty(), extra_tail == 0);
            prop_assert_eq!(le_writer.written(), total_len);
            prop_assert_eq!(le_writer.remaining(), extra_tail);
            prop_assert_eq!(le_writer.is_empty(), extra_tail == 0);
        }

        prop_assert!(be_buf[total_len..].iter().all(|&b| b == 0x5a));
        prop_assert!(le_buf[total_len..].iter().all(|&b| b == 0xa5));

        let mut be_reader = BeReader::new(&be_buf[..total_len]);
        let mut le_reader = LeReader::new(&le_buf[..total_len]);
        for op in &ops {
            check_be_read_op(&mut be_reader, op)?;
            check_le_read_op(&mut le_reader, op)?;
        }
        prop_assert!(be_reader.is_empty());
        prop_assert_eq!(be_reader.remaining(), 0);
        prop_assert!(le_reader.is_empty());
        prop_assert_eq!(le_reader.remaining(), 0);
    }

    #[test]
    fn short_buffer_writes_fail_without_panic_or_partial_mutation(
        op in arb_cursor_op().prop_filter("non-empty op", |op| op.byte_len() > 0),
        short_ratio in 0_usize..100,
        fill in any::<u8>(),
    ) {
        let needed = op.byte_len();
        let cap = short_ratio % needed;

        let mut be_buf = vec![fill; cap];
        let mut le_buf = vec![fill; cap];
        let mut be_writer = BeWriter::new(&mut be_buf);
        let mut le_writer = LeWriter::new(&mut le_buf);

        prop_assert_eq!(write_be_op(&mut be_writer, &op), Err(CursorError::new(cap, needed)));
        prop_assert_eq!(be_writer.written(), 0);
        prop_assert_eq!(be_writer.remaining(), cap);
        prop_assert_eq!(write_le_op(&mut le_writer, &op), Err(CursorError::new(cap, needed)));
        prop_assert_eq!(le_writer.written(), 0);
        prop_assert_eq!(le_writer.remaining(), cap);

        prop_assert!(be_buf.iter().all(|&b| b == fill));
        prop_assert!(le_buf.iter().all(|&b| b == fill));
    }

    #[test]
    fn arbitrary_byte_reads_never_panic_and_track_remaining(
        bytes in proptest::collection::vec(any::<u8>(), 0..=64),
        op_kinds in proptest::collection::vec(0_u8..12, 0..=32),
        slice_len in 0_usize..=80,
    ) {
        let mut be_reader = BeReader::new(&bytes);
        let mut le_reader = LeReader::new(&bytes);

        for kind in op_kinds {
            let be_before = be_reader.remaining();
            match kind {
                0 => {
                    let _ = be_reader.read_u8();
                }
                1 => {
                    let _ = be_reader.read_i8();
                }
                2 => {
                    let res = be_reader.read_bool();
                    if let Err(ReadBoolError::Eof(err)) = res {
                        prop_assert_eq!(err.remaining(), 0);
                    }
                }
                3 => {
                    let _ = be_reader.read_u16();
                }
                4 => {
                    let _ = be_reader.read_i16();
                }
                5 => {
                    let _ = be_reader.read_u32();
                }
                6 => {
                    let _ = be_reader.read_i32();
                }
                7 => {
                    let _ = be_reader.read_u64();
                }
                8 => {
                    let _ = be_reader.read_i64();
                }
                9 => {
                    let _ = be_reader.read_f32();
                }
                10 => {
                    let _ = be_reader.read_float32_auto();
                }
                _ => {
                    let _ = be_reader.read_slice(slice_len);
                }
            }
            prop_assert!(be_reader.remaining() <= be_before);

            let le_before = le_reader.remaining();
            match kind {
                0 => {
                    let _ = le_reader.read_u8();
                }
                1 => {
                    let _ = le_reader.read_i8();
                }
                2 => {
                    let res = le_reader.read_bool();
                    if let Err(ReadBoolError::Eof(err)) = res {
                        prop_assert_eq!(err.remaining(), 0);
                    }
                }
                3 => {
                    let _ = le_reader.read_u16();
                }
                4 => {
                    let _ = le_reader.read_i16();
                }
                5 => {
                    let _ = le_reader.read_u32();
                }
                6 => {
                    let _ = le_reader.read_i32();
                }
                7 => {
                    let _ = le_reader.read_u64();
                }
                8 => {
                    let _ = le_reader.read_i64();
                }
                9 => {
                    let _ = le_reader.read_f32();
                }
                _ => {
                    let _ = le_reader.read_slice(slice_len);
                }
            }
            prop_assert!(le_reader.remaining() <= le_before);
        }
    }

    #[test]
    fn float32_auto_and_float16_auto_round_trip_bounds_and_non_finite_safety(bits in any::<u32>()) {
        let value = f32::from_bits(bits);

        // float32_auto_bits + decoders
        let encoded32 = float32_auto_bits(value);
        let mut wire32 = [0_u8; 4];
        let mut write_idx = 0;
        prop_assert_eq!(append_float32_auto(&mut wire32, &mut write_idx, value), Some(()));
        prop_assert_eq!(write_idx, 4);
        prop_assert_eq!(wire32, encoded32.to_be_bytes());

        let mut read_idx = 0;
        let dec_read = read_float32_auto(&wire32, &mut read_idx);
        prop_assert_eq!(read_idx, 4);
        let dec_support = decode_float32_auto(wire32);
        let dec_be = ok_or_fail(BeReader::new(&wire32).read_float32_auto())?;

        prop_assert_eq!(dec_read.map(f32::to_bits), Some(encoded32));
        prop_assert_eq!(dec_support.to_bits(), encoded32);
        prop_assert_eq!(dec_be.to_bits(), encoded32);

        if value.is_finite() {
            if value.abs() < 1.5e-38_f32 {
                prop_assert_eq!(encoded32, 0.0_f32.to_bits());
                prop_assert!((dec_support - value).abs() < 1.5e-38_f32);
            } else {
                prop_assert_eq!(encoded32, value.to_bits());
            }
        } else if value.is_infinite() {
            let expected = if value.is_sign_positive() {
                f32::MAX.to_bits()
            } else {
                (-f32::MAX).to_bits()
            };
            prop_assert_eq!(encoded32, expected);
        } else {
            prop_assert_eq!(encoded32, 0);
        }

        // Zero and negative-zero exact checks
        prop_assert_eq!(float32_auto_bits(0.0_f32), 0);
        prop_assert_eq!(float32_auto_bits(-0.0_f32), 0);
        prop_assert_eq!(float16_auto_bits(0.0_f32), 0x0000);
        prop_assert_eq!(float16_auto_bits(-0.0_f32), 0x8000);
        prop_assert_eq!(float16_auto_bits(f32::INFINITY), 0x7fff);
        prop_assert_eq!(float16_auto_bits(f32::NEG_INFINITY), 0xffff);

        // float16_auto_bits: never panics on any bit pattern, bounded error in representable range
        let encoded16 = float16_auto_bits(value);
        let decoded16 = decode_vesc_float16_auto(encoded16);
        if value.is_finite() {
            if value.abs() <= 131_008.0_f32 {
                let bound = value.abs() * (1.0_f32 / 1024.0_f32) + 6.0e-8_f32;
                prop_assert!(
                    (decoded16 - value).abs() <= bound,
                    "value={value} encoded16=0x{encoded16:04x} decoded16={decoded16} bound={bound}"
                );
            } else if value.is_sign_positive() {
                prop_assert_eq!(encoded16, 0x7fff);
            } else {
                prop_assert_eq!(encoded16, 0xffff);
            }
        }
    }

    #[test]
    fn saturating_conversions_are_monotone_saturate_and_map_nan_to_zero(
        bits_a in any::<u32>(),
        bits_b in any::<u32>(),
    ) {
        let a = f32::from_bits(bits_a);
        let b = f32::from_bits(bits_b);

        // NaN -> 0
        prop_assert_eq!(saturating_trunc_f32_to_u32(f32::NAN), 0);
        prop_assert_eq!(saturating_trunc_f32_to_u8(f32::NAN), 0);
        prop_assert_eq!(saturating_trunc_f32_to_i16(f32::NAN), 0);
        prop_assert_eq!(saturating_round_f32_to_i16(f32::NAN), 0);
        prop_assert_eq!(saturating_round_f32_to_i8(f32::NAN), 0);
        prop_assert_eq!(saturating_round_f32_to_u8(f32::NAN), 0);
        prop_assert_eq!(saturating_round_f32_to_u16(f32::NAN), 0);
        prop_assert_eq!(saturating_round_f32_to_i32(f32::NAN), 0);
        prop_assert_eq!(saturating_round_f32_to_u32(f32::NAN), 0);

        // Monotonicity on finite inputs
        assert_finite_monotone(a, b, saturating_trunc_f32_to_u32, "trunc_u32")?;
        assert_finite_monotone(a, b, saturating_trunc_f32_to_u8, "trunc_u8")?;
        assert_finite_monotone(a, b, saturating_trunc_f32_to_i16, "trunc_i16")?;
        assert_finite_monotone(a, b, saturating_round_f32_to_i16, "round_i16")?;
        assert_finite_monotone(a, b, saturating_round_f32_to_i8, "round_i8")?;
        assert_finite_monotone(a, b, saturating_round_f32_to_u8, "round_u8")?;
        assert_finite_monotone(a, b, saturating_round_f32_to_u16, "round_u16")?;
        assert_finite_monotone(a, b, saturating_round_f32_to_i32, "round_i32")?;
        assert_finite_monotone(a, b, saturating_round_f32_to_u32, "round_u32")?;

        // Saturation outside representable bounds (including ±Inf)
        if !a.is_nan() {
            if a <= 0.0 {
                prop_assert_eq!(saturating_trunc_f32_to_u32(a), u32::MIN);
                prop_assert_eq!(saturating_trunc_f32_to_u8(a), u8::MIN);
                prop_assert_eq!(saturating_round_f32_to_u8(a), u8::MIN);
                prop_assert_eq!(saturating_round_f32_to_u16(a), u16::MIN);
                prop_assert_eq!(saturating_round_f32_to_u32(a), u32::MIN);
            }
            if a >= 255.5 {
                prop_assert_eq!(saturating_trunc_f32_to_u8(a), u8::MAX);
                prop_assert_eq!(saturating_round_f32_to_u8(a), u8::MAX);
            }
            if a >= 65_535.5 {
                prop_assert_eq!(saturating_round_f32_to_u16(a), u16::MAX);
            }
            if a >= 4_294_967_296.0 {
                prop_assert_eq!(saturating_trunc_f32_to_u32(a), u32::MAX);
                prop_assert_eq!(saturating_round_f32_to_u32(a), u32::MAX);
            }
            if a <= -127.5 {
                prop_assert_eq!(saturating_round_f32_to_i8(a), i8::MIN);
            }
            if a >= 127.5 {
                prop_assert_eq!(saturating_round_f32_to_i8(a), i8::MAX);
            }
            if a <= -32_768.0 {
                prop_assert_eq!(saturating_trunc_f32_to_i16(a), i16::MIN);
                prop_assert_eq!(saturating_round_f32_to_i16(a), i16::MIN);
            }
            if a >= 32_767.5 {
                prop_assert_eq!(saturating_trunc_f32_to_i16(a), i16::MAX);
                prop_assert_eq!(saturating_round_f32_to_i16(a), i16::MAX);
            }
            if a <= -2_147_483_648.0 {
                prop_assert_eq!(saturating_round_f32_to_i32(a), i32::MIN);
            }
            if a >= 2_147_483_648.0 {
                prop_assert_eq!(saturating_round_f32_to_i32(a), i32::MAX);
            }
        }
    }

    #[test]
    fn fixed_buffer_matches_vec_model_across_capacities(
        ops in proptest::collection::vec(arb_fixed_buf_op(), 0..=20),
    ) {
        check_fixed_buffer_model::<0>(&ops)?;
        check_fixed_buffer_model::<1>(&ops)?;
        check_fixed_buffer_model::<8>(&ops)?;
        check_fixed_buffer_model::<32>(&ops)?;
        check_fixed_buffer_model::<64>(&ops)?;
    }
}
