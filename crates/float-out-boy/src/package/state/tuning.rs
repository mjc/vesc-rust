use super::config_storage::NormalConfigTarget;
use super::{FloatOutBoyBeeperAlert, FloatOutBoyPackageState};
use crate::config::{ConfigWireSlot, FloatOutBoyConfig, config_wire_slot};
use vescpkg_rs::SystemInstant;

macro_rules! wire_slot {
    ($offset:literal) => {{
        const SLOT: ConfigWireSlot = config_wire_slot($offset);
        SLOT
    }};
}

#[derive(Clone, Copy)]
enum ScaleKind {
    Set,
    NzOffset,
    SkipZero,
}

#[derive(Clone, Copy)]
struct ScaledSpec {
    slot: ConfigWireSlot,
    bit: u8,
    mask: u8,
    // All legacy scales are multiples of ten, checked when the table is built.
    scale_tens: u8,
    add: i16,
    kind: ScaleKind,
}

// Each table is consumed in wire order. Its width must match the parsed
// block at the call site, and every source byte must exist in that block.
struct ScaledTable<const WIDTH: usize>(&'static [ScaledSpec]);

impl<const WIDTH: usize> ScaledTable<WIDTH> {
    const fn new(specs: &'static [ScaledSpec]) -> Self {
        assert!(WIDTH <= 32); // Source bit offsets fit in a byte.
        let mut remaining = specs;
        let mut previous = 0;
        while let [spec, rest @ ..] = remaining {
            let index = spec.bit / 8;
            assert!(index >= previous && index < WIDTH.to_le_bytes()[0]);
            previous = index;
            remaining = rest;
        }
        Self(specs)
    }
}

macro_rules! scaled_specs {
    ($($kind:ident($field:expr, $idx:expr, $shift:expr, $mask:expr, $scale:expr, $offset:expr)),* $(,)?) => {{
        const SPECS: &[ScaledSpec] = &[$(ScaledSpec {
            slot: {
                let slot = config_wire_slot($field);
                assert!(!slot.is_byte_wide());
                assert!(!slot.is_u16() || $offset >= 0);
                assert!($shift < 8);
                slot
            },
            bit: $idx * 8 + $shift,
            mask: $mask,
            scale_tens: {
                let scale: u16 = $scale;
                let [tens, high] = (scale / 10).to_le_bytes();
                assert!(scale % 10 == 0 && high == 0);
                tens
            },
            add: $offset,
            kind: ScaleKind::$kind,
        }),*];
        ScaledTable::new(SPECS)
    }};
}

macro_rules! full_res_rules {
    ($($kind:ident($field:expr, $min:expr, $max:expr)),* $(,)?) => {
        [$(FullResRule::$kind(config_wire_slot($field), $min, $max)),*]
    };
}

impl FloatOutBoyConfig {
    fn set_scaled(&mut self, target: ConfigWireSlot, byte: u8, scale: i16, add: i16) {
        let raw = i16::from(byte).saturating_mul(scale).saturating_add(add);
        self.set_slot_raw(target, raw.cast_unsigned());
    }

    #[expect(
        clippy::inline_always,
        reason = "Inlining the width check removes two ARM thunks and saves 16 bytes"
    )]
    #[inline(always)]
    fn apply_scaled<const WIDTH: usize>(
        &mut self,
        payload: &[u8; WIDTH],
        table: &ScaledTable<WIDTH>,
    ) {
        self.apply_in_wire_order(payload, table.0);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn apply_in_wire_order(&mut self, payload: &[u8], mut specs: &[ScaledSpec]) {
        for (index, &byte) in payload.iter().enumerate() {
            while let [spec, rest @ ..] = specs
                && usize::from(spec.bit / 8) == index
            {
                specs = rest;
                let value = (byte >> (spec.bit % 8)) & spec.mask;
                let add = match spec.kind {
                    ScaleKind::Set => spec.add,
                    ScaleKind::NzOffset => {
                        if value == 0 {
                            0
                        } else {
                            spec.add
                        }
                    }
                    ScaleKind::SkipZero => {
                        if value == 0 {
                            continue;
                        }
                        spec.add
                    }
                };
                self.set_scaled(
                    spec.slot,
                    value,
                    i16::from(spec.scale_tens).saturating_mul(10),
                    add,
                );
            }
        }
        debug_assert!(specs.is_empty());
    }

    fn set_booster(&mut self, angles: u8, current: u8, brake: bool) {
        let (angle, ramp, amps) = if brake {
            (wire_slot!(129), wire_slot!(131), wire_slot!(133))
        } else {
            (wire_slot!(123), wire_slot!(125), wire_slot!(127))
        };
        self.set_scaled(angle, angles & 0x0f, 100, 500);
        self.set_scaled(ramp, angles >> 4, 100, 200);
        let current = current & 0x0f;
        self.set_scaled(amps, current, 200, if current == 0 { 0 } else { 800 });
    }
}

const PRIMARY_RUNTIME_SPECS: ScaledTable<12> = scaled_specs![
    // mode(field, idx, shift, mask, scale, offset)
    Set(4, 0, 0, 0x0f, 10, 150),
    Set(6, 0, 4, 0x0f, 10, 0),
    NzOffset(121, 1, 4, 0x0f, 10, 190),
    Set(143, 3, 4, 0x0f, 100, 0),
    Set(145, 4, 0, 0x03, 100, 200),
    Set(149, 4, 2, 0x03, 500, 1_000),
    Set(10, 4, 4, 0x0f, 1_000, 15_000),
    NzOffset(156, 5, 0, 0x0f, 100, 500),
    NzOffset(158, 5, 4, 0x0f, 100, 500),
    Set(166, 7, 0, 0x0f, 100, 500),
    Set(168, 8, 4, 0x0f, 200, 1_000),
    Set(172, 9, 0, 0x0f, 100, 500),
    Set(174, 9, 4, 0x0f, 100, 500),
    Set(176, 10, 0, 0x0f, 100, 0),
    Set(178, 10, 4, 0x0f, 1_000, 0),
];

const ATR_FILTER_LIMIT_SPECS: ScaledTable<12> =
    scaled_specs![Set(24, 7, 4, 0x03, 100, 300), Set(26, 7, 6, 0x03, 100, 200),];

const TORQUE_RUNTIME_SPECS: ScaledTable<4> = scaled_specs![
    Set(160, 0, 0, 0x0f, 50, 0),
    Set(162, 0, 4, 0x0f, 50, 0),
    Set(139, 1, 0, 0x0f, 30, 0),
    Set(141, 1, 4, 0x0f, 30, 0),
    Set(137, 2, 0, 0x0f, 50, 0),
    Set(135, 2, 4, 0x0f, 100, 1_500),
    Set(36, 3, 4, 0x0f, 100, 300),
];

const BRAKE_RUNTIME_SPECS: ScaledTable<1> =
    scaled_specs![Set(14, 0, 0, 0x0f, 10, 10), Set(16, 0, 4, 0x0f, 10, 0),];

const EXTENDED_RUNTIME_SPECS: ScaledTable<2> = scaled_specs![
    SkipZero(12, 0, 0, 0x0f, 1_000, 10_000),
    SkipZero(147, 0, 4, 0x0f, 100, 0),
];

const ATR_SPEED_OVERRIDE_SPECS: ScaledTable<2> =
    scaled_specs![Set(24, 1, 0, 0x0f, 200, 0), Set(26, 1, 4, 0x0f, 200, 0),];

const TILT_SPECS: ScaledTable<5> = scaled_specs![
    SkipZero(84, 1, 0, 0xff, 10, 0),
    Set(64, 3, 0, 0xff, 10, 0),
    Set(66, 4, 0, 0xff, 10, 0),
];

const OTHER_FLAG_FIELDS: [(ConfigWireSlot, u8); 7] = [
    (wire_slot!(248), 0x02),
    (wire_slot!(63), 0x04),
    (wire_slot!(59), 0x08),
    (wire_slot!(62), 0x10),
    (wire_slot!(117), 0x20),
    (wire_slot!(115), 0x40),
    (wire_slot!(116), 0x80),
];

const OTHER_SPECS: ScaledTable<12> = scaled_specs![
    Set(112, 1, 0, 0xff, 100, 0),
    Set(108, 2, 0, 0xff, 10, 0),
    Set(110, 3, 0, 0xff, 100, 0),
    Set(119, 4, 0, 0xff, 50, 0),
];

const OTHER_TILTBACK_SPECS: ScaledTable<12> = scaled_specs![
    SkipZero(97, 7, 0, 0xff, 10, 0),
    Set(89, 8, 0, 0xff, 100, 0),
    Set(91, 9, 0, 0xff, 10, 0),
    Set(95, 11, 0, 0xff, 100, 0),
];

const SMOOTHING_FIELDS: [ConfigWireSlot; 7] = [
    wire_slot!(18),
    wire_slot!(20),
    wire_slot!(22),
    wire_slot!(28),
    wire_slot!(30),
    wire_slot!(32),
    wire_slot!(38),
];

const FULL_RES_RUNTIME_TUNE_OFFSET: usize = 26;
const FULL_RES_RUNTIME_TUNE_FIELD_COUNT: usize = 34;
#[cfg(test)]
const FULL_RES_RUNTIME_TUNE_LEN: usize =
    FULL_RES_RUNTIME_TUNE_OFFSET + FULL_RES_RUNTIME_TUNE_FIELD_COUNT * 2;

#[derive(Clone, Copy)]
struct FullResRule {
    slot: ConfigWireSlot,
    min: u16,
    max: u16,
}

impl FullResRule {
    const fn i16(slot: ConfigWireSlot, min: i16, max: i16) -> Self {
        assert!(min <= max && !slot.is_u16() && !slot.is_byte_wide());
        Self {
            slot,
            min: min.cast_unsigned(),
            max: max.cast_unsigned(),
        }
    }

    const fn u16(slot: ConfigWireSlot, min: u16, max: u16) -> Self {
        assert!(min <= max && slot.is_u16());
        Self { slot, min, max }
    }

    const fn u8(slot: ConfigWireSlot, min: u8, max: u8) -> Self {
        assert!(min <= max && slot.is_byte_wide());
        Self {
            slot,
            min: u16::from_le_bytes([min, 0]),
            max: u16::from_le_bytes([max, 0]),
        }
    }

    fn apply(self, config: &mut FloatOutBoyConfig, raw: [u8; 2]) {
        // The checked slot already identifies the signedness of the wire field.
        let value = if self.slot.is_u16() || self.slot.is_byte_wide() {
            u16::from_be_bytes(raw).max(self.min).min(self.max)
        } else {
            i16::from_be_bytes(raw)
                .max(self.min.cast_signed())
                .min(self.max.cast_signed())
                .cast_unsigned()
        };
        config.set_slot_raw(self.slot, value);
    }
}

const FULL_RES_RUNTIME_RULES: [FullResRule; FULL_RES_RUNTIME_TUNE_FIELD_COUNT] = full_res_rules![
    i16(4, 0, 600),
    i16(6, 0, 300),
    i16(8, 0, 30_000),
    i16(121, 0, 5_000),
    i16(10, 2_000, 30_000),
    i16(12, 0, 30_000),
    i16(14, 20, 300),
    i16(16, 0, 300),
    i16(139, 0, 1_000),
    i16(141, 0, 1_000),
    i16(135, 0, 10_000),
    i16(137, 0, 3_000),
    i16(34, 0, 10_000),
    i16(36, 0, 10_000),
    i16(143, -3_000, 3_000),
    i16(145, 0, 3_000),
    u16(149, 100, 10_000),
    u16(151, 0, 10_000),
    u16(153, 100, 50_000),
    u8(155, 50, 180),
    i16(147, 0, 4_500),
    i16(156, 0, 3_500),
    i16(158, 0, 3_500),
    i16(160, 0, 500),
    i16(162, 0, 500),
    i16(164, -10_000, 10_000),
    i16(166, 0, 3_000),
    i16(24, 0, 10_000),
    i16(26, 0, 10_000),
    i16(168, 1_000, 4_000),
    i16(172, 500, 3_000),
    i16(174, 400, 3_000),
    i16(176, 0, 2_000),
    i16(178, 1_000, 5_000),
];

type FullResTune = [[u8; 2]; FULL_RES_RUNTIME_TUNE_FIELD_COUNT];

fn edit_runtime_tune(config: &mut FloatOutBoyConfig, tune: RuntimeTune<'_>) {
    if let Some(head) = tune.primary {
        config.apply_scaled(head, &PRIMARY_RUNTIME_SPECS);
        config.set_booster(head[2], head[3], false);
        let ki = head[1] & 0x0f;
        config.set_scaled(
            wire_slot!(8),
            ki.saturating_sub(1),
            1_000,
            if ki == 1 { 500 } else { 0 },
        );
        let boost = head[6];
        // Low nibble == 0 selects a positive boost scale.
        let scale = if boost.trailing_zeros() >= 4 {
            500
        } else {
            -500
        };
        config.set_scaled(wire_slot!(164), boost >> 4, scale, 0);
        if head[7] >> 4 != 0 {
            config.apply_scaled(head, &ATR_FILTER_LIMIT_SPECS);
        }
    }
    if let Some(torque) = tune.torque {
        config.apply_scaled(torque, &TORQUE_RUNTIME_SPECS);
        let on_off = torque[3];
        let (mul, add) = if tune.extended.is_some() {
            (100, 300)
        } else {
            (50, 0)
        };
        config.set_scaled(wire_slot!(34), on_off & 0x0f, mul, add);
    }
    if let Some(brake) = tune.brake {
        config.apply_scaled(brake, &BRAKE_RUNTIME_SPECS);
    }
    if let Some(extended) = tune.extended {
        config.apply_scaled(extended, &EXTENDED_RUNTIME_SPECS);
        let atr_speeds = extended[1];
        if atr_speeds & 0x0f > 0 && atr_speeds >> 4 > 0 {
            config.apply_scaled(extended, &ATR_SPEED_OVERRIDE_SPECS);
        }
        if let Some(smoothing) = tune.smoothing {
            for (&raw, &field) in smoothing.iter().zip(&SMOOTHING_FIELDS) {
                config.set_scaled(field, raw.max(1), 10, 0);
            }
        }
    }
    if let Some(full_res) = tune.full_res {
        edit_full_res_runtime_tune_bytes(config, full_res);
    }
}

#[cfg(test)]
fn edit_full_res_runtime_tune(config: &mut FloatOutBoyConfig, payload: &[u8]) {
    if let Some(full_res) = RuntimeTune::new(payload).full_res {
        edit_full_res_runtime_tune_bytes(config, full_res);
    }
}

fn edit_full_res_runtime_tune_bytes(config: &mut FloatOutBoyConfig, full_res: &FullResTune) {
    for (&rule, &raw) in FULL_RES_RUNTIME_RULES.iter().zip(full_res) {
        rule.apply(config, raw);
    }
}

fn edit_tilt_tune(config: &mut FloatOutBoyConfig, core: &[u8; 5], speed_pushback: Option<u8>) {
    config.set_slot_u8(wire_slot!(70), u8::from(core[0] & 0x01 != 0));
    config.set_scaled(wire_slot!(68), core[2].min(100), 10, 0);
    config.apply_scaled(core, &TILT_SPECS);
    if let Some(speed_pushback) = speed_pushback {
        config.set_slot_u8(wire_slot!(83), speed_pushback);
    }
}

fn edit_other_tune(config: &mut FloatOutBoyConfig, core: &[u8; 12], input: Option<InputTune>) {
    for &(field, mask) in &OTHER_FLAG_FIELDS {
        config.set_slot_u8(field, u8::from(core[0] & mask != 0));
    }
    config.apply_scaled(core, &OTHER_SPECS);
    config.set_slot_u8(wire_slot!(114), core[5]);

    if (80..=120).contains(&core[6]) {
        config.set_slot_i16(
            wire_slot!(87),
            i16::from(core[6]).saturating_sub(100).saturating_mul(500),
        );
        config.apply_scaled(core, &OTHER_TILTBACK_SPECS);
        let maximum = core[10].min(200);
        let (max_value, max_mul) = if maximum > 100 {
            (maximum.saturating_sub(100), -10)
        } else {
            (maximum, 10)
        };
        config.set_scaled(wire_slot!(93), max_value, max_mul, 0);
    }

    if let Some(InputTune { input, flags }) = input {
        edit_input_tune(config, input, flags);
    }
}

fn edit_input_tune(config: &mut FloatOutBoyConfig, input: u8, flags: Option<u8>) {
    let remote_type = input & 0x03;
    if remote_type <= 2 {
        config.set_slot_u8(wire_slot!(99), remote_type);
        if remote_type != 0 {
            config.set_scaled(wire_slot!(100), input >> 2, 100, 0);
        }
    }
    if let Some(flags) = flags {
        config.set_slot_u8(wire_slot!(60), u8::from(flags & 0x01 != 0));
        config.set_slot_u8(wire_slot!(48), u8::from(flags & 0x02 != 0));
        let pbmode = (flags >> 2) & 0x03;
        if pbmode <= 2 {
            config.set_slot_u8(wire_slot!(118), pbmode);
        }
    }
}

fn edit_booster_tune(
    config: &mut FloatOutBoyConfig,
    [angles, current, brake_angles, brake_current]: [u8; 4],
) {
    config.set_booster(angles, current, false);
    config.set_booster(brake_angles, brake_current, true);
}

#[derive(Debug, Clone, Copy)]
pub(in crate::package) struct InputTune {
    input: u8,
    flags: Option<u8>,
}

/// Discrete edits are owned by the queue. Runtime tunes stay in the mailbox.
#[derive(Debug, Clone, Copy)]
pub(in crate::package) enum TuneEdit {
    Defaults,
    Tilt {
        core: [u8; 5],
        speed_pushback: Option<u8>,
    },
    Other {
        core: [u8; 12],
        input: Option<InputTune>,
    },
    Booster([u8; 4]),
}

impl TuneEdit {
    pub(in crate::package) fn decode_tilt(payload: &[u8]) -> Option<Self> {
        let (&core, tail) = payload.split_first_chunk()?;
        Some(Self::Tilt {
            core,
            speed_pushback: tail.first().copied(),
        })
    }

    pub(in crate::package) fn decode_other(payload: &[u8]) -> Option<Self> {
        let (&core, tail) = payload.split_first_chunk()?;
        Some(Self::Other {
            core,
            // Input is only present alongside the unused speed byte.
            input: tail
                .split_first_chunk::<2>()
                .map(|(&[input, _], rest)| InputTune {
                    input,
                    flags: rest.first().copied(),
                }),
        })
    }

    pub(in crate::package) fn decode_booster(payload: &[u8]) -> Option<Self> {
        payload.try_into().ok().map(Self::Booster)
    }
}

#[derive(Clone, Copy)]
struct RuntimeTune<'a> {
    primary: Option<&'a [u8; 12]>,
    torque: Option<&'a [u8; 4]>,
    brake: Option<&'a [u8; 1]>,
    extended: Option<&'a [u8; 2]>,
    smoothing: Option<&'a [u8; 7]>,
    full_res: Option<&'a FullResTune>,
}

impl<'a> RuntimeTune<'a> {
    fn new(payload: &'a [u8]) -> Self {
        let full_res = payload
            .get(FULL_RES_RUNTIME_TUNE_OFFSET..)
            .and_then(|tail| tail.as_chunks::<2>().0.first_chunk());
        let primary = payload.first_chunk::<12>();
        let torque = payload.get(12..).and_then(<[u8]>::first_chunk);
        let brake = payload.get(16..).and_then(<[u8]>::first_chunk);
        let extended = payload.get(17..).and_then(<[u8]>::first_chunk);
        let smoothing = payload.get(19..).and_then(<[u8]>::first_chunk);
        Self {
            primary,
            torque,
            brake,
            extended,
            smoothing,
            full_res,
        }
    }

    fn zeroes_kp(self) -> bool {
        if let Some([kp, kp2, ..]) = self.full_res {
            return i16::from_be_bytes(*kp) <= 0 || i16::from_be_bytes(*kp2) <= 0;
        }
        self.primary.is_some_and(|chunk| chunk[0] >> 4 == 0)
    }
}

impl FloatOutBoyPackageState {
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn apply_tune_edit(
        &mut self,
        edit: &TuneEdit,
        now: SystemInstant,
    ) -> bool {
        self.with_normal_config(|target| target.apply_tune_edit(edit, now))
            .flatten()
            .is_some()
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn apply_runtime_tune(
        &mut self,
        payload: &[u8],
        now: SystemInstant,
    ) -> bool {
        self.with_normal_config(|target| {
            target
                .runtime(RuntimeTune::new(payload))?
                .apply()
                .idle_ticks = now;
            Some(())
        })
        .flatten()
        .is_some()
    }
}

/// The mutable borrow keeps the running decision valid until the edit is consumed.
struct PermittedEdit<'s, Edit>(&'s mut FloatOutBoyPackageState, Edit);

impl<'s> NormalConfigTarget<'s> {
    fn apply_tune_edit(self, edit: &TuneEdit, now: SystemInstant) -> Option<()> {
        let state = match edit {
            TuneEdit::Tilt {
                core,
                speed_pushback,
            } => {
                let state = self.into_state();
                edit_tilt_tune(&mut state.config, core, *speed_pushback);
                state.beeper.alert(FloatOutBoyBeeperAlert::Short(3));
                state.active_config_dirty = true;
                return Some(());
            }
            TuneEdit::Booster(bytes) => {
                let state = self.into_state();
                edit_booster_tune(&mut state.config, *bytes);
                state.imu_cfg_ver = vescpkg_rs::SeqlockVersion::UNINITIALIZED;
                state.beeper.alert(FloatOutBoyBeeperAlert::Short(1));
                state.active_config_dirty = true;
                return Some(());
            }
            TuneEdit::Other { core, input } => {
                let state = self.into_state();
                edit_other_tune(&mut state.config, core, *input);
                // TuneEdit::Other also writes brake current and parking mode.
                state.imu_cfg_ver = vescpkg_rs::SeqlockVersion::UNINITIALIZED;
                state.active_config_dirty = true;
                state.beeper.set_enabled(state.config.beeper_enabled());
                state
            }
            TuneEdit::Defaults => self.defaults()?.apply(),
        };
        state.idle_ticks = now;
        Some(())
    }

    fn defaults(self) -> Option<PermittedEdit<'s, ()>> {
        let state = self.into_state();
        (!state.is_running()).then_some(PermittedEdit(state, ()))
    }

    fn runtime<'p>(self, tune: RuntimeTune<'p>) -> Option<PermittedEdit<'s, RuntimeTune<'p>>> {
        let state = self.into_state();
        (!state.is_running() || !tune.zeroes_kp()).then_some(PermittedEdit(state, tune))
    }
}

impl<'s> PermittedEdit<'s, ()> {
    fn apply(self) -> &'s mut FloatOutBoyPackageState {
        let Self(state, ()) = self;
        state.config.reset_tune_defaults_in_place();
        state.reconfigure_active_config();
        state.beeper.set_enabled(state.config.beeper_enabled());
        state
    }
}

impl<'s> PermittedEdit<'s, RuntimeTune<'_>> {
    fn apply(self) -> &'s mut FloatOutBoyPackageState {
        let Self(state, tune) = self;
        edit_runtime_tune(&mut state.config, tune);
        if tune.brake.is_some() {
            state.beeper.alert(FloatOutBoyBeeperAlert::Long(1));
        }
        state.reconfigure_active_config();
        state
    }
}

#[cfg(test)]
mod tests;
