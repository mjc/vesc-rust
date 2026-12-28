//! Allocation-free community light module protocol and display policy.
#![no_std]
#![forbid(unsafe_code)]
#![cfg_attr(
    not(test),
    deny(
        clippy::as_conversions,
        clippy::cast_lossless,
        clippy::cast_possible_truncation,
        clippy::cast_possible_wrap,
        clippy::cast_sign_loss
    )
)]

/// Maximum Refloat poll response with all 64 optional bytes.
pub const MAX_FRAME: usize = refloat_protocol::MAX_LCM_POLL_FRAME;

/// Percentage transitions used by the ten-pixel LCM battery status bar.
const GAUGE_PERCENT_THRESHOLDS: [u8; 11] = [6, 11, 16, 21, 31, 41, 51, 61, 71, 81, 91];

/// Upper bounds (mV/cell) of each 10% interval starting at 3000 mV, from
/// `surfdado/floatwheel` `5e64fdc21` `CheckPowerLevel` and release definitions.
const VTC6_CURVE: [u16; 10] = [3292, 3459, 3559, 3655, 3745, 3821, 3895, 4015, 4064, 4200];
const P42A_CURVE: [u16; 10] = [3342, 3460, 3543, 3618, 3695, 3776, 3854, 3938, 4065, 4200];
const DG40_CURVE: [u16; 10] = [3237, 3381, 3498, 3600, 3717, 3799, 3867, 3944, 4047, 4200];
const S50S_CURVE: [u16; 10] = [3160, 3375, 3520, 3640, 3735, 3820, 3900, 4040, 4075, 4200];

#[inline(always)]
const fn widen_u16(value: u16) -> u32 {
    let [lo, hi] = value.to_le_bytes();
    u32::from_le_bytes([lo, hi, 0, 0])
}

#[inline(always)]
const fn cell_mv_for_series(series: u8, decivolts: u16) -> u32 {
    let dv = widen_u16(decivolts);
    match series {
        15 => (dv * 6_827) >> 10,
        18 => (dv * 5_689) >> 10,
        _ => dv * 5,
    }
}

/// Compute exact display-only battery percentage directly from a static curve
/// reference so Cortex-M0 firmware never copies the 20-byte table to the stack.
#[inline(always)]
const fn percent_from_curve(series: u8, upper_mv: &[u16; 10], decivolts: u16) -> u8 {
    let mv = cell_mv_for_series(series, decivolts);
    let mut low = 3000u32;
    let mut pct = 0u8;
    let mut i = 0usize;
    while i < upper_mv.len() {
        let high = widen_u16(upper_mv[i]);
        if mv < high {
            // Quotient is strictly in 0..=9; repeated subtraction avoids
            // linking 32-bit division while staying bit-exact.
            let mut num = mv.saturating_sub(low) * 10;
            let span = high - low;
            while num >= span {
                num -= span;
                pct += 1;
            }
            return pct;
        }
        low = high;
        pct += 10;
        i += 1;
    }
    100
}

/// Pack chemistry curve shared by exact percentage estimation and compile-time
/// display gauge thresholds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BatteryCurve {
    series: u8,
    upper_mv: [u16; 10],
}

impl BatteryCurve {
    /// Compute the exact cell voltage in mV for a pack voltage in tenths of a volt.
    ///
    /// Uses fixed-point reciprocals matching `dv * 100 / series` exactly for all
    /// pack voltages up to 100.0 V (staying strictly above 4200 mV beyond that)
    /// without linking 32-bit software division on Cortex-M0.
    #[inline]
    #[must_use]
    pub const fn cell_mv(self, decivolts: u16) -> u32 {
        cell_mv_for_series(self.series, decivolts)
    }

    /// Estimate exact display-only battery percentage (`0..=100`).
    #[must_use]
    pub const fn percent(self, decivolts: u16) -> u8 {
        percent_from_curve(self.series, &self.upper_mv, decivolts)
    }

    /// Derive compile-time minimum pack voltages (dV) for each status-bar
    /// percentage transition (`6, 11, 16, 21, 31, 41, 51, 61, 71, 81, 91`).
    #[must_use]
    pub const fn gauge_thresholds(self) -> GaugeThresholds {
        let mut minimum_dv = [0u16; 11];
        let mut dv = 0u16;
        let mut idx = 0usize;
        while idx < GAUGE_PERCENT_THRESHOLDS.len() {
            let target = GAUGE_PERCENT_THRESHOLDS[idx];
            while self.percent(dv) < target {
                dv += 1;
            }
            minimum_dv[idx] = dv;
            idx += 1;
        }
        GaugeThresholds { minimum_dv }
    }
}

/// Battery color zone for the status bar.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BatteryZone {
    /// `0..=5%` (critical red).
    Critical,
    /// `6..=15%` (low amber).
    Low,
    /// `16..=100%` (normal white when parked, hidden when riding).
    Normal,
}

/// Classified ten-pixel battery gauge state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BatteryGauge {
    /// Color zone derived from pack percentage thresholds.
    pub zone: BatteryZone,
    /// Number of lit status-bar pixels (`1..=10`).
    pub pixels: u8,
}

/// Compile-time pack-voltage thresholds derived directly from [`BatteryCurve`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GaugeThresholds {
    minimum_dv: [u16; 11],
}

impl GaugeThresholds {
    /// Return the derived minimum pack voltage (dV) for each transition
    /// `[6, 11, 16, 21, 31, 41, 51, 61, 71, 81, 91]`.
    #[inline]
    #[must_use]
    pub const fn minimum_dv(self) -> [u16; 11] {
        self.minimum_dv
    }

    /// Classify a pack voltage in tenths of a volt into a status-bar zone and pixel count.
    #[inline]
    #[must_use]
    pub fn classify(&self, decivolts: u16) -> BatteryGauge {
        let tier = self
            .minimum_dv
            .iter()
            .take_while(|&&min_dv| decivolts >= min_dv)
            .count();
        match tier {
            0 => BatteryGauge {
                zone: BatteryZone::Critical,
                pixels: 1,
            },
            1 => BatteryGauge {
                zone: BatteryZone::Low,
                pixels: 1,
            },
            2 => BatteryGauge {
                zone: BatteryZone::Low,
                pixels: 2,
            },
            _ => BatteryGauge {
                zone: BatteryZone::Normal,
                pixels: u8::try_from(tier - 1).unwrap_or(10),
            },
        }
    }
}

/// A board and battery combination.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Board {
    /// PintV, 15S VTC6.
    PintV,
    /// XRV, 15S VTC6.
    Xrv,
    /// GTV, 18S P42A.
    Gtv,
    /// Original ADV, 20S P42A.
    AdvP42a,
    /// Original ADV, 20S DG40.
    AdvDg40,
    /// ADV2, 20S 50S.
    Adv2,
}

/// Compile-time board profile marker.
///
/// Carrying the board as a zero-sized type parameter (for example
/// `App<Adv2, BENCH_OTA>`) guarantees LLVM monomorphizes a single board
/// constant at compile time, stripping unused Refloat poll strings and
/// battery curves from Cortex-M0 firmware images.
pub trait BoardProfile: Copy + Default {
    /// Runtime [`Board`] identifier for this compile-time profile.
    const BOARD: Board;
}

/// PintV compile-time board profile (15S VTC6).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PintV;

impl BoardProfile for PintV {
    const BOARD: Board = Board::PintV;
}

/// XRV compile-time board profile (15S VTC6).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Xrv;

impl BoardProfile for Xrv {
    const BOARD: Board = Board::Xrv;
}

/// GTV compile-time board profile (18S P42A).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Gtv;

impl BoardProfile for Gtv {
    const BOARD: Board = Board::Gtv;
}

/// Original ADV compile-time board profile (20S P42A).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AdvP42a;

impl BoardProfile for AdvP42a {
    const BOARD: Board = Board::AdvP42a;
}

/// Original ADV compile-time board profile (20S DG40).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AdvDg40;

impl BoardProfile for AdvDg40 {
    const BOARD: Board = Board::AdvDg40;
}

/// ADV2 compile-time board profile (20S 50S).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Adv2;

impl BoardProfile for Adv2 {
    const BOARD: Board = Board::Adv2;
}

mod display;
pub use display::{Display, Lights};
mod wire;
pub use wire::{
    Error, Link, Motion, RefloatFlags, RefloatState, Reply, Source, Telemetry, crc, decode,
    encode_charge,
};

impl Board {
    /// Return the single canonical [`BatteryCurve`] for this board profile.
    #[inline]
    #[must_use]
    pub const fn battery_curve(self) -> BatteryCurve {
        match self {
            Self::PintV | Self::Xrv => BatteryCurve {
                series: 15,
                upper_mv: VTC6_CURVE,
            },
            Self::Gtv => BatteryCurve {
                series: 18,
                upper_mv: P42A_CURVE,
            },
            Self::AdvP42a => BatteryCurve {
                series: 20,
                upper_mv: P42A_CURVE,
            },
            Self::AdvDg40 => BatteryCurve {
                series: 20,
                upper_mv: DG40_CURVE,
            },
            Self::Adv2 => BatteryCurve {
                series: 20,
                upper_mv: S50S_CURVE,
            },
        }
    }

    /// Return compile-time status-bar gauge thresholds derived from [`Self::battery_curve`].
    #[inline]
    #[must_use]
    pub const fn gauge_thresholds(self) -> GaugeThresholds {
        match self {
            Self::PintV | Self::Xrv => const { Self::PintV.battery_curve().gauge_thresholds() },
            Self::Gtv => const { Self::Gtv.battery_curve().gauge_thresholds() },
            Self::AdvP42a => const { Self::AdvP42a.battery_curve().gauge_thresholds() },
            Self::AdvDg40 => const { Self::AdvDg40.battery_curve().gauge_thresholds() },
            Self::Adv2 => const { Self::Adv2.battery_curve().gauge_thresholds() },
        }
    }

    /// Display-only pack estimate from tenths of a volt. Never a charge cutoff.
    #[must_use]
    pub fn battery(self, decivolts: u16) -> u8 {
        let (series, curve) = match self {
            Self::PintV | Self::Xrv => (15, &VTC6_CURVE),
            Self::Gtv => (18, &P42A_CURVE),
            Self::AdvP42a => (20, &P42A_CURVE),
            Self::AdvDg40 => (20, &DG40_CURVE),
            Self::Adv2 => (20, &S50S_CURVE),
        };
        percent_from_curve(series, curve, decivolts)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn board_profile_zsts_are_zero_sized_and_map_to_board_variants() {
        assert_eq!(core::mem::size_of::<PintV>(), 0);
        assert_eq!(core::mem::size_of::<Xrv>(), 0);
        assert_eq!(core::mem::size_of::<Gtv>(), 0);
        assert_eq!(core::mem::size_of::<AdvP42a>(), 0);
        assert_eq!(core::mem::size_of::<AdvDg40>(), 0);
        assert_eq!(core::mem::size_of::<Adv2>(), 0);

        assert_eq!(PintV::BOARD, Board::PintV);
        assert_eq!(Xrv::BOARD, Board::Xrv);
        assert_eq!(Gtv::BOARD, Board::Gtv);
        assert_eq!(AdvP42a::BOARD, Board::AdvP42a);
        assert_eq!(AdvDg40::BOARD, Board::AdvDg40);
        assert_eq!(Adv2::BOARD, Board::Adv2);
    }

    #[test]
    fn pintv_derived_thresholds_match_expected_values() {
        assert_eq!(
            Board::PintV.gauge_thresholds().minimum_dv(),
            [477, 497, 509, 521, 536, 550, 563, 575, 587, 603, 612]
        );
    }

    #[test]
    fn gauge_thresholds_match_battery_percent_for_all_boards_and_all_u16() {
        for board in [
            Board::PintV,
            Board::Xrv,
            Board::Gtv,
            Board::AdvP42a,
            Board::AdvDg40,
            Board::Adv2,
        ] {
            let thresholds = board.gauge_thresholds();
            for dv in 0..=u16::MAX {
                let pct = board.battery(dv);
                let expected_zone = match pct {
                    0..=5 => BatteryZone::Critical,
                    6..=15 => BatteryZone::Low,
                    _ => BatteryZone::Normal,
                };
                let raw_pixels = pct.div_ceil(10);
                let expected_pixels = if raw_pixels == 0 { 1 } else { raw_pixels };
                assert_eq!(
                    thresholds.classify(dv),
                    BatteryGauge {
                        zone: expected_zone,
                        pixels: expected_pixels,
                    },
                    "mismatch for {board:?} at {dv} dV (pct={pct})"
                );
            }
        }
    }
}
