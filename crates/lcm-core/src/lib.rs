//! Allocation-free community light module protocol and display policy.
#![no_std]
#![forbid(unsafe_code)]

/// Maximum Refloat poll response with all 64 optional bytes.
pub const MAX_FRAME: usize = 84;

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

mod display;
pub use display::{Display, Lights};
mod wire;
pub use wire::{
    Error, Link, Motion, Reply, Source, Telemetry, crc, decode, encode_charge, refloat_state,
};

impl Board {
    /// Display-only pack estimate from tenths of a volt. Never a charge cutoff.
    pub fn battery(self, decivolts: u16) -> u8 {
        // Upper bounds of each 10% interval (low starts at 3000 mV for all
        // curves), from surfdado/floatwheel 5e64fdc21 CheckPowerLevel and the
        // release target definitions.
        const VTC6: [u16; 10] = [3292, 3459, 3559, 3655, 3745, 3821, 3895, 4015, 4064, 4200];
        const P42A: [u16; 10] = [3342, 3460, 3543, 3618, 3695, 3776, 3854, 3938, 4065, 4200];
        const DG40: [u16; 10] = [3237, 3381, 3498, 3600, 3717, 3799, 3867, 3944, 4047, 4200];
        const S50S: [u16; 10] = [3160, 3375, 3520, 3640, 3735, 3820, 3900, 4040, 4075, 4200];
        let dv = u32::from(decivolts);
        // Fixed-point reciprocals match `dv * 100 / series` exactly for all
        // pack voltages up to 100.0 V (and stay > 4200 mV above that) without
        // linking 32-bit software division on Cortex-M0.
        let (mv, curve) = match self {
            Self::PintV | Self::Xrv => ((dv * 6_827) >> 10, &VTC6),
            Self::Gtv => ((dv * 5_689) >> 10, &P42A),
            Self::AdvP42a => (dv * 5, &P42A),
            Self::AdvDg40 => (dv * 5, &DG40),
            Self::Adv2 => (dv * 5, &S50S),
        };
        let mut low = 3000u32;
        let mut pct = 0u8;
        for &high_u16 in curve {
            let high = u32::from(high_u16);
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
        }
        100
    }
}
