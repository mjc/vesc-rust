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
        // Cell mV at 10% intervals, from surfdado/floatwheel 5e64fdc21
        // CheckPowerLevel and the release target definitions.
        const VTC6: [u32; 11] = [
            3000, 3292, 3459, 3559, 3655, 3745, 3821, 3895, 4015, 4064, 4200,
        ];
        const P42A: [u32; 11] = [
            3000, 3342, 3460, 3543, 3618, 3695, 3776, 3854, 3938, 4065, 4200,
        ];
        const DG40: [u32; 11] = [
            3000, 3237, 3381, 3498, 3600, 3717, 3799, 3867, 3944, 4047, 4200,
        ];
        const S50S: [u32; 11] = [
            3000, 3160, 3375, 3520, 3640, 3735, 3820, 3900, 4040, 4075, 4200,
        ];
        let (series, curve) = match self {
            Self::PintV | Self::Xrv => (15, &VTC6),
            Self::Gtv => (18, &P42A),
            Self::AdvP42a => (20, &P42A),
            Self::AdvDg40 => (20, &DG40),
            Self::Adv2 => (20, &S50S),
        };
        let mv = u32::from(decivolts) * 100 / series;
        for (base, (low, high)) in (0..=90)
            .step_by(10)
            .zip(curve.iter().copied().zip(curve.iter().copied().skip(1)))
        {
            if mv < high {
                return base + (mv.saturating_sub(low) * 10 / (high - low)) as u8;
            }
        }
        100
    }
}
