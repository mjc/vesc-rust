//! HK32F030M Independent Watchdog (`IWDG`) driver.

use super::mmio::write;
use crate::regs::{IWDG_BASE, IWDG_KEY_RELOAD, IWDG_KEY_START, IWDG_KEY_UNLOCK, IWDG_KR, iwdg};
pub use crate::regs::{IwdgPrescaler, IwdgReload};

/// Software-controlled HK32F030M Independent Watchdog.
///
/// Never touches Option Bytes (`IWDG_SW` remains software-controlled).
#[derive(Clone, Copy, Debug, Default)]
pub struct Watchdog;

impl Watchdog {
    /// Arm the software watchdog with a validated [`IwdgPrescaler`] and
    /// 12-bit [`IwdgReload`] counter (e.g. `Div256` + `1335` for ~3.0 s at
    /// HK32's ~114 kHz LSI).
    ///
    /// Loader-only: dual-slot apps must only call [`Self::pet`].
    #[inline(never)]
    pub fn start(prescaler: IwdgPrescaler, reload: IwdgReload) {
        // SAFETY: configures IWDG via documented software key sequence only.
        unsafe {
            write(IWDG_KR, IWDG_KEY_UNLOCK);
            write(IWDG_BASE + iwdg::PR, prescaler.raw());
            write(IWDG_BASE + iwdg::RLR, reload.raw());
            write(IWDG_KR, IWDG_KEY_RELOAD);
            write(IWDG_KR, IWDG_KEY_START);
        }
    }

    /// Reload ("pet") the watchdog counter (`IWDG_KR = 0xAAAA`).
    ///
    /// Harmless no-op if the loader did not arm `IWDG` for this boot.
    #[inline]
    pub fn pet() {
        // SAFETY: `IWDG_KR = 0xAAAA` is the sole watchdog write permitted in apps.
        unsafe {
            write(IWDG_KR, IWDG_KEY_RELOAD);
        }
    }
}
