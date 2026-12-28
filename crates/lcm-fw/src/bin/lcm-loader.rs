//! Dual-slot HK32F030MF4P6 LCM recovery bootloader.
//!
//! Responsibilities:
//! 1. Initialize clocks, peripherals (`USART1`, `TIM1`, `ADC1`, `GPIOA..D`),
//!    power latch (`PA2`), and 1 ms SysTick while preserving SWD (`PB5`/`PD5`)
//!    and keeping the charge MOSFET (`PC5`) strictly LOW.
//! 2. Handle physical button holds on startup:
//!    - `1.5..4.0 s` (fast green blink): boot older fallback slot for this boot.
//!    - `>= 4.0 s` (solid green) or brief `bench-ota` boot poll: enter inactive-slot
//!      UART maintenance mode.
//! 3. Auto-fallback to the older slot on `RCC_CSR.IWDGRSTF`; otherwise arm
//!    software `IWDG` (~3 s) when a fallback slot exists.
//! 4. Lock `GPIOA`/`GPIOB` via `GPIOx_LCKR` (attempting `GPIOC`/`GPIOD` where
//!    supported) and bootload the selected slot.

#![cfg_attr(target_os = "none", no_std, no_main)]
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

#[cfg(not(target_os = "none"))]
fn main() {}

#[cfg(target_os = "none")]
mod target {
    use hk32f030m::hal::{
        flash::{self, RamcodeReady},
        gpio::UnlockedGpio,
        iwdg::{IwdgPrescaler, IwdgReload, Watchdog},
        system,
        time::MillisecondTick,
        usart::Uart1Ready,
    };
    use hk32f030m::regs::LOADER_PROTECTED;
    use hk32f030m::{MainFlashPage, PAGE_SIZE};
    use lcm_fw::board::{
        PowerButton, StatusLed, TX_TIMEOUT_MS, drain_rx, init_loader_hardware, power_off,
        receive_short_frame, write_bytes_timeout,
    };
    use lcm_fw::recovery::{
        BootCandidates, CONFIRM_LEN, LOADER_MARKER, PageIndex, REQUEST_LEN, RESPONSE_LEN,
        SLOTS_BASE, SlotId, Slots, Step, Storage, Transfer, inspect_slots,
    };
    use lcm_fw::signal::{ActiveInput, ActiveOutput};

    /// Watchdog reload (~3.0 s at HK32's ~114 kHz LSI with `/256` prescaler).
    const IWDG_RELOAD_3S: IwdgReload = IwdgReload::new(1335);
    /// Minimum startup hold (`ms`) to boot the older fallback slot.
    const FALLBACK_HOLD_MIN_MS: u16 = 1500;
    /// Startup hold (`ms`) required to enter UART maintenance mode.
    const MAINTENANCE_HOLD_MS: u16 = 4000;
    /// Bitmask blinking the status LED every 64 ms during the fallback hold window.
    const FALLBACK_BLINK_MASK: u16 = 64;
    /// Maximum poll iterations while waiting for maintenance transfer frames.
    const MAINTENANCE_MAX_POLLS: u16 = 600;
    /// Brief bench-only boot poll window (~3 s) for automated OTA after reset.
    const BENCH_BOOT_POLLS: u16 = 20;
    /// Receive timeout per maintenance poll frame (`ms`).
    const POLL_TIMEOUT_MS: u32 = 150;
    /// Number of redundant completion frames emitted after committing a slot.
    const CONFIRM_REPEAT_COUNT: usize = 3;
    /// Delay between redundant completion frames (`ms`).
    const CONFIRM_GAP_MS: u32 = 10;

    /// Startup boot target chosen from the reset cause and `PC3` button hold time.
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum BootSelection {
        /// Boot the newest verified slot normally.
        Primary,
        /// Boot the older fallback slot for this boot only.
        Fallback,
        /// Enter inactive-slot UART maintenance mode before booting.
        Maintenance,
    }

    /// Verified boot destination chosen after optional maintenance checks.
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum BootPlan {
        /// Jump to `slot`, optionally arming software `IWDG` when a fallback exists.
        Boot { slot: SlotId, arm_watchdog: bool },
        /// No valid application slot exists; release power latch and halt.
        PowerOff,
    }

    hk32f030m::boot_image!(marker = LOADER_MARKER, entry = loader_main);
    hk32f030m::flash_ramcode!();

    struct SlotFlash {
        ramcode: RamcodeReady,
    }

    const _: () = {
        assert!(core::mem::size_of::<SlotFlash>() == 0);
    };

    impl Storage for SlotFlash {
        fn slots(&self) -> &Slots {
            // SAFETY: two contiguous 4 KiB slots in memory-mapped internal flash.
            // The exclusive `&mut self` borrow on `replace` prevents reads across writes.
            unsafe {
                &*core::ptr::without_provenance::<Slots>(hk32f030m::hal::mmio::addr_to_usize(
                    SLOTS_BASE,
                ))
            }
        }

        fn replace(&mut self, slot: u8, page: u8, data: &[u8; PAGE_SIZE]) -> bool {
            let wrpr_ok = cfg!(feature = "bench-ota") || flash::wrpr() == LOADER_PROTECTED;
            let (Some(slot_id), Some(page_index)) =
                (SlotId::try_from_u8(slot), PageIndex::try_new(page))
            else {
                return false;
            };
            if !wrpr_ok {
                return false;
            }
            let Some(dest_addr) = slot_id.base().checked_add(page_index.offset_u32()) else {
                return false;
            };
            let Some(page) = MainFlashPage::try_new(dest_addr) else {
                return false;
            };
            // SAFETY: `page` is validated 128-byte aligned inside main flash,
            // `data` is in SRAM, `self.ramcode` proves `.ramcode` was copied at boot,
            // and interrupts are masked.
            unsafe { program_and_verify_main_page(&self.ramcode, page, data) }
        }
    }

    #[inline(never)]
    fn wait(ms: u32) {
        // SAFETY: `init_loader_hardware` configures 1 ms `SysTick` before `wait` is called.
        unsafe { MillisecondTick::inherited() }.wait_ms_at_least(ms);
    }

    #[inline(always)]
    fn wait_one_tick() {
        // Use the rollover counter (not `wait_ms_at_least`) inside the 1 ms
        // button-hold loop so each iteration spans one interval (~1 ms) rather
        // than draining + re-syncing every millisecond (~1.5-2 ms/iter).
        // SAFETY: `init_loader_hardware` configures 1 ms `SysTick` before polling.
        unsafe { MillisecondTick::inherited() }.wait_ms_ticks(1);
    }

    #[inline(always)]
    fn button_pressed() -> bool {
        PowerButton::default().is_active()
    }

    #[inline(always)]
    fn set_led(on: bool) {
        StatusLed::default().set_active(on);
    }

    #[inline(never)]
    fn maintenance(
        flash: &mut SlotFlash,
        initial_polls: u16,
        protected_slot: Option<SlotId>,
    ) -> bool {
        // SAFETY: `init_loader_hardware` initializes `USART1` before `maintenance` is called.
        let uart = unsafe { Uart1Ready::inherited() };
        let key = &[0u8; 32];
        let Some(mut session) = Transfer::start_with_protected(key, flash.slots(), protected_slot)
        else {
            return false;
        };
        let mut rx = [0; RESPONSE_LEN];
        let mut limit = initial_polls;
        let mut count = 0u16;
        while count < limit {
            set_led(count & 1 == 0);
            let Some((req, _)) = rx.split_first_chunk_mut::<REQUEST_LEN>() else {
                return false;
            };
            session.request_into(req);
            drain_rx(&uart);
            if !write_bytes_timeout(&uart, req, TX_TIMEOUT_MS) {
                return false;
            }
            count += 1;
            if receive_short_frame(&mut rx, POLL_TIMEOUT_MS) != Some(RESPONSE_LEN) {
                continue;
            }
            match session.accept_in_place(key, flash, &mut rx) {
                Step::Next => limit = MAINTENANCE_MAX_POLLS,
                Step::Retry => (),
                Step::Failed => return false,
                Step::Installed => {
                    if let Some(installed) = session.installed() {
                        let Some((frame, _)) = rx.split_first_chunk_mut::<CONFIRM_LEN>() else {
                            return true;
                        };
                        installed.confirm_into(frame);
                        for _ in 0..CONFIRM_REPEAT_COUNT {
                            if !write_bytes_timeout(&uart, frame, TX_TIMEOUT_MS) {
                                return true;
                            }
                            wait(CONFIRM_GAP_MS);
                        }
                    }
                    return true;
                }
            }
        }
        false
    }

    fn loader_main() -> ! {
        // SAFETY: cold-boot entry point before `GPIOx_LCKR` has been locked.
        let mut gpio = unsafe { UnlockedGpio::take() };
        let cause = init_loader_hardware(&mut gpio);
        // SAFETY: `lcm.ld` reserves disjoint ROM/SRAM `.ramcode` regions.
        let ramcode = unsafe { flash::copy_ramcode() };

        let mut flash = SlotFlash { ramcode };
        let key = &[0u8; 32];
        let mut held = 0u16;
        while button_pressed() && held < MAINTENANCE_HOLD_MS {
            if held >= FALLBACK_HOLD_MIN_MS {
                // Fast green blink signals release here to boot the older slot.
                set_led(held & FALLBACK_BLINK_MASK == 0);
            }
            wait_one_tick();
            held += 1;
        }

        let wrpr_ok = cfg!(feature = "bench-ota") || flash::wrpr() == LOADER_PROTECTED;
        let selection = if held == MAINTENANCE_HOLD_MS {
            BootSelection::Maintenance
        } else if cause.is_watchdog() || (FALLBACK_HOLD_MIN_MS..MAINTENANCE_HOLD_MS).contains(&held)
        {
            BootSelection::Fallback
        } else {
            BootSelection::Primary
        };
        // Watchdog-fallback protection is keyed off the immediate `IWDG` reset
        // cause (avoiding persistent flash/Option Byte markers before explicit
        // maintenance and keeping `lcm-loader` inside its 8 KiB flash budget).
        let (installed, protected_slot) = match selection {
            BootSelection::Maintenance => {
                let protected_slot = if cause.is_watchdog() {
                    inspect_slots(key, flash.slots())
                        .fallback()
                        .map(|slot| slot.id())
                } else {
                    None
                };
                set_led(true);
                while button_pressed() {
                    hk32f030m::cortex_m::asm::nop();
                }
                let installed = if wrpr_ok {
                    maintenance(&mut flash, MAINTENANCE_MAX_POLLS, protected_slot)
                } else {
                    false
                };
                (installed, protected_slot)
            }
            BootSelection::Fallback => {
                let fallback_slot = inspect_slots(key, flash.slots())
                    .fallback()
                    .map(|slot| slot.id());
                (false, fallback_slot)
            }
            BootSelection::Primary => {
                if cfg!(feature = "bench-ota") {
                    // Brief bench-only boot poll window (~3 s) so an armed BLE bridge
                    // can deliver an update immediately after reset without holding PC3.
                    let _ = maintenance(&mut flash, BENCH_BOOT_POLLS, None);
                }
                (false, None)
            }
        };

        // Always re-read flash after maintenance rather than reusing a pre-maintenance scan.
        let candidates = inspect_slots(key, flash.slots());
        let plan = match (installed, protected_slot, candidates) {
            // `BootCandidates::Two` covers both physical slots, so `working` is valid here.
            (false, Some(working), BootCandidates::Two { .. }) => BootPlan::Boot {
                slot: working,
                arm_watchdog: false,
            },
            (_, _, BootCandidates::Two { primary, .. }) => BootPlan::Boot {
                slot: primary.id(),
                arm_watchdog: true,
            },
            (_, _, BootCandidates::One(primary)) => BootPlan::Boot {
                slot: primary.id(),
                arm_watchdog: false,
            },
            (_, _, BootCandidates::Empty) => BootPlan::PowerOff,
        };

        match plan {
            BootPlan::Boot { slot, arm_watchdog } => {
                // Freeze GPIOA/GPIOB pin modes (and attempt C/D where supported) until reset.
                // Fail closed if `GPIOA`/`GPIOB` fail `LCKK` verification.
                let Ok(locked) = gpio.lock_all_ports() else {
                    power_off();
                };
                if arm_watchdog {
                    Watchdog::start(IwdgPrescaler::Div256, IWDG_RELOAD_3S);
                }
                // SAFETY: `inspect_slots` verified the slot's MSP and Thumb reset vector.
                unsafe { system::bootload(locked, slot.base()) }
            }
            BootPlan::PowerOff => power_off(),
        }
    }
}
