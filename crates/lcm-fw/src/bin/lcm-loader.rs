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
//! 4. Lock `GPIOA..D` via `GPIOx_LCKR` and bootload the selected slot.

#![cfg_attr(target_os = "none", no_std, no_main)]

#[cfg(not(target_os = "none"))]
fn main() {}

#[cfg(target_os = "none")]
mod target {
    use embedded_hal::delay::DelayNs;
    use embedded_hal::digital::{InputPin, OutputPin, PinState};
    use hk32f030m::hal::{flash, gpio, iwdg::Watchdog, system, time::SysTickDelay, usart::Usart1};
    use hk32f030m::{LOADER_PROTECTED, PAGE_SIZE, regs::iwdg};
    use lcm_fw::board::{
        PowerButton, StatusLed, init_loader_hardware, power_off, receive_short_frame,
    };
    use lcm_fw::recovery::{
        CONFIRM_LEN, LOADER_MARKER, REQUEST_LEN, RESPONSE_LEN, SLOT_SIZE, SLOTS_BASE, Slots, Step,
        Storage, Transfer, fallback, selected,
    };

    /// Watchdog reload (~3.0 s at HK32's ~114 kHz LSI with `/256` prescaler).
    const IWDG_RELOAD_3S: u32 = 1335;

    hk32f030m::boot_image!(marker = LOADER_MARKER, entry = loader_main);
    hk32f030m::flash_ramcode!();

    struct SlotFlash;

    impl Storage for SlotFlash {
        fn slots(&self) -> &Slots {
            // SAFETY: two contiguous 4 KiB slots in memory-mapped internal flash.
            // The exclusive `&mut self` borrow on `replace` prevents reads across writes.
            unsafe { &*(SLOTS_BASE as *const Slots) }
        }

        fn replace(&mut self, slot: u8, page: u8, data: &[u8; PAGE_SIZE]) -> bool {
            let wrpr_ok = cfg!(feature = "bench-ota") || flash::wrpr() == LOADER_PROTECTED;
            if slot > 1 || usize::from(page) >= SLOT_SIZE / PAGE_SIZE || !wrpr_ok {
                return false;
            }
            let offset = usize::from(page) * PAGE_SIZE;
            let dest = SLOTS_BASE as usize + usize::from(slot) * SLOT_SIZE + offset;
            // SAFETY: `dest` is 128-byte aligned inside an inactive app slot,
            // `data` is in SRAM, `.ramcode` was copied at boot, and interrupts are masked.
            unsafe { program_and_verify_page(dest, data) }
        }
    }

    #[inline(never)]
    fn wait(ms: u32) {
        SysTickDelay.delay_ms(ms);
    }

    #[inline(always)]
    fn button_pressed() -> bool {
        let Ok(low) = PowerButton::new().is_low();
        low
    }

    #[inline(always)]
    fn set_led(on: bool) {
        let Ok(()) = StatusLed::new().set_state(PinState::from(!on));
    }

    #[inline(never)]
    fn maintenance(flash: &mut SlotFlash, initial_polls: u16) {
        let key = &[0u8; 32];
        let Some(mut session) = Transfer::start(key, flash.slots()) else {
            return;
        };
        let mut rx = [0; RESPONSE_LEN];
        let mut limit = initial_polls;
        let mut count = 0u16;
        while count < limit {
            set_led(count & 1 == 0);
            let req: &mut [u8; REQUEST_LEN] = (&mut rx[..REQUEST_LEN]).try_into().unwrap();
            session.request_into(req);
            Usart1::write_bytes(req);
            count += 1;
            if receive_short_frame(&mut rx, 150) != Some(RESPONSE_LEN) {
                continue;
            }
            match session.accept(key, flash, &rx) {
                Step::Next => limit = 600,
                Step::Retry => (),
                Step::Failed => return,
                Step::Installed => {
                    let frame: &mut [u8; CONFIRM_LEN] =
                        (&mut rx[..CONFIRM_LEN]).try_into().unwrap();
                    if session.confirm_into(key, frame) {
                        for _ in 0..3 {
                            Usart1::write_bytes(frame);
                            wait(10);
                        }
                    }
                    return;
                }
            }
        }
    }

    fn loader_main() -> ! {
        let cause = init_loader_hardware();
        // SAFETY: `lcm.ld` reserves disjoint ROM/SRAM `.ramcode` regions.
        unsafe { flash::copy_ramcode() };

        let mut flash = SlotFlash;
        let key = &[0u8; 32];
        let mut held = 0u16;
        while button_pressed() && held < 4000 {
            if held >= 1500 {
                // Fast green blink signals release here to boot the older slot.
                set_led(held & 64 == 0);
            }
            wait(1);
            held += 1;
        }

        let wrpr_ok = cfg!(feature = "bench-ota") || flash::wrpr() == LOADER_PROTECTED;
        let mut use_fallback = cause.iwdg || (1500..4000).contains(&held);
        if held == 4000 {
            set_led(true);
            while button_pressed() {
                hk32f030m::cortex_m::asm::nop();
            }
            if wrpr_ok {
                maintenance(&mut flash, 600);
                use_fallback = false;
            }
        } else if cfg!(feature = "bench-ota") && !use_fallback {
            // Brief bench-only boot poll window (~3 s) so an armed BLE bridge
            // can deliver an update immediately after reset without holding PC3.
            maintenance(&mut flash, 20);
        }

        let primary = selected(key, flash.slots());
        let prev = fallback(key, flash.slots());
        let (slot, watch) = match (use_fallback, prev, primary) {
            (true, Some((old, _)), _) => (old, false),
            (_, Some(_), Some((new, _))) => (new, true),
            (_, None, Some((only, _))) => (only, false),
            (_, _, None) => power_off(),
        };

        // Freeze GPIO pin modes, alternate functions, and pulls until reset.
        gpio::lock_all_ports();
        if watch {
            Watchdog::start(iwdg::PR_DIV256, IWDG_RELOAD_3S);
        }

        let address = SLOTS_BASE + u32::from(slot) * SLOT_SIZE as u32;
        // SAFETY: `selected`/`fallback` verified the slot's MSP and Thumb reset vector.
        unsafe { system::bootload(address) }
    }
}
