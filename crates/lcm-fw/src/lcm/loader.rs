//! Bench-only LCM recovery loader. Never invoked by a riding app command.
#![cfg_attr(target_os = "none", no_std, no_main)]
#[cfg(not(target_os = "none"))]
fn main() {}
#[cfg(target_os = "none")]
mod hw;
#[cfg(target_os = "none")]
mod target {
    use super::hw::*;
    use core::arch::asm;
    use embedded_hal::delay::DelayNs;
    use embedded_hal::digital::{InputPin, OutputPin, PinState};
    use lcm_fw::recovery::{
        CONFIRM_LEN, PAGE_SIZE, REQUEST_LEN, RESPONSE_LEN, SLOT_SIZE, SLOTS_BASE, Slots, Step,
        Storage, Transfer, fallback, selected,
    };

    const B: usize = A + 0x400;
    const D: usize = A + 0xc00;
    const RCC: usize = 0x4002_1000;
    const FLASH: usize = 0x4002_2000;
    // One active-low bit per four pages. Protect pages 0..64 and leave the
    // two application slots writable. This firmware never alters option bytes.
    const LOADER_ONLY: u32 = 0xffff0000;
    // RCC_CSR flags (hk32f030m.h): RMVF=1<<24, SFTRSTF=1<<28, IWDGRSTF=1<<29.
    const RCC_CSR: usize = RCC + 0x24;
    const CSR_RMVF: u32 = 1 << 24;
    const CSR_SFTRSTF: u32 = 1 << 28;
    const CSR_IWDGRSTF: u32 = 1 << 29;
    #[inline(never)]
    fn field(reg: usize, mask: u32, value: u32) {
        write(reg, (read(reg) & !mask) | value)
    }
    #[inline(never)]
    fn tx(data: &[u8]) {
        send(data)
    }
    #[inline(never)]
    fn wait(ms: u32) {
        SysTickDelay.delay_ms(ms)
    }
    #[inline(always)]
    fn button_pressed() -> bool {
        let Ok(low) = PowerButton.is_low();
        low
    }
    #[inline(always)]
    fn set_led(on: bool) {
        let Ok(()) = StatusLed.set_state(PinState::from(!on));
    }
    #[inline(never)]
    fn lock_gpio(port: usize) {
        const LCKR: usize = 0x1c;
        write(port + LCKR, 0x0001_ffff);
        write(port + LCKR, 0x0000_ffff);
        write(port + LCKR, 0x0001_ffff);
        let _ = read(port + LCKR);
    }
    /// Arm HK32F030M software IWDG (~3.0 s at ~114 kHz LSI: /256 * 1335).
    /// Software-only via IWDG_KR; never touches Option Bytes.
    #[inline(never)]
    fn start_watchdog() {
        write(IWDG, 0x5555); // write access enable
        write(IWDG + 0x04, 6); // PR = /256
        write(IWDG + 0x08, 1335); // RLR (~3.0 s at 114 kHz LSI)
        write(IWDG, 0xaaaa); // reload counter
        write(IWDG, 0xcccc); // enable IWDG
    }
    fn init() -> bool {
        // SAFETY: reset path only. SysTick and UART are polled throughout.
        unsafe { asm!("cpsid i", options(nostack, nomem)) }
        let csr = read(RCC_CSR);
        write(RCC_CSR, csr | CSR_RMVF);
        let iwdg_reset = csr & CSR_IWDGRSTF != 0;
        let warm_reset = csr & (CSR_SFTRSTF | CSR_IWDGRSTF) != 0;
        // Enable GPIOA..D clocks and APB2 clocks (USART1, TIM1, ADC1) so all
        // LCM peripherals are ready before GPIOx_LCKR locks pin modes.
        field(RCC + 0x14, 0, 0x1e0000);
        field(RCC + 0x18, 0, (1 << 14) | (1 << 11) | (1 << 9));
        // PC3: power button (pull-up input); PC4: ADC1 (AF7 analog);
        // PC5: charge MOSFET (LOW); PC6/PC7: front/rear lights (LOW).
        field(C + 12, 3 << 6, 1 << 6);
        write(C + 0x28, 0xe0);
        field(C + 0x20, 0x000f_0000, 0x0007_0000);
        field(C, 0xffc0, 0x5700);
        // Latch PA2 high on physical start, warm/watchdog reset, or bench-ota.
        // PA1: status LED off; PA3: buzzer silent. Never enable charging (PC5).
        #[cfg(not(feature = "bench-ota"))]
        if !warm_reset {
            while !button_pressed() {
                core::hint::spin_loop()
            }
        }
        #[cfg(feature = "bench-ota")]
        let _ = warm_reset;
        let Ok(()) = Buzzer.set_low();
        // Atomically set PA1 (status LED off) and PA2 (power latch on) in one BSRR write.
        write(A + 0x18, 6);
        field(A, 0xfc, 0x54);

        // Vendor SystemInit uses HSI32, HCLK=PCLK, flash interface clock /8.
        field(FLASH, 7, 2);
        let trim = read(0x1fff_f820);
        if trim & (trim >> 16) == 0 {
            field(RCC, 0x3ff8, (trim & 0x7ff) << 3)
        }
        while read(RCC) & 2 == 0 {
            core::hint::spin_loop()
        }
        field(RCC + 0xe8, 0x7800, 7 << 11);
        field(RCC + 4, 0x7f3, 0);
        field(RCC + 0x30, 3, 0);
        // PB4: TIM1_CH2 (AF3) for headlight/taillight brightness PWM (PB5 SWCLK untouched).
        field(B + 0x20, 0x000f_0000, 0x0003_0000);
        field(B, 0x0000_0300, 0x0000_0200);
        write(TIM1 + 0x28, 31); // 32 MHz / 32 = 1 MHz
        write(TIM1 + 0x2c, 9999); // 100 Hz period
        write(TIM1 + 0x38, 9999); // CCR2 = 9999 (lights off at boot)
        write(TIM1 + 0x18, 0x7000); // OC2M = PWM2
        write(TIM1 + 0x04, 0x0400); // OIS2 = Set, OIS2N = Reset
        write(TIM1 + 0x20, 0x00f0); // CC2E | CC2P(Low) | CC2NE | CC2NP(Low)
        write(TIM1 + 0x44, 0x8000); // BDTR MOE
        write(TIM1 + 0x14, 1); // EGR UG
        write(TIM1, 1); // CR1 CEN
        // PD1/PD6: USART1 (AF1); PD2/PD3: ADC1 (AF7 analog); PD4: WS2812 output LOW.
        // PD5 (SWDIO) is strictly preserved.
        write(D + 0x28, 1 << 4);
        field(D + 0x20, 0x0f00_fff0, 0x0100_7710);
        field(D + 4, 0x42, 0x40);
        field(D + 8, 0x0300, 0x0100);
        field(D, 0x33fc, 0x21f8);
        write(UART, 0);
        write(UART + 12, 278); // 32 MHz / 115200
        write(UART, 13);
        write(TICK + 4, 31999);
        write(TICK + 8, 0);
        write(TICK, 5);
        iwdg_reset
    }

    // SAFETY: unique fixed marker checked by the factory packaging tool.
    #[used]
    #[unsafe(link_section = ".marker")]
    static MARKER: [u8; 8] = *b"PVLDR001";

    struct Flash;

    impl Storage for Flash {
        fn slots(&self) -> &Slots {
            // SAFETY: two contiguous 4 KiB slots in memory-mapped internal flash.
            // The exclusive replace borrow prevents reads across a write.
            unsafe { &*(SLOTS_BASE as *const Slots) }
        }
        fn replace(&mut self, slot: u8, page: u8, data: &[u8; PAGE_SIZE]) -> bool {
            let wrpr_ok = cfg!(feature = "bench-ota") || read(FLASH + 32) == LOADER_ONLY;
            if slot > 1 || usize::from(page) >= SLOT_SIZE / PAGE_SIZE || !wrpr_ok {
                return false;
            }
            let offset = usize::from(page) * PAGE_SIZE;
            let dest = SLOTS_BASE as usize + usize::from(slot) * SLOT_SIZE + offset;
            // SAFETY: page is aligned, range checked, and never in the loader.
            // Input is in RAM. No interrupts execute from flash during programming.
            if !unsafe { program(dest, data) } {
                return false;
            }
            data.iter().enumerate().all(|(i, byte)| {
                // SAFETY: programming finished and the checked page is readable.
                // Force a fresh flash read for each byte of the comparison.
                unsafe { core::ptr::read_volatile((dest + i) as *const u8) == *byte }
            })
        }
    }

    // SAFETY: copied into executable SRAM before use. This function and inlined
    // helpers must have no calls or constant data references into busy flash.
    #[inline(never)]
    #[unsafe(link_section = ".ramcode")]
    unsafe fn program(dest: usize, data: &[u8; PAGE_SIZE]) -> bool {
        const CR: usize = FLASH + 16;
        const SR: usize = FLASH + 12;
        #[inline(always)]
        fn ready() -> bool {
            while read(SR) & 1 != 0 {
                core::hint::spin_loop()
            }
            read(SR) & 0x14 == 0
        }
        if !ready() {
            return false;
        }
        write(FLASH + 4, 0x45670123);
        write(FLASH + 4, 0xcdef89ab);
        // Refuse if flash remained locked or any option-byte bit (OPTWRE/OPTER/OPTPG) is set.
        if read(CR) & 0x2b0 != 0 {
            return false;
        }
        write(SR, 0x34);
        write(CR, 2);
        write(FLASH + 20, dest as u32);
        write(CR, 0x42);
        let mut ok = ready();
        write(CR, 0);
        for (i, pair) in data.as_chunks::<2>().0.iter().enumerate() {
            if !ok {
                break;
            }
            write(CR, 1);
            // SAFETY: aligned halfword in the exclusively owned 128-byte page.
            unsafe {
                core::ptr::write_volatile(
                    (dest + 2 * i) as *mut u16,
                    u16::from_le_bytes([pair[0], pair[1]]),
                )
            }
            ok = ready();
            write(CR, 0);
        }
        write(CR, 128);
        ok
    }

    fn prepare_ram() {
        unsafe extern "C" {
            static ram_source: u8;
            static mut ram_start: u8;
            static ram_end: u8;
        }
        let dst = &raw mut ram_start;
        let n = (&raw const ram_end as usize) - (dst as usize);
        // SAFETY: linker reserves disjoint ROM and RAM regions of identical size.
        unsafe {
            core::ptr::copy_nonoverlapping(&raw const ram_source, dst, n);
            core::arch::asm!("dsb", "isb", options(nostack));
        }
    }

    #[inline(never)]
    fn maintenance(flash: &mut Flash, initial_polls: u16) {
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
            tx(req);
            count += 1;
            if receive(&mut rx, 150) != Some(RESPONSE_LEN) {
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
                            tx(frame);
                            wait(10);
                        }
                    }
                    return;
                }
            }
        }
    }

    // SAFETY: unique reset target. No mutable statics require initialization.
    #[unsafe(no_mangle)]
    pub extern "C" fn Reset() -> ! {
        let iwdg_reset = init();
        prepare_ram();
        let mut flash = Flash;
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
        let wrpr_ok = cfg!(feature = "bench-ota") || read(FLASH + 32) == LOADER_ONLY;
        let mut use_fallback = iwdg_reset || (1500..4000).contains(&held);
        if held == 4000 {
            set_led(true);
            while button_pressed() {
                core::hint::spin_loop()
            }
            if wrpr_ok {
                maintenance(&mut flash, 600);
                use_fallback = false;
            }
        } else if cfg!(feature = "bench-ota") && !use_fallback {
            // Brief bench-only boot poll window (~3 s) so an armed BLE bridge
            // can deliver an update immediately after reset without holding PC3.
            maintenance(&mut flash, 20)
        }
        let primary = selected(key, flash.slots());
        let prev = fallback(key, flash.slots());
        let (slot, watch) = match (use_fallback, prev, primary) {
            (true, Some((old, _)), _) => (old, false),
            (_, Some(_), Some((new, _))) => (new, true),
            (_, None, Some((only, _))) => (only, false),
            (_, _, None) => off(),
        };
        // Freeze GPIO pin modes, alternate functions, and pulls until reset.
        lock_gpio(A);
        lock_gpio(B);
        lock_gpio(C);
        lock_gpio(D);
        if watch {
            start_watchdog();
        }
        let address = SLOTS_BASE + u32::from(slot) * SLOT_SIZE as u32;
        // SAFETY: selected/fallback verified the slot and checked both vectors.
        // Reset MSP immediately before the non-returning branch.
        unsafe {
            core::arch::asm!(
                "ldr r1, [r0, #4]","ldr r0, [r0]","msr msp, r0","bx r1",
                in("r0") address,options(noreturn)
            )
        }
    }
}
