//! HK32F030M register layout from HKMicroChip DFP 1.0.17, board pins from
//! surfdado/floatwheel 5e64fdc21 LCM/Code/Drive. Single owner, no interrupts.

use core::convert::Infallible;
use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{ErrorType, InputPin, OutputPin};

// ARM EABI memory helpers for this single-core Thumb target. Volatile byte
// accesses prevent LLVM from lowering these loops back into recursive
// __aeabi_memcpy / __aeabi_memset calls while keeping the helpers compact.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn __aeabi_memcpy(dst: *mut u8, src: *const u8, mut n: usize) {
    while n != 0 {
        n -= 1;
        // SAFETY: caller guarantees valid non-overlapping byte ranges of length n.
        unsafe { dst.add(n).write_volatile(src.add(n).read_volatile()) };
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn __aeabi_memcpy4(dst: *mut u8, src: *const u8, n: usize) {
    // SAFETY: byte copy covers word-aligned inputs.
    unsafe { __aeabi_memcpy(dst, src, n) }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn __aeabi_memcpy8(dst: *mut u8, src: *const u8, n: usize) {
    // SAFETY: byte copy covers doubleword-aligned inputs.
    unsafe { __aeabi_memcpy(dst, src, n) }
}

#[inline(never)]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn __aeabi_memset(dst: *mut u8, mut n: usize, c: i32) {
    let byte = c as u8;
    while n != 0 {
        n -= 1;
        // SAFETY: caller guarantees valid writable byte range of length n.
        unsafe { dst.add(n).write_volatile(byte) };
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn __aeabi_memset4(dst: *mut u8, n: usize, c: i32) {
    // SAFETY: byte fill covers word-aligned inputs.
    unsafe { __aeabi_memset(dst, n, c) }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn __aeabi_memset8(dst: *mut u8, n: usize, c: i32) {
    // SAFETY: byte fill covers doubleword-aligned inputs.
    unsafe { __aeabi_memset(dst, n, c) }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn __aeabi_memclr(dst: *mut u8, n: usize) {
    // SAFETY: zero fill delegates to __aeabi_memset.
    unsafe { __aeabi_memset(dst, n, 0) }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn __aeabi_memclr4(dst: *mut u8, n: usize) {
    // SAFETY: zero fill covers word-aligned inputs.
    unsafe { __aeabi_memset(dst, n, 0) }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn __aeabi_memclr8(dst: *mut u8, n: usize) {
    // SAFETY: zero fill covers doubleword-aligned inputs.
    unsafe { __aeabi_memset(dst, n, 0) }
}

#[cfg(any(
    feature = "xrv",
    feature = "gtv",
    feature = "adv-p42a",
    feature = "adv-dg40"
))]
compile_error!("the LCM binaries currently support pintv and adv2 board features");

#[repr(C)]
#[derive(Clone, Copy)]
union Vector {
    sp: u32,
    handler: unsafe extern "C" fn() -> !,
}

unsafe extern "C" {
    fn Reset() -> !;
}

// SAFETY: linker places these 48 words first. The application inherits masked
// interrupts and the loader vectors. Both images stop on unexpected faults.
#[used]
#[unsafe(link_section = ".vectors")]
static VECTORS: [Vector; 48] = {
    let mut table = [Vector { handler: Halt }; 48];
    table[0] = Vector { sp: 0x2000_0800 };
    table[1] = Vector { handler: Reset };
    table
};

// SAFETY: only vector target of this name in the linked binary.
#[unsafe(no_mangle)]
extern "C" fn Halt() -> ! {
    loop {
        core::hint::spin_loop()
    }
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    Halt()
}

pub const A: usize = 0x4800_0000;
pub const C: usize = A + 0x800;
#[allow(dead_code)]
pub const D: usize = A + 0xc00;

#[allow(dead_code)]
pub const IWDG: usize = 0x4000_3000;
#[allow(dead_code)]
pub const TIM1: usize = 0x4001_2c00;
pub const UART: usize = 0x4001_3800;
pub const TICK: usize = 0xe000_e010;

/// Reload the HK32F030M independent watchdog (`IWDG_KR = 0xAAAA`).
/// Harmless no-op if the loader did not arm IWDG for this boot.
#[inline(always)]
#[allow(dead_code)]
pub fn pet_watchdog() {
    write(IWDG, 0xaaaa);
}

// Only private register constants and the factory trim word reach these helpers.
#[inline(always)]
pub fn read(addr: usize) -> u32 {
    // SAFETY: all call sites use readable, word-aligned HK32 registers or trim.
    unsafe { core::ptr::read_volatile(addr as *const u32) }
}
#[inline(always)]
pub fn write(addr: usize, value: u32) {
    // SAFETY: all call sites use aligned writable registers owned by this loop.
    unsafe { core::ptr::write_volatile(addr as *mut u32, value) }
}

/// Active-low power button input on `PC3` (internal pull-up: low when pressed).
#[allow(dead_code)]
pub struct PowerButton;

impl ErrorType for PowerButton {
    type Error = Infallible;
}

impl InputPin for PowerButton {
    #[inline(always)]
    fn is_high(&mut self) -> Result<bool, Self::Error> {
        Ok(read(C + 0x10) & 8 != 0)
    }

    #[inline(always)]
    fn is_low(&mut self) -> Result<bool, Self::Error> {
        Ok(read(C + 0x10) & 8 == 0)
    }
}

/// Active-low status LED output on `PA1` (low turns the LED on).
#[allow(dead_code)]
pub struct StatusLed;

impl ErrorType for StatusLed {
    type Error = Infallible;
}

impl OutputPin for StatusLed {
    #[inline(always)]
    fn set_low(&mut self) -> Result<(), Self::Error> {
        write(A + 0x28, 2);
        Ok(())
    }

    #[inline(always)]
    fn set_high(&mut self) -> Result<(), Self::Error> {
        write(A + 0x18, 2);
        Ok(())
    }
}

/// Active-high buzzer output on `PA3`.
#[allow(dead_code)]
pub struct Buzzer;

impl ErrorType for Buzzer {
    type Error = Infallible;
}

impl OutputPin for Buzzer {
    #[inline(always)]
    fn set_low(&mut self) -> Result<(), Self::Error> {
        write(A + 0x28, 1 << 3);
        Ok(())
    }

    #[inline(always)]
    fn set_high(&mut self) -> Result<(), Self::Error> {
        write(A + 0x18, 1 << 3);
        Ok(())
    }
}

/// Active-high power-latch output on `PA2`.
#[allow(dead_code)]
pub struct PowerLatch;

impl ErrorType for PowerLatch {
    type Error = Infallible;
}

impl OutputPin for PowerLatch {
    #[inline(always)]
    fn set_low(&mut self) -> Result<(), Self::Error> {
        write(A + 0x28, 1 << 2);
        Ok(())
    }

    #[inline(always)]
    fn set_high(&mut self) -> Result<(), Self::Error> {
        write(A + 0x18, 1 << 2);
        Ok(())
    }
}

/// Blocking millisecond delay backed by the 1 ms Cortex-M0 SysTick counter.
#[allow(dead_code)]
pub struct SysTickDelay;

impl DelayNs for SysTickDelay {
    #[inline(always)]
    fn delay_ns(&mut self, ns: u32) {
        delay(ns.div_ceil(1_000_000));
    }

    #[inline(always)]
    fn delay_us(&mut self, us: u32) {
        delay(us.div_ceil(1_000));
    }

    #[inline(always)]
    fn delay_ms(&mut self, ms: u32) {
        delay(ms);
    }
}

#[inline(always)]
#[allow(dead_code)]
pub fn pressed() -> bool {
    let Ok(low) = PowerButton.is_low();
    low
}
#[inline(always)]
#[allow(dead_code)]
pub fn led(on: bool) {
    let Ok(()) = if on {
        StatusLed.set_low()
    } else {
        StatusLed.set_high()
    };
}
#[inline(always)]
#[allow(dead_code)]
pub fn buzzer(on: bool) {
    let Ok(()) = if on {
        Buzzer.set_high()
    } else {
        Buzzer.set_low()
    };
}
/// Set headlight/taillight direction (`PC6`/`PC7`) and `TIM1_CH2` brightness (`PB4`).
/// Matches Floatwheel `Set_Headlights_Brightness` polarity: `CCR2 = 9999` is off, `0` is max.
#[allow(dead_code)]
pub fn set_headlights(level: i8) {
    #[inline(never)]
    fn enable_forward() {
        write(C + 0x18, 1 << 7);
    }
    #[inline(never)]
    fn enable_reverse() {
        write(C + 0x18, 1 << 6);
    }
    write(C + 0x28, 0xc0);
    if level == 0 {
        write(TIM1 + 0x38, 9999);
        return;
    }
    if level > 0 {
        enable_forward();
    } else {
        enable_reverse();
    }
    let pct = u32::from(level.unsigned_abs().min(100));
    write(TIM1 + 0x38, 9999 - pct * 99);
}
/// Bitbang 10 RGB pixels (GRB wire order) onto `PD4` at 32 MHz HSI (interrupts masked).
#[allow(dead_code)]
#[inline(never)]
pub fn ws2812_show(pixels: &[[u8; 3]; 10]) {
    #[inline(never)]
    fn send_byte(mut byte: u8) {
        let mut bits = 8u8;
        while bits != 0 {
            if byte & 0x80 != 0 {
                // ~750 ns high (8 volatile writes at 32 MHz, matching Floatwheel io_ws2812.c)
                write(D + 0x18, 1 << 4);
                write(D + 0x18, 1 << 4);
                write(D + 0x18, 1 << 4);
                write(D + 0x18, 1 << 4);
                write(D + 0x18, 1 << 4);
                write(D + 0x18, 1 << 4);
                write(D + 0x18, 1 << 4);
                write(D + 0x18, 1 << 4);
            } else {
                // ~250 ns high (3 volatile writes at 32 MHz)
                write(D + 0x18, 1 << 4);
                write(D + 0x18, 1 << 4);
                write(D + 0x18, 1 << 4);
            }
            write(D + 0x28, 1 << 4);
            byte <<= 1;
            bits -= 1;
        }
    }
    // Reset pulse (>80 us low) before latching new frame. Avoid spin_loop()
    // because Unicorn's Cortex-M0 model rejects Thumb `yield` (0xbf10).
    for _ in 0..512 {
        write(D + 0x28, 1 << 4);
    }
    for &[r, g, b] in pixels {
        send_byte(g);
        send_byte(r);
        send_byte(b);
    }
    write(D + 0x28, 1 << 4);
}
#[inline(always)]
pub fn off() -> ! {
    let Ok(()) = StatusLed.set_high();
    let Ok(()) = Buzzer.set_low();
    set_headlights(0);
    let Ok(()) = PowerLatch.set_low();
    Halt()
}

pub fn tick() -> bool {
    read(TICK) & 0x10000 != 0
}
pub fn delay(mut ms: u32) {
    while ms != 0 {
        if tick() {
            ms -= 1;
        }
    }
}
pub fn send(data: &[u8]) {
    for &b in data {
        while read(UART + 0x1c) & 0x80 == 0 {}
        write(UART + 0x28, u32::from(b));
    }
}
pub fn receive(bytes: &mut [u8], mut ms: u32) -> Option<usize> {
    if bytes.len() < 5 {
        return None;
    }
    let mut n = 0;
    let mut total = bytes.len();
    while ms != 0 {
        if tick() {
            ms -= 1;
        }
        let status = read(UART + 0x1c);
        if status & 15 != 0 {
            write(UART + 0x20, 15);
            let _ = read(UART + 0x24);
            return None;
        }
        if status & 32 == 0 {
            continue;
        }
        let b = read(UART + 0x24) as u8;
        if n == 0 && b != 2 {
            continue;
        }
        if n == 1 {
            total = usize::from(b) + 5;
            if total > bytes.len() {
                return None;
            }
        }
        *bytes.get_mut(n)? = b;
        n += 1;
        if n == total {
            return Some(n);
        }
    }
    None
}
