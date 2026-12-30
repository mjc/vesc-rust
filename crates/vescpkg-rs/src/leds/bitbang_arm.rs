//! ARMv7E-M (Cortex-M4/M7) half of [`Ws2812Bitbang`](super::Ws2812Bitbang): the
//! data line, the `DWT->CYCCNT` cycle counter and the per-bit transmit loop.
//!
//! Cores without `DWT->CYCCNT` (such as ARMv6-M) fail cleanly with
//! [`Ws2812BitbangError::CycleCounterUnavailable`](super::Ws2812BitbangError::CycleCounterUnavailable).

use core::arch::asm;
use core::hint::spin_loop;
use core::ptr;

use super::{BitbangTimingCycles, CALIBRATED_CYCLES_PER_US, FrameAborted, bsrr_masks};
use crate::stm32::Stm32Pad;
use crate::{DigitalPin, FirmwareClock, HighResInstant};

const COREDEBUG_DEMCR: *mut u32 = ptr::without_provenance_mut(0xE000_EDFC);
const COREDEBUG_DEMCR_TRCENA: u32 = 1 << 24;
const DWT_CTRL: *mut u32 = ptr::without_provenance_mut(0xE000_1000);
const DWT_CTRL_CYCCNTENA: u32 = 1 << 0;
const DWT_CYCCNT: *const u32 = ptr::without_provenance(0xE000_1004);
const DWT_LAR: *mut u32 = ptr::without_provenance_mut(0xE000_1FB0);
const DWT_LAR_UNLOCK: u32 = 0xC5AC_CE55;

/// Bounds every wait on the firmware clock, in case it has stopped.
const MAX_SPINS: u32 = 250_000;
/// How long calibration compares the cycle counter with the firmware clock.
/// 500 µs bounds the 512-cycle `at_cycle` bracket to about ±1% even at 48 MHz
/// (±0.3% at 168 MHz).
const CALIBRATION_US: u16 = 500;

/// One pin's atomic set and reset bits in `GPIOx_BSRR`.
///
/// Holding one is proof of exclusive ownership of the pin, so driving it is safe.
pub(super) struct DataLine {
    bsrr: *mut u32,
    set: u32,
    reset: u32,
}

// SAFETY: the pin is exclusively owned, and `GPIOx_BSRR` writes are atomic with
// respect to other pins on the port.
unsafe impl Send for DataLine {}

impl DataLine {
    /// # Safety
    ///
    /// The caller must exclusively own `pin` for as long as the line exists.
    pub(super) unsafe fn for_pin(pin: DigitalPin) -> Option<Self> {
        // SAFETY: forwarded to the caller.
        unsafe { Self::for_pad(&Stm32Pad::from_pin(pin)?) }
    }

    /// # Safety
    ///
    /// The caller must exclusively own `pad` for as long as the line exists.
    pub(super) unsafe fn for_pad(pad: &Stm32Pad) -> Option<Self> {
        let (set, reset) = bsrr_masks(pad.pin())?;
        Some(Self {
            bsrr: pad.bsrr_ptr(),
            set,
            reset,
        })
    }

    #[inline]
    fn low(&self) {
        // SAFETY: `bsrr` is a live register, and `reset` only affects our own pin.
        unsafe { self.bsrr.write_volatile(self.reset) }
    }
}

/// Masks interrupts until dropped, then restores the previous `PRIMASK`.
struct InterruptsMasked {
    primask: u32,
}

impl InterruptsMasked {
    #[inline]
    fn new() -> Self {
        let primask: u32;
        // SAFETY: saves and sets `PRIMASK`, which `drop` restores. Omitting
        // `nomem` keeps the pin writes inside the critical section.
        unsafe {
            asm!(
                "mrs {primask}, PRIMASK",
                "cpsid i",
                primask = out(reg) primask,
                options(nostack, preserves_flags),
            );
        }
        Self { primask }
    }
}

impl Drop for InterruptsMasked {
    #[inline]
    fn drop(&mut self) {
        // SAFETY: restores the value `new` saved. Omitting `nomem` keeps the pin
        // writes inside the critical section.
        unsafe {
            asm!(
                "msr PRIMASK, {primask}",
                primask = in(reg) self.primask,
                options(nostack, preserves_flags),
            );
        }
    }
}

/// When the last pulse rose and fell, in CPU cycles.
struct Pulse {
    rise: u32,
    fall: u32,
}

/// Send one frame, leaving the line low whether or not it completes.
///
/// Bit 0 can see a few extra cycles of cold flash fetch on Cortex-M4 before the
/// loop sits in the ART cache; subsequent bits run hot.
#[inline(never)]
pub(super) fn transmit(
    line: &DataLine,
    timing: &BitbangTimingCycles,
    bytes: &[u8],
) -> Result<(), FrameAborted> {
    line.low();
    let Some((&first, rest)) = bytes.split_first() else {
        return Ok(());
    };
    let bit_cycles = |byte: u8, bit: u32| {
        if byte & (1 << bit) == 0 {
            timing.t0h
        } else {
            timing.t1h
        }
    };
    // Peel bit 0 so the loop never carries an `Option<Pulse>` tag.
    let mut pulse = send_pulse(line, bit_cycles(first, u8::BITS - 1), 0, u32::MAX)?;
    for bit in (0..u8::BITS - 1).rev() {
        wait_out_low_gap(timing, &pulse)?;
        pulse = send_pulse(line, bit_cycles(first, bit), pulse.fall, timing.max_low)?;
    }
    for &byte in rest {
        for bit in (0..u8::BITS).rev() {
            wait_out_low_gap(timing, &pulse)?;
            pulse = send_pulse(line, bit_cycles(byte, bit), pulse.fall, timing.max_low)?;
        }
    }
    Ok(())
}

/// Wait, with interrupts enabled, until the next bit may start.
#[inline]
fn wait_out_low_gap(timing: &BitbangTimingCycles, pulse: &Pulse) -> Result<(), FrameAborted> {
    loop {
        let now = cycle_count();
        let low = now.wrapping_sub(pulse.fall);
        if low > timing.max_low {
            return Err(FrameAborted);
        }
        if now.wrapping_sub(pulse.rise) >= timing.period && low >= timing.min_low {
            return Ok(());
        }
    }
}

/// Send one high pulse with interrupts masked.
///
/// Kept out-of-line so `bsrr`, `set`, `reset`, and `DWT->CYCCNT` stay in
/// registers without competing with `transmit`'s loop state. The call overhead
/// lands inside the inter-bit low gap.
#[inline(never)]
fn send_pulse(
    line: &DataLine,
    high_cycles: u32,
    prev_fall: u32,
    max_low: u32,
) -> Result<Pulse, FrameAborted> {
    let bsrr = line.bsrr;
    let set = line.set;
    let reset = line.reset;
    let _masked = InterruptsMasked::new();
    // An interrupt may have run after the gap check but before masking. Keeping
    // this check before `bsrr.write_volatile(set)` also absorbs Cortex-M4's
    // one-instruction `cpsid i` skid without adding an `ISB`.
    if cycle_count().wrapping_sub(prev_fall) > max_low {
        return Err(FrameAborted);
    }
    let rise = cycle_count();
    let deadline = rise.wrapping_add(high_cycles);
    // SAFETY: `bsrr` is a live register, and `set`/`reset` only affect our own pin.
    unsafe { bsrr.write_volatile(set) };
    while cycle_count().wrapping_sub(deadline).cast_signed() < 0 {}
    // SAFETY: see above.
    unsafe { bsrr.write_volatile(reset) };
    Ok(Pulse {
        rise,
        fall: cycle_count(),
    })
}

pub(super) fn now(clock: FirmwareClock) -> HighResInstant {
    clock.high_res_now()
}

/// Wait, with interrupts enabled, until `micros` have passed since `start`.
/// Returns `false` if the clock appears to have stopped.
pub(super) fn wait_since(clock: FirmwareClock, start: HighResInstant, micros: u16) -> bool {
    let seconds = f32::from(micros) * 1.0e-6;
    (0..MAX_SPINS).any(|_| {
        spin_loop();
        clock.high_res_elapsed_since(start).as_seconds() >= seconds
    })
}

/// Measure the CPU clock in cycles per microsecond.
#[inline(never)]
pub(super) fn calibrate_cycles_per_us(clock: FirmwareClock) -> Option<u32> {
    enable_cycle_counter()?;
    let (start, first) = at_cycle(|| clock.high_res_now())?;
    if !wait_since(clock, start, CALIBRATION_US) {
        return None;
    }
    let (elapsed, last) = at_cycle(|| clock.high_res_elapsed_since(start))?;
    let micros = elapsed.as_seconds() * 1.0e6;
    if !(400.0..=10_000.0).contains(&micros) {
        return None;
    }
    let micros = vesc_protocol::buffer::saturating_trunc_f32_to_u32(micros + 0.5);
    let cycles = last.wrapping_sub(first);
    let cycles_per_us = cycles.saturating_add(micros / 2).checked_div(micros)?;
    CALIBRATED_CYCLES_PER_US
        .contains(&cycles_per_us)
        .then_some(cycles_per_us)
}

/// Pair a clock reading with the cycle count at which it was taken, trying again
/// if an interrupt separated the two.
fn at_cycle<T>(read: impl Fn() -> T) -> Option<(T, u32)> {
    (0..8).find_map(|_| {
        let before = cycle_count();
        let value = read();
        let span = cycle_count().wrapping_sub(before);
        (span <= 512).then(|| (value, before.wrapping_add(span / 2)))
    })
}

/// Start `DWT->CYCCNT` if it is stopped, and check that it counts.
fn enable_cycle_counter() -> Option<()> {
    // SAFETY: all three are Cortex-M4/M7 debug registers. Unlocking `DWT->LAR`
    // is required on Cortex-M7 without a debugger and ignored (RAZ/WI) on M4.
    // Setting these bits twice is harmless, and other bits keep their value, so
    // a debugger is not disturbed.
    unsafe {
        set_bits(COREDEBUG_DEMCR, COREDEBUG_DEMCR_TRCENA);
        DWT_LAR.write_volatile(DWT_LAR_UNLOCK);
        set_bits(DWT_CTRL, DWT_CTRL_CYCCNTENA);
    }
    let start = cycle_count();
    (0..64).any(|_| cycle_count() != start).then_some(())
}

/// # Safety
///
/// `register` must be a readable and writable register, and setting `bits` in it
/// must be sound.
unsafe fn set_bits(register: *mut u32, bits: u32) {
    // SAFETY: forwarded to the caller.
    unsafe { register.write_volatile(register.read_volatile() | bits) }
}

#[inline]
fn cycle_count() -> u32 {
    // SAFETY: `DWT->CYCCNT` is a readable Cortex-M4 register without read effects.
    unsafe { DWT_CYCCNT.read_volatile() }
}
