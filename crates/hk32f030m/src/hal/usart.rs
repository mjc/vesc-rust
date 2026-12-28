//! Polled `USART1` driver implementing `embedded-io::Write`.

use super::clock::Hsi32Clocks;
use super::mmio::{read, write};
pub use crate::regs::BaudDivider;
use crate::regs::{USART1_BASE, usart1};
use core::convert::Infallible;
use embedded_io::{ErrorType, Write};

/// Result of a single non-blocking poll of `USART1_ISR`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RxPoll {
    /// No byte ready and no line error.
    Empty,
    /// One byte was read from `USART1_RDR`.
    Byte(u8),
    /// A parity, framing, noise, or overrun error occurred and was cleared.
    Error,
}

/// Zero-sized capability proving `USART1` has been configured for `8N1` polling.
///
/// Obtained from [`Hsi32Clocks::start_uart1`] in a cold-boot loader, or
/// explicitly via [`Self::inherited`] in a separately linked application
/// inheriting the loader's configuration.
#[derive(Debug)]
pub struct Uart1Ready {
    _private: (),
}

const _: () = {
    assert!(core::mem::size_of::<Uart1Ready>() == 0);
};

impl Uart1Ready {
    #[inline]
    pub(crate) const fn new_unchecked() -> Self {
        Self { _private: () }
    }

    /// Construct a handle for `USART1` already initialized by the bootloader.
    ///
    /// # Safety
    ///
    /// Caller must guarantee `USART1EN` is enabled and `USART1` is configured
    /// for `8N1` TX+RX at the expected baud rate.
    #[must_use]
    pub const unsafe fn inherited() -> Self {
        Self { _private: () }
    }

    /// Block until `TXE` is set and write `bytes`.
    #[inline]
    #[allow(clippy::unused_self)] // typestate token proves USART1 init
    pub fn write_bytes(&self, bytes: &[u8]) {
        Usart1::write_bytes(bytes);
    }

    /// Poll `USART1_ISR` once without blocking.
    #[inline]
    #[must_use]
    #[allow(clippy::unused_self)] // typestate token proves USART1 init
    pub fn poll_rx(&self) -> RxPoll {
        Usart1::poll_rx()
    }

    /// Block until `USART1_ISR.TC` signals transmission completion.
    ///
    /// Requires `USART1` to be clocked and enabled (`TC` resets to `1` on
    /// HK32F030M/STM32F0 hardware and clears while shifting out a frame). Host
    /// emulators mocking `USART1_ISR` must assert [`usart1::ISR_TC`] if calling
    /// `flush`.
    #[inline]
    #[allow(clippy::unused_self)] // typestate token proves USART1 init
    pub fn flush(&self) {
        Usart1::flush_tc();
    }
}

impl ErrorType for Uart1Ready {
    type Error = Infallible;
}

impl Write for Uart1Ready {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        self.write_bytes(buf);
        Ok(buf.len())
    }

    fn flush(&mut self) -> Result<(), Self::Error> {
        Uart1Ready::flush(self);
        Ok(())
    }
}

/// Polled `USART1` peripheral (`PD1` TX / `PD6` RX on HK32F030M LCM boards).
#[derive(Clone, Copy, Debug, Default)]
pub struct Usart1;

impl Usart1 {
    /// Configure `USART1` at a validated [`BaudDivider`] (`8N1` TX+RX).
    ///
    /// Requires `&Hsi32Clocks` so `PCLK = 32 MHz` is active before programming `BRR`.
    pub fn init(_clocks: &Hsi32Clocks, brr: BaudDivider) {
        // SAFETY: loader-only `USART1` initialization after `USART1EN` clock gate.
        unsafe {
            write(USART1_BASE + usart1::CR1, 0);
            write(USART1_BASE + usart1::BRR, brr.raw());
            write(USART1_BASE + usart1::CR1, usart1::CR1_ENABLE_TX_RX);
        }
    }

    /// Block until `TXE` is set and write `bytes`.
    #[inline(never)]
    pub fn write_bytes(bytes: &[u8]) {
        for &b in bytes {
            // SAFETY: polling `USART1_ISR.TXE` and writing `USART1_TDR`.
            unsafe {
                while read(USART1_BASE + usart1::ISR) & usart1::ISR_TXE == 0 {}
                write(USART1_BASE + usart1::TDR, u32::from(b));
            }
        }
    }

    /// Block until `USART1_ISR.TC` (bit 6) signals that the last frame has
    /// left the shift register.
    ///
    /// Only call after `USART1` is clocked and enabled; `TC` resets to `1` on
    /// real hardware so calling this before any write returns immediately. Host
    /// emulators mocking `USART1_ISR` must assert [`usart1::ISR_TC`] if calling
    /// `flush`.
    #[inline]
    pub fn flush_tc() {
        // SAFETY: polling read-only `USART1_ISR.TC` on enabled `USART1`.
        unsafe { while read(USART1_BASE + usart1::ISR) & usart1::ISR_TC == 0 {} }
    }

    /// Poll `USART1_ISR` once without blocking.
    #[inline]
    #[must_use]
    pub fn poll_rx() -> RxPoll {
        // SAFETY: polling `USART1_ISR`, clearing line errors via `ICR`, reading `RDR`.
        unsafe {
            let status = read(USART1_BASE + usart1::ISR);
            if status & usart1::ISR_ERRORS != 0 {
                write(USART1_BASE + usart1::ICR, usart1::ISR_ERRORS);
                let _ = read(USART1_BASE + usart1::RDR);
                return RxPoll::Error;
            }
            if status & usart1::ISR_RXNE == 0 {
                return RxPoll::Empty;
            }
            RxPoll::Byte(read(USART1_BASE + usart1::RDR).to_le_bytes()[0])
        }
    }
}

impl ErrorType for Usart1 {
    type Error = Infallible;
}

impl Write for Usart1 {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        Self::write_bytes(buf);
        Ok(buf.len())
    }

    fn flush(&mut self) -> Result<(), Self::Error> {
        Self::flush_tc();
        Ok(())
    }
}
