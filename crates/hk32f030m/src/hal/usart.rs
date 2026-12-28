//! Polled `USART1` driver implementing `embedded-io::Write` (`PD1` TX / `PD6` RX
//! on HK32F030M LCM boards).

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

/// Zero-sized capability proving `USART1` has been clocked and configured for
/// `8N1` polling.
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
    /// Configure `USART1` at a validated [`BaudDivider`] (`8N1` TX+RX).
    ///
    /// Caller (`Hsi32Clocks::start_uart1`) enables `USART1EN` first.
    pub(crate) fn init(_clocks: &Hsi32Clocks, brr: BaudDivider) -> Self {
        // SAFETY: loader-only `USART1` initialization after `USART1EN` clock gate.
        unsafe {
            write(USART1_BASE + usart1::CR1, 0);
            write(USART1_BASE + usart1::BRR, brr.raw());
            write(USART1_BASE + usart1::CR1, usart1::CR1_ENABLE_TX_RX);
        }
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

    /// Return `true` if `USART1_ISR.TXE` (bit 7) is set (transmit buffer empty).
    #[inline]
    #[must_use]
    #[allow(clippy::unused_self)] // typestate token proves USART1 init
    pub fn is_tx_empty(&self) -> bool {
        // SAFETY: reading read-only status register `USART1_ISR`.
        unsafe { read(USART1_BASE + usart1::ISR) & usart1::ISR_TXE != 0 }
    }

    /// Non-blocking single-byte transmit attempt.
    ///
    /// Returns `true` if `TXE` was set and `byte` was written to `USART1_TDR`.
    #[inline]
    #[must_use]
    #[allow(clippy::unused_self)] // typestate token proves USART1 init
    pub fn try_write_byte(&self, byte: u8) -> bool {
        if !self.is_tx_empty() {
            return false;
        }
        // SAFETY: `TXE` is set, so `USART1_TDR` accepts a byte.
        unsafe { write(USART1_BASE + usart1::TDR, u32::from(byte)) };
        true
    }

    /// Block unconditionally until `TXE` is set and write every byte in `bytes`.
    ///
    /// Because `Error = Infallible`, a stalled or disabled transmitter spins
    /// forever. Recovery-sensitive callers should poll [`Self::try_write_byte`]
    /// with a deadline instead.
    #[inline(never)]
    #[allow(clippy::unused_self)] // typestate token proves USART1 init
    pub fn write_bytes(&self, bytes: &[u8]) {
        for &b in bytes {
            // SAFETY: polling `USART1_ISR.TXE` and writing `USART1_TDR`.
            unsafe {
                while read(USART1_BASE + usart1::ISR) & usart1::ISR_TXE == 0 {}
                write(USART1_BASE + usart1::TDR, u32::from(b));
            }
        }
    }

    /// Poll `USART1_ISR` once without blocking.
    #[inline]
    #[must_use]
    #[allow(clippy::unused_self)] // typestate token proves USART1 init
    pub fn poll_rx(&self) -> RxPoll {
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

    /// Return `true` if `USART1_ISR.TC` (bit 6) indicates transmission completion.
    #[inline]
    #[must_use]
    #[allow(clippy::unused_self)] // typestate token proves USART1 init
    pub fn is_tx_complete(&self) -> bool {
        // SAFETY: reading read-only status register `USART1_ISR`.
        unsafe { read(USART1_BASE + usart1::ISR) & usart1::ISR_TC != 0 }
    }

    /// Block unconditionally until `USART1_ISR.TC` (bit 6) signals that the last
    /// frame has left the shift register.
    ///
    /// Because `Error = Infallible`, a stalled or disabled transmitter spins
    /// forever; recovery-sensitive callers should poll [`Self::is_tx_complete`]
    /// with a deadline. `TC` resets to `1` on HK32F030M/STM32F0 hardware and
    /// clears while shifting out a frame. Host emulators mocking `USART1_ISR`
    /// must assert [`usart1::ISR_TC`] if calling `flush`.
    #[inline]
    pub fn flush(&self) {
        while !self.is_tx_complete() {}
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
