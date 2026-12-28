//! Single-owner UART and lighting state for community LCM boards.
#![no_std]
#![forbid(unsafe_code)]

use lcm_core::{Board, Display, Error, Lights, Link, MAX_FRAME};

/// Persistent state for one board. Call from a single foreground driver.
pub struct Module {
    link: Link,
    display: Display,
    rx: [u8; MAX_FRAME],
    used: usize,
    lights: Lights,
}

impl Default for Module {
    fn default() -> Self {
        Self {
            link: Link::default(),
            display: Display::default(),
            rx: [0; MAX_FRAME],
            used: 0,
            lights: Lights::default(),
        }
    }
}

impl Module {
    /// Begin a new poll after completion or timeout, discarding partial data.
    pub fn request(&mut self, board: Board) -> &[u8] {
        self.used = 0;
        self.link.request(board)
    }

    /// Feed one byte. Complete, validated telemetry produces a new target.
    pub fn push(&mut self, board: Board, byte: u8) -> Result<Option<&Lights>, Error> {
        if self.used == 0 && byte != 2 {
            return Ok(None);
        }
        if self.used == 1 && (byte == 0 || usize::from(byte) > MAX_FRAME - 5) {
            self.used = 0;
            return Err(Error::Frame);
        }
        self.rx[self.used] = byte;
        self.used += 1;
        if self.used < 2 || self.used < usize::from(self.rx[1]) + 5 {
            return Ok(None);
        }
        let len = core::mem::take(&mut self.used);
        let Some(sample) = self.link.receive(&self.rx[..len])? else {
            return Ok(None);
        };
        self.lights = self.display.render(board, &sample);
        Ok(Some(&self.lights))
    }
}

#[cfg(test)]
mod tests;

/// LCM recovery protocol and boot selection.
pub use lcm_protocol::recovery;

/// Conservative power-off policy for the minimal bench application.
pub mod power;
