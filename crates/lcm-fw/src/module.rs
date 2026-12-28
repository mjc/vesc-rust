//! Single-owner UART and lighting state for community LCM boards.

#![forbid(unsafe_code)]

use lcm_core::{Board, Display, Error, Lights, Link, MAX_FRAME};
use vesc_protocol::push_short_frame_byte;

/// Persistent state for one board. Call from a single foreground driver.
pub struct Module {
    link: Link,
    display: Display,
    buf: [u8; MAX_FRAME],
    used: usize,
    lights: Lights,
}

impl Default for Module {
    fn default() -> Self {
        Self {
            link: Link::default(),
            display: Display::default(),
            buf: [0; MAX_FRAME],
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
    ///
    /// CRC verification is deferred to [`Link::receive`] so each frame is
    /// validated exactly once, matching `board::receive_short_frame`.
    pub fn push(&mut self, board: Board, byte: u8) -> Result<Option<&Lights>, Error> {
        let Some(len) = push_short_frame_byte(&mut self.buf, &mut self.used, byte, false)
            .map_err(|_| Error::Frame)?
        else {
            return Ok(None);
        };
        let frame = self.buf.get(..len).ok_or(Error::Frame)?;
        let Some(sample) = self.link.receive(frame)? else {
            return Ok(None);
        };
        self.display.render_into(board, &sample, &mut self.lights);
        Ok(Some(&self.lights))
    }
}
