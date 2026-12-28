//! Single-owner UART and lighting state for community LCM boards.

#![forbid(unsafe_code)]

use lcm_core::{Board, Display, Error, Lights, Link, MAX_FRAME};
use vesc_protocol::ShortFrameDecoder;

/// Persistent state for one board. Call from a single foreground driver.
#[derive(Default)]
pub struct Module {
    link: Link,
    display: Display,
    decoder: ShortFrameDecoder<MAX_FRAME>,
    lights: Lights,
}

impl Module {
    /// Begin a new poll after completion or timeout, discarding partial data.
    pub fn request(&mut self, board: Board) -> &[u8] {
        self.decoder.reset();
        self.link.request(board)
    }

    /// Feed one byte. Complete, validated telemetry produces a new target.
    pub fn push(&mut self, board: Board, byte: u8) -> Result<Option<&Lights>, Error> {
        let Some(frame) = self.decoder.push(byte).map_err(|_| Error::Frame)? else {
            return Ok(None);
        };
        let Some(sample) = self.link.receive(frame)? else {
            return Ok(None);
        };
        self.lights = self.display.render(board, &sample);
        Ok(Some(&self.lights))
    }
}
