//! Direct 115200-baud UART and `unix:` socket updater for the LCM recovery loader.

use anyhow::{Context, Result, bail, ensure};
use lcm_protocol::recovery::{
    CONFIRM_LEN, FRAME_START, Key, REQUEST_LEN, SendStep, Sender, Slots, VerifiedImages,
    provisioned,
};
use std::{
    io::{ErrorKind, Read, Write},
    time::{Duration, Instant},
};

const BAUD: u32 = 115_200;
const IO_TIMEOUT: Duration = Duration::from_millis(250);
const SESSION_TIMEOUT: Duration = Duration::from_secs(90);

pub(super) fn transfer(
    mut port: impl Read + Write,
    key: &Key,
    images: &Slots,
    timeout: Duration,
) -> Result<()> {
    let verified = VerifiedImages::verify(key, images)?;
    let deadline = Instant::now() + timeout;
    let mut window = [0u8; CONFIRM_LEN];
    let mut sender = Sender::default();

    while Instant::now() < deadline {
        // A payload byte (e.g. version 2 or HMAC tag data) can look like a
        // start delimiter. Keep overlapping candidates until a complete 48-byte
        // CONFIRM or trailing 16-byte poll passes validation.
        window.rotate_left(1);
        match port.read_exact(&mut window[CONFIRM_LEN - 1..]) {
            Ok(()) => {}
            Err(err)
                if err.kind() == ErrorKind::TimedOut || err.kind() == ErrorKind::WouldBlock =>
            {
                window.fill(0);
                continue;
            }
            Err(err) => return Err(err).context("failed reading loader request"),
        }
        if window[0] == FRAME_START && sender.confirm_verified(&verified, &window) {
            return Ok(());
        }
        let poll: &[u8; REQUEST_LEN] = window[CONFIRM_LEN - REQUEST_LEN..].try_into().unwrap();
        if poll[0] != FRAME_START {
            continue;
        }
        match sender.respond_verified(key, &verified, poll)? {
            SendStep::Ignore => {}
            SendStep::Write(frame) => {
                window.fill(0);
                port.write_all(&frame)
                    .context("failed writing loader response")?;
                port.flush().context("failed flushing loader response")?;
            }
        }
    }
    bail!("no installation confirmation before timeout")
}

/// Serve authenticated recovery pages over a serial port or `unix:` emulator socket.
///
/// # Errors
///
/// Returns an error if the key is unprovisioned, the port or socket cannot be
/// opened, the loader rejects the update, or confirmation times out.
pub fn update(port: &str, key: &Key, images: &Slots) -> Result<()> {
    ensure!(provisioned(key), "device key is unprovisioned");

    #[cfg(unix)]
    if let Some(path) = port.strip_prefix("unix:") {
        ensure!(!path.is_empty(), "unix socket path must not be empty");
        let socket = std::os::unix::net::UnixStream::connect(path)
            .with_context(|| format!("failed to connect to unix socket {path}"))?;
        socket
            .set_read_timeout(Some(IO_TIMEOUT))
            .context("failed to set unix socket read timeout")?;
        socket
            .set_write_timeout(Some(IO_TIMEOUT))
            .context("failed to set unix socket write timeout")?;
        return transfer(socket, key, images, SESSION_TIMEOUT);
    }

    #[cfg(not(unix))]
    if port.starts_with("unix:") {
        bail!("unix socket transport is unavailable on this platform");
    }

    let serial = serialport::new(port, BAUD)
        .timeout(IO_TIMEOUT)
        .open()
        .with_context(|| format!("failed to open serial port {port}"))?;
    transfer(serial, key, images, SESSION_TIMEOUT)
}
