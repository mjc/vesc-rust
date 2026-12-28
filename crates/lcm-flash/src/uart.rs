//! Direct bench UART and Unix-socket updater for the LCM recovery loader.
use anyhow::{Context, bail, ensure};
use lcm_protocol::recovery::{CONFIRM, Key, REQUEST, SendStep, Sender, Slots, provisioned};
use std::{
    io::{ErrorKind, Read, Write},
    time::{Duration, Instant},
};

const BAUD: u32 = 115_200;
const IO_TIMEOUT: Duration = Duration::from_millis(250);
const SESSION_TIMEOUT: Duration = Duration::from_secs(90);
const START_BYTE: u8 = 2;

fn transfer(
    mut port: impl Read + Write,
    key: &Key,
    images: &Slots,
    timeout: Duration,
) -> anyhow::Result<()> {
    let deadline = Instant::now() + timeout;
    let mut window = [0u8; CONFIRM];
    let mut sender = Sender::default();

    while Instant::now() < deadline {
        // A payload byte (e.g. version 2 or HMAC tag data) can look like a
        // start delimiter. Keep overlapping candidates until a complete 48-byte
        // CONFIRM or trailing 16-byte poll passes validation.
        window.rotate_left(1);
        match port.read_exact(&mut window[CONFIRM - 1..]) {
            Ok(()) => {}
            Err(err)
                if err.kind() == ErrorKind::TimedOut || err.kind() == ErrorKind::WouldBlock =>
            {
                window.fill(0);
                continue;
            }
            Err(err) => return Err(err).context("failed reading loader request"),
        }
        if window[0] == START_BYTE && sender.confirm(key, images, &window) {
            return Ok(());
        }
        let poll: &[u8; REQUEST] = window[CONFIRM - REQUEST..].try_into().unwrap();
        if poll[0] != START_BYTE {
            continue;
        }
        match sender.respond(key, images, poll) {
            Err(reason) => bail!("{reason}"),
            Ok(SendStep::Ignore) => continue,
            Ok(SendStep::Write(frame)) => {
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
pub fn update(port: &str, key: &Key, images: &Slots) -> anyhow::Result<()> {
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

#[cfg(test)]
mod tests {
    use super::*;
    use lcm_protocol::recovery::{
        BASE, PAGE, RESPONSE, SLOT, Step, Storage, Transfer, image, reply, selected,
    };
    use std::collections::VecDeque;

    const TEST_KEY: Key = [0x11; 32];

    fn make_slot(slot: u8, version: u32) -> [u8; SLOT] {
        let base = BASE + u32::from(slot) * SLOT as u32;
        let mut body = [0u8; 256];
        body[..4].copy_from_slice(&0x2000_0800u32.to_le_bytes());
        let entry = base + 201;
        for index in 1..48 {
            body[index * 4..index * 4 + 4].copy_from_slice(&entry.to_le_bytes());
        }
        body[192..200].copy_from_slice(b"PVAPP001");
        body[200..202].copy_from_slice(&[0xfe, 0xe7]);
        image(&TEST_KEY, slot, version, &body).unwrap()
    }

    fn make_images(version: u32) -> Slots {
        [make_slot(0, version), make_slot(1, version)]
    }

    struct MemFlash {
        slots: Slots,
    }

    impl Storage for MemFlash {
        fn slots(&self) -> &Slots {
            &self.slots
        }
        fn replace(&mut self, slot: u8, page: u8, data: &[u8; PAGE]) -> bool {
            let start = usize::from(page) * PAGE;
            self.slots[usize::from(slot)][start..start + PAGE].copy_from_slice(data);
            true
        }
    }

    enum Chunk {
        Byte(u8),
        Timeout,
        End,
    }

    struct ScriptedPort {
        rx: VecDeque<Chunk>,
        tx: Vec<u8>,
    }

    impl Read for ScriptedPort {
        fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
            match self.rx.pop_front() {
                Some(Chunk::Byte(byte)) => {
                    buf[0] = byte;
                    Ok(1)
                }
                Some(Chunk::End) => Ok(0),
                Some(Chunk::Timeout) | None => {
                    std::thread::sleep(Duration::from_millis(5));
                    Err(std::io::Error::from(ErrorKind::TimedOut))
                }
            }
        }
    }

    impl Write for ScriptedPort {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            self.tx.extend_from_slice(buf);
            Ok(buf.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn update_rejects_unprovisioned_key() {
        let images = make_images(2);
        assert!(update("unix:/nonexistent", &[0; 32], &images).is_err());
        assert!(update("unix:/nonexistent", &[0xff; 32], &images).is_err());
    }

    #[test]
    fn transfer_ignores_noise_partial_timeouts_and_unconfirmed_done() {
        let images = make_images(2);
        let mut bad_frame = [0u8; REQUEST];
        bad_frame[0] = START_BYTE;

        let mut rx = VecDeque::new();
        rx.push_back(Chunk::Byte(0xaa));
        for byte in bad_frame {
            rx.push_back(Chunk::Byte(byte));
        }
        rx.push_back(Chunk::Byte(START_BYTE));
        rx.push_back(Chunk::Timeout);

        // Simulate an already-installed version before any frame was sent.
        let mut already_installed = MemFlash {
            slots: make_images(1),
        };
        let mut session = Transfer::start(&TEST_KEY, &already_installed.slots).unwrap();
        loop {
            let poll = session.request();
            let resp = reply(&TEST_KEY, &images, &poll).unwrap().unwrap();
            match session.accept(&TEST_KEY, &mut already_installed, &resp) {
                Step::Next | Step::Retry => {}
                Step::Installed => break,
                Step::Failed => panic!("fixture install failed"),
            }
        }
        let done_poll = session.request();
        assert_eq!(reply(&TEST_KEY, &images, &done_poll), Ok(None));
        for byte in done_poll {
            rx.push_back(Chunk::Byte(byte));
        }

        let port = ScriptedPort { rx, tx: Vec::new() };
        let err = transfer(port, &TEST_KEY, &images, Duration::from_millis(40)).unwrap_err();
        assert!(err.to_string().contains("timeout"));
    }

    #[test]
    fn resyncs_from_any_partial_v2_poll_without_waiting_for_idle() {
        let previous = make_images(2);
        let target = make_images(3);
        let poll = Transfer::start(&TEST_KEY, &previous).unwrap().request();
        assert_eq!(poll[9], START_BYTE);
        let expected = reply(&TEST_KEY, &target, &poll).unwrap().unwrap();
        for offset in 1..REQUEST {
            let rx = poll[offset..]
                .iter()
                .chain(&poll)
                .chain(&poll)
                .copied()
                .map(Chunk::Byte)
                .chain([Chunk::End])
                .collect();
            let mut port = ScriptedPort { rx, tx: Vec::new() };
            // The stream ends after the two full polls, before a DONE.
            assert!(transfer(&mut port, &TEST_KEY, &target, Duration::from_secs(2)).is_err());
            assert_eq!(port.tx.len(), 2 * RESPONSE, "offset {offset}");
            assert!(
                port.tx
                    .as_chunks::<RESPONSE>()
                    .0
                    .iter()
                    .all(|frame| *frame == expected)
            );
        }
    }

    #[test]
    fn manifest_then_stale_done_cannot_complete_an_update() {
        let images = make_images(2);
        let mut flash = MemFlash {
            slots: make_images(1),
        };
        let mut loader = Transfer::start(&TEST_KEY, &flash.slots).unwrap();
        let first = loader.request();
        let mut polls = Vec::new();
        loop {
            let poll = loader.request();
            polls.push(poll);
            let response = reply(&TEST_KEY, &images, &poll).unwrap().unwrap();
            match loader.accept(&TEST_KEY, &mut flash, &response) {
                Step::Next => (),
                Step::Installed => break,
                _ => panic!("fixture must install"),
            }
        }
        let done = loader.confirm(&TEST_KEY).unwrap();
        let done_poll = loader.request();
        let other = Transfer::start(&TEST_KEY, &[[0xff; SLOT]; 2])
            .unwrap()
            .request();
        assert_ne!(first[7], other[7]);
        let run = |chunks: Vec<Vec<u8>>| {
            let rx = chunks
                .into_iter()
                .flatten()
                .map(Chunk::Byte)
                .chain([Chunk::End])
                .collect();
            let mut port = ScriptedPort { rx, tx: Vec::new() };
            let result = transfer(&mut port, &TEST_KEY, &images, Duration::from_secs(5));
            (result, port.tx.len())
        };
        for start in [first, other] {
            let (result, written) = run(vec![start.to_vec(), done.to_vec()]);
            assert_eq!(written, RESPONSE);
            assert!(result.is_err());
        }
        // Unauthenticated 16-byte DONE must not complete even after all pages.
        let mut unauth = polls.iter().map(|p| p.to_vec()).collect::<Vec<_>>();
        unauth.push(done_poll.to_vec());
        let (result, written) = run(unauth);
        assert_eq!(written, 32 * RESPONSE);
        assert!(result.is_err());
        // Wrong-slot CONFIRM must not complete even after all pages.
        let mut wrong_slot = done;
        wrong_slot[7] ^= 1;
        let crc = lcm_protocol::crc(&wrong_slot[2..CONFIRM - 3]);
        wrong_slot[CONFIRM - 3] = (crc >> 8) as u8;
        wrong_slot[CONFIRM - 2] = crc as u8;
        let mut bad_confirm = polls.iter().map(|p| p.to_vec()).collect::<Vec<_>>();
        bad_confirm.push(wrong_slot.to_vec());
        let (result, written) = run(bad_confirm);
        assert_eq!(written, 32 * RESPONSE);
        assert!(result.is_err());
        // A lost response can require an identical page retransmission.
        polls.insert(2, polls[1]);
        let mut valid = polls.iter().map(|p| p.to_vec()).collect::<Vec<_>>();
        valid.push(done.to_vec());
        let (result, written) = run(valid);
        result.unwrap();
        assert_eq!(written, 33 * RESPONSE);
    }

    #[test]
    fn resyncs_from_partial_confirm_and_wraps_u32_max_to_one() {
        let initial = make_images(u32::MAX);
        let target = make_images(1);
        let mut flash = MemFlash { slots: initial };
        let mut loader = Transfer::start(&TEST_KEY, &flash.slots).unwrap();
        let mut polls = Vec::new();
        loop {
            let poll = loader.request();
            polls.push(poll);
            let response = reply(&TEST_KEY, &target, &poll).unwrap().unwrap();
            match loader.accept(&TEST_KEY, &mut flash, &response) {
                Step::Next => (),
                Step::Installed => break,
                _ => panic!("wraparound fixture must install"),
            }
        }
        assert_eq!(selected(&TEST_KEY, &flash.slots), Some((1, 1)));
        let confirm = loader.confirm(&TEST_KEY).unwrap();
        // Inject a partial corrupted CONFIRM (and a stray START_BYTE) right
        // before the real authenticated CONFIRM frame.
        let mut forged = confirm;
        forged[13] ^= 1;
        let mut rx = VecDeque::new();
        for poll in &polls {
            rx.extend(poll.iter().copied().map(Chunk::Byte));
        }
        rx.extend(forged[..CONFIRM - 7].iter().copied().map(Chunk::Byte));
        rx.push_back(Chunk::Byte(START_BYTE));
        rx.extend(confirm.iter().copied().map(Chunk::Byte));
        rx.push_back(Chunk::End);
        let mut port = ScriptedPort { rx, tx: Vec::new() };
        transfer(&mut port, &TEST_KEY, &target, Duration::from_secs(5)).unwrap();
        assert_eq!(port.tx.len(), 32 * RESPONSE);
    }

    #[test]
    fn transfer_reports_non_increasing_version() {
        let initial = make_images(3);
        let older = make_images(2);
        let session = Transfer::start(&TEST_KEY, &initial).unwrap();
        let mut rx = VecDeque::new();
        for byte in session.request() {
            rx.push_back(Chunk::Byte(byte));
        }
        let port = ScriptedPort { rx, tx: Vec::new() };
        let err = transfer(port, &TEST_KEY, &older, Duration::from_secs(1)).unwrap_err();
        assert!(err.to_string().contains("non-increasing"));
    }

    #[cfg(unix)]
    #[test]
    fn update_completes_over_unix_socket() {
        use std::os::unix::net::UnixListener;

        let directory = tempfile::tempdir().unwrap();
        let path = directory.path().join("uart");
        let listener = UnixListener::bind(&path).unwrap();

        let initial = make_images(1);
        let target = make_images(2);
        let loader_thread = std::thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            stream
                .set_read_timeout(Some(Duration::from_secs(2)))
                .unwrap();
            let mut flash = MemFlash { slots: initial };
            let mut session = Transfer::start(&TEST_KEY, &flash.slots).unwrap();
            let mut response = [0u8; RESPONSE];
            loop {
                stream.write_all(&session.request()).unwrap();
                stream.flush().unwrap();
                stream.read_exact(&mut response).unwrap();
                match session.accept(&TEST_KEY, &mut flash, &response) {
                    Step::Next | Step::Retry => {}
                    Step::Installed => {
                        stream
                            .write_all(&session.confirm(&TEST_KEY).unwrap())
                            .unwrap();
                        stream.flush().unwrap();
                        return selected(&TEST_KEY, &flash.slots);
                    }
                    Step::Failed => panic!("transfer failed"),
                }
            }
        });

        let endpoint = format!("unix:{}", path.display());
        update(&endpoint, &TEST_KEY, &target).unwrap();
        assert_eq!(loader_thread.join().unwrap(), Some((1, 2)));
    }
}
