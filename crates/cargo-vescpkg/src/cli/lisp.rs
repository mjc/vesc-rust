use std::ffi::{CStr, CString};
use std::io::{self, BufRead, BufReader, Read, Write};
use std::process::ExitCode;
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::time::{Duration, Instant};

use clap::Args;
use vescpkg_client::{DeviceArgs, VescSession, open_vesc_session};

const COMM_LISP_PRINT: u8 = 135;
const COMM_LISP_REPL_CMD: u8 = 138;
const MAX_LISP_EXPRESSION_BYTES: usize = 500;
const DEFAULT_TIMEOUT_MS: u16 = 10_000;
const PRINT_QUIET_PERIOD: Duration = Duration::from_millis(500);
const IDLE_TRANSPORT_WAIT: Duration = Duration::from_millis(25);

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct LispArgs {
    /// Maximum time to wait for the LispBM result of each expression.
    #[arg(long, default_value_t = DEFAULT_TIMEOUT_MS, value_parser = clap::value_parser!(u16).range(1..=60_000))]
    pub(super) timeout_ms: u16,
    #[command(flatten)]
    pub(super) device: DeviceArgs,
}

trait LispTransport {
    fn send_expression(&mut self, expression: &[u8]) -> Result<(), String>;
    fn receive_print(&mut self, timeout: Duration) -> Result<Option<Vec<u8>>, String>;
}

impl LispTransport for VescSession {
    fn send_expression(&mut self, expression: &[u8]) -> Result<(), String> {
        self.clear_packet_state();
        // Clearing the decoder preserves complete frames. None can answer this submission.
        while self
            .receive_unsolicited_packet(Duration::ZERO)
            .map_err(|error| error.to_string())?
            .is_some()
        {}
        self.send_command_bytes(COMM_LISP_REPL_CMD, expression)
            .map_err(|error| error.to_string())
    }

    fn receive_print(&mut self, timeout: Duration) -> Result<Option<Vec<u8>>, String> {
        let deadline = Instant::now()
            .checked_add(timeout)
            .ok_or_else(|| "print wait timeout is too large".to_owned())?;
        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return Ok(None);
            }
            let Some(packet) = self
                .receive_unsolicited_packet(remaining)
                .map_err(|error| error.to_string())?
            else {
                return Ok(None);
            };
            if packet.first() == Some(&COMM_LISP_PRINT) {
                return Ok(Some(packet.get(1..).unwrap_or_default().to_vec()));
            }
        }
    }
}

pub(super) fn run(args: LispArgs) -> ExitCode {
    let target = match args.device.try_into_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("lisp failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    let mut session = match open_vesc_session(target) {
        Ok(session) => session,
        Err(error) => {
            eprintln!("lisp failed to connect: {error}");
            return ExitCode::FAILURE;
        }
    };

    let timeout = Duration::from_millis(u64::from(args.timeout_ms));
    let input = spawn_input_reader(io::stdin());
    let result = run_interactive(&mut session, input, io::stdout().lock(), timeout);
    let disconnect = session.disconnect();
    match (result, disconnect) {
        (Ok(()), Ok(())) => ExitCode::SUCCESS,
        (Err(error), _) => {
            eprintln!("lisp failed: {error}");
            ExitCode::FAILURE
        }
        (Ok(()), Err(error)) => {
            eprintln!("lisp disconnect failed: {error}");
            ExitCode::FAILURE
        }
    }
}

fn spawn_input_reader<R>(input: R) -> Receiver<io::Result<String>>
where
    R: Read + Send + 'static,
{
    let (sender, receiver) = mpsc::sync_channel(1);
    std::thread::spawn(move || {
        for line in BufReader::new(input).lines() {
            let failed = line.is_err();
            if sender.send(line).is_err() || failed {
                break;
            }
        }
    });
    receiver
}

fn run_interactive<T, W>(
    transport: &mut T,
    input: Receiver<io::Result<String>>,
    mut output: W,
    timeout: Duration,
) -> Result<(), String>
where
    T: LispTransport,
    W: Write,
{
    let mut last_result: Option<Instant> = None;
    loop {
        output.write_all(b"lisp> ").map_err(io_error)?;
        output.flush().map_err(io_error)?;
        // Wait on the device so a burst of prints drains at transport speed.
        // Check stdin between frames, even when the device never goes quiet.
        let line = loop {
            match input.try_recv() {
                Ok(line) => break line.map_err(io_error)?,
                Err(TryRecvError::Disconnected) => {
                    output.write_all(b"\n").map_err(io_error)?;
                    return output.flush().map_err(io_error);
                }
                Err(TryRecvError::Empty) => {}
            }
            if let Some(print) = transport.receive_print(IDLE_TRANSPORT_WAIT)? {
                output.write_all(b"\n").map_err(io_error)?;
                output.write_all(&print).map_err(io_error)?;
                output.write_all(b"\nlisp> ").map_err(io_error)?;
                output.flush().map_err(io_error)?;
            }
        };
        let expression = line.trim();
        if expression.is_empty() {
            continue;
        }
        if expression.len() > MAX_LISP_EXPRESSION_BYTES {
            writeln!(
                output,
                "Expression is {} bytes. The limit is {MAX_LISP_EXPRESSION_BYTES} bytes.",
                expression.len()
            )
            .map_err(io_error)?;
            continue;
        }
        let Ok(expression) = CString::new(expression) else {
            writeln!(output, "LispBM input contains an embedded NUL.").map_err(io_error)?;
            continue;
        };
        // Firmware drops new expressions for 500 ms after accepting one.
        if let Some(previous) = last_result {
            std::thread::sleep(Duration::from_millis(510).saturating_sub(previous.elapsed()));
        }
        evaluate_once(transport, &expression, timeout, &mut output)?;
        last_result = Some(Instant::now());
    }
}

fn evaluate_once<T, W>(
    transport: &mut T,
    expression: &CStr,
    timeout: Duration,
    output: &mut W,
) -> Result<(), String>
where
    T: LispTransport,
    W: Write,
{
    transport.send_expression(expression.to_bytes_with_nul())?;
    if expression.to_bytes() == b":continue" {
        writeln!(
            output,
            ":continue sent. Firmware does not acknowledge this command."
        )
        .map_err(io_error)?;
        return Ok(());
    }
    let start = Instant::now();
    let mut special_output = false;
    loop {
        let remaining = timeout.saturating_sub(start.elapsed());
        if remaining.is_zero() {
            break;
        }
        // Firmware commands like :info print multiple lines without a result marker.
        let can_finish_quietly = special_output && remaining >= PRINT_QUIET_PERIOD;
        let wait = if can_finish_quietly {
            PRINT_QUIET_PERIOD
        } else {
            remaining
        };
        let Some(print) = transport.receive_print(wait)? else {
            if can_finish_quietly {
                return Ok(());
            }
            break;
        };
        output.write_all(&print).map_err(io_error)?;
        output.write_all(b"\n").map_err(io_error)?;
        output.flush().map_err(io_error)?;
        special_output = expression.to_bytes().starts_with(b":");
        if !special_output && is_result_print(&print) {
            return Ok(());
        }
    }
    Err(format!(
        "timed out after {} ms waiting for LispBM result. Outcome unknown. The expression was sent once and was not retried",
        timeout.as_millis()
    ))
}

fn is_result_print(print: &[u8]) -> bool {
    let line = print.strip_prefix(b"[lbm] ").unwrap_or(print);
    line.starts_with(b"> ") || line == b">"
}

fn io_error(error: io::Error) -> String {
    error.to_string()
}

#[cfg(test)]
mod tests {
    use std::collections::VecDeque;
    use std::io::{self, Cursor, Read, Write};
    use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
    use std::time::Duration;

    use vescpkg_client::VescSession;
    use vescpkg_client::uart::encode_packet;

    use super::{LispTransport, evaluate_once, run_interactive, spawn_input_reader};

    #[derive(Default)]
    struct FakeTransport {
        sent: Vec<Vec<u8>>,
        prints: VecDeque<Option<Vec<u8>>>,
    }

    impl LispTransport for FakeTransport {
        fn send_expression(&mut self, expression: &[u8]) -> Result<(), String> {
            self.sent.push(expression.to_vec());
            Ok(())
        }

        fn receive_print(&mut self, _timeout: Duration) -> Result<Option<Vec<u8>>, String> {
            if self.sent.is_empty() || self.sent.last().is_some_and(|line| line == b":continue\0") {
                std::thread::yield_now();
                return Ok(None);
            }
            Ok(self.prints.pop_front().flatten())
        }
    }

    #[test]
    fn sends_expression_once_and_prints_before_result_marker() {
        let mut transport = FakeTransport {
            sent: Vec::new(),
            prints: VecDeque::from([Some(b"working".to_vec()), Some(b"> 42".to_vec())]),
        };
        let mut output = Vec::new();
        evaluate_once(
            &mut transport,
            c"(+ 40 2)",
            Duration::from_secs(1),
            &mut output,
        )
        .expect("evaluation completes");
        assert_eq!(transport.sent, [b"(+ 40 2)\0".to_vec()]);
        assert_eq!(output, b"working\n> 42\n");
    }

    #[test]
    fn result_marker_after_a_firmware_print_prefix_completes_the_expression() {
        let mut transport = FakeTransport {
            sent: Vec::new(),
            prints: VecDeque::from([Some(b"[lbm] > 42".to_vec())]),
        };
        let mut output = Vec::new();
        evaluate_once(
            &mut transport,
            c"(+ 40 2)",
            Duration::from_secs(1),
            &mut output,
        )
        .expect("prefixed result completes");
        assert_eq!(transport.sent, [b"(+ 40 2)\0".to_vec()]);
        assert_eq!(output, b"[lbm] > 42\n");
    }

    #[test]
    fn timeout_reports_unknown_result_without_resending() {
        let mut transport = FakeTransport {
            sent: Vec::new(),
            prints: VecDeque::from([None]),
        };
        let error = evaluate_once(
            &mut transport,
            c"(dangerous-operation)",
            Duration::from_secs(1),
            &mut Vec::new(),
        )
        .expect_err("result timeout");
        assert!(error.contains("was sent once and was not retried"));
        assert_eq!(transport.sent, [b"(dangerous-operation)\0".to_vec()]);
    }

    #[test]
    fn session_send_discards_queued_stale_print_before_fresh_response() {
        struct ChannelReader {
            rx: Receiver<Vec<u8>>,
            pending: Vec<u8>,
        }
        impl Read for ChannelReader {
            fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
                if self.pending.is_empty() {
                    match self.rx.recv_timeout(Duration::from_millis(10)) {
                        Ok(bytes) => self.pending = bytes,
                        Err(RecvTimeoutError::Timeout) => {
                            return Err(io::ErrorKind::WouldBlock.into());
                        }
                        Err(RecvTimeoutError::Disconnected) => return Ok(0),
                    }
                }
                let count = buffer.len().min(self.pending.len());
                buffer[..count].copy_from_slice(&self.pending[..count]);
                self.pending.drain(..count);
                Ok(count)
            }
        }
        struct FreshResponder(Sender<Vec<u8>>);
        impl Write for FreshResponder {
            fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
                let frame = encode_packet(&[super::COMM_LISP_PRINT, b'>', b' ', b'n', b'e', b'w'])
                    .expect("encode fresh print");
                self.0.send(frame).expect("reader remains connected");
                Ok(bytes.len())
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }

        let (device_tx, reader_rx) = mpsc::channel();
        let noise = encode_packet(&[1]).expect("encode noise frame");
        let stale = encode_packet(&[super::COMM_LISP_PRINT, b'>', b' ', b'o', b'l', b'd'])
            .expect("encode stale print");
        let mut initial = noise;
        initial.extend(stale);
        device_tx.send(initial).expect("queue pre-send frames");
        let mut session = VescSession::from_stream(
            Box::new(ChannelReader {
                rx: reader_rx,
                pending: Vec::new(),
            }),
            Box::new(FreshResponder(device_tx)),
        );
        assert_eq!(
            session
                .receive_unsolicited_packet(Duration::from_secs(1))
                .expect("noise frame is available"),
            Some(vec![1])
        );

        let transport: &mut dyn LispTransport = &mut session;
        transport
            .send_expression(b"(+ 1 1)\0")
            .expect("send expression after clearing stale output");
        assert_eq!(
            transport
                .receive_print(Duration::from_secs(1))
                .expect("fresh print arrives"),
            Some(b"> new".to_vec())
        );
    }

    #[test]
    fn special_commands_finish_after_the_last_print_without_a_result_marker() {
        let mut transport = FakeTransport::default();
        transport.prints.push_back(Some(b"Free memory".to_vec()));
        transport.prints.push_back(Some(b"42".to_vec()));
        let mut output = Vec::new();
        evaluate_once(
            &mut transport,
            c":info",
            Duration::from_secs(2),
            &mut output,
        )
        .unwrap();
        assert_eq!(output, b"Free memory\n42\n");
        assert_eq!(transport.sent, [b":info\0".to_vec()]);
    }

    #[test]
    fn continue_returns_to_the_prompt_without_waiting_for_a_print() {
        let mut transport = FakeTransport::default();
        transport.prints.push_back(Some(b"> 2".to_vec()));
        let input = spawn_input_reader(Cursor::new(b":continue\n(+ 1 1)\n".to_vec()));
        let mut output = Vec::new();
        run_interactive(
            &mut transport,
            input,
            &mut output,
            Duration::from_millis(20),
        )
        .expect(":continue is sent without requiring a print");
        assert_eq!(
            transport.sent,
            [b":continue\0".to_vec(), b"(+ 1 1)\0".to_vec()]
        );
        assert_eq!(output, b"lisp> :continue sent. Firmware does not acknowledge this command.\nlisp> > 2\nlisp> \n");
    }

    #[test]
    fn idle_transport_prints_are_shown_and_disconnect_is_reported() {
        struct DisconnectingTransport {
            prints: VecDeque<Option<Vec<u8>>>,
        }
        impl LispTransport for DisconnectingTransport {
            fn send_expression(&mut self, _: &[u8]) -> Result<(), String> {
                Ok(())
            }
            fn receive_print(&mut self, _: Duration) -> Result<Option<Vec<u8>>, String> {
                match self.prints.pop_front() {
                    Some(print) => Ok(print),
                    None => Err("device disconnected".to_owned()),
                }
            }
        }

        let (sender, input) = std::sync::mpsc::sync_channel(1);
        let mut transport = DisconnectingTransport {
            prints: VecDeque::from([None, Some(b"background status".to_vec()), None]),
        };
        let mut output = Vec::new();
        let error = run_interactive(&mut transport, input, &mut output, Duration::from_secs(1))
            .expect_err("idle disconnect is surfaced");
        drop(sender);
        assert_eq!(error, "device disconnected");
        assert_eq!(output, b"lisp> \nbackground status\nlisp> ");
    }

    #[test]
    fn invalid_lines_are_reported_locally_and_the_next_expression_runs() {
        let mut transport = FakeTransport::default();
        transport.prints.push_back(Some(b"> 42".to_vec()));
        let input = format!("{}\n1\0(+ 1 1)\n(+ 40 2)\n", "x".repeat(501));
        let mut output = Vec::new();
        run_interactive(
            &mut transport,
            spawn_input_reader(Cursor::new(input.into_bytes())),
            &mut output,
            Duration::from_secs(1),
        )
        .expect("invalid lines should leave the prompt open");
        assert_eq!(transport.sent, [b"(+ 40 2)\0".to_vec()]);
        let output = String::from_utf8(output).unwrap();
        assert!(output.contains("501 bytes"));
        assert!(output.contains("embedded NUL"));
        assert!(output.contains("> 42"));
    }

    #[test]
    fn partial_special_command_output_times_out_before_a_full_quiet_period() {
        let mut transport = FakeTransport::default();
        transport.prints.push_back(Some(b"Free memory".to_vec()));
        let mut output = Vec::new();
        let error = run_interactive(
            &mut transport,
            spawn_input_reader(Cursor::new(b":info\n(+ 40 2)\n".to_vec())),
            &mut output,
            Duration::from_millis(20),
        )
        .expect_err("20 ms cannot establish 500 ms of silence");
        assert!(error.contains("timed out"));
        assert_eq!(transport.sent, [b":info\0".to_vec()]);
        assert_eq!(output, b"lisp> Free memory\n");
    }

    #[test]
    fn plain_print_with_comparison_is_not_a_result() {
        assert!(!super::is_result_print(b"5 > 4"));
    }

    #[test]
    fn eof_exits_after_prompt_without_sending_a_command() {
        let mut transport = FakeTransport::default();
        let mut output = Vec::new();
        run_interactive(
            &mut transport,
            spawn_input_reader(Cursor::new(Vec::<u8>::new())),
            &mut output,
            Duration::from_secs(1),
        )
        .expect("EOF exits cleanly");
        assert!(transport.sent.is_empty());
        assert_eq!(output, b"lisp> \n");
    }
}
