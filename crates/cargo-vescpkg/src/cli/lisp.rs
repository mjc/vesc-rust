use std::ffi::{CStr, CString};
use std::io::{self, BufRead, Write};
use std::process::ExitCode;
use std::time::{Duration, Instant};

use clap::Args;
use vescpkg_client::{DeviceArgs, VescSession, open_vesc_session};

const COMM_LISP_PRINT: u8 = 135;
const COMM_LISP_REPL_CMD: u8 = 138;
const MAX_LISP_EXPRESSION_BYTES: usize = 500;
const DEFAULT_TIMEOUT_MS: u16 = 10_000;
const PRINT_QUIET_PERIOD: Duration = Duration::from_millis(500);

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
    let result = run_interactive(
        &mut session,
        io::stdin().lock(),
        io::stdout().lock(),
        timeout,
    );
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

fn run_interactive<T, R, W>(
    transport: &mut T,
    mut input: R,
    mut output: W,
    timeout: Duration,
) -> Result<(), String>
where
    T: LispTransport,
    R: BufRead,
    W: Write,
{
    let mut line = String::new();
    let mut last_result: Option<Instant> = None;
    loop {
        output.write_all(b"lisp> ").map_err(io_error)?;
        output.flush().map_err(io_error)?;
        line.clear();
        let read = input.read_line(&mut line).map_err(io_error)?;
        if read == 0 {
            output.write_all(b"\n").map_err(io_error)?;
            output.flush().map_err(io_error)?;
            return Ok(());
        }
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
    use std::io::Cursor;
    use std::time::Duration;

    use super::{LispTransport, evaluate_once, run_interactive};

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
    fn invalid_lines_are_reported_locally_and_the_next_expression_runs() {
        let mut transport = FakeTransport::default();
        transport.prints.push_back(Some(b"> 42".to_vec()));
        let input = format!("{}\n1\0(+ 1 1)\n(+ 40 2)\n", "x".repeat(501));
        let mut output = Vec::new();
        run_interactive(
            &mut transport,
            input.as_bytes(),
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
            &b":info\n(+ 40 2)\n"[..],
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
            Cursor::new(Vec::<u8>::new()),
            &mut output,
            Duration::from_secs(1),
        )
        .expect("EOF exits cleanly");
        assert!(transport.sent.is_empty());
        assert_eq!(output, b"lisp> \n");
    }
}
