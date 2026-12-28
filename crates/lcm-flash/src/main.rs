//! Binary entrypoint for `lcm-flash`.
#![forbid(unsafe_code)]

use std::process::ExitCode;

fn main() -> ExitCode {
    lcm_flash::run_os_args(std::env::args_os())
}
