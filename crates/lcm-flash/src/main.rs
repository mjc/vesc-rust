//! Binary entrypoint for `lcm-flash`.
#![forbid(unsafe_code)]
#![cfg_attr(
    not(test),
    deny(
        clippy::as_conversions,
        clippy::cast_lossless,
        clippy::cast_possible_truncation,
        clippy::cast_possible_wrap,
        clippy::cast_sign_loss
    )
)]

use std::process::ExitCode;

fn main() -> ExitCode {
    lcm_flash::run_os_args(std::env::args_os())
}
