//! Slot 0 (A) LCM application binary (`0x0800_2000`, 3,968-byte body).
#![cfg_attr(target_os = "none", no_std, no_main)]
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

#[cfg(not(target_os = "none"))]
fn main() {}

#[cfg(target_os = "none")]
hk32f030m::boot_image!(
    marker = lcm_fw::recovery::APP_MARKER,
    entry = lcm_fw::board::run_app,
);
