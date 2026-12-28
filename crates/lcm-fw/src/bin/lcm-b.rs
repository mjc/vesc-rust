//! Slot 1 (B) LCM application binary (`0x0800_3000`, 3,968-byte body).
#![cfg_attr(target_os = "none", no_std, no_main)]

#[cfg(not(target_os = "none"))]
fn main() {}

#[cfg(target_os = "none")]
hk32f030m::boot_image!(
    marker = lcm_fw::recovery::APP_MARKER,
    entry = lcm_fw::board::run_app,
);
