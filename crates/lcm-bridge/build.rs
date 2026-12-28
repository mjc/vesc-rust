//! Builds the LCM BLE-to-UART bridge VESC package metadata.

#![deny(warnings, clippy::pedantic)]

fn main() {
    vescpkg_build_support::build_current_package();
}
