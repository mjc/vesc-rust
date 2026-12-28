//! Builds the Float Out Boy VESC package metadata.

#![deny(warnings)]

fn main() {
    vescpkg_build_support::build_package(std::path::Path::new(env!("CARGO_MANIFEST_DIR")));
}
