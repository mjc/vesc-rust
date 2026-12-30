//! Pass the Cortex-M0 linker script when building for bare-metal targets.

use std::env;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-changed=link.ld");
    if env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("none") {
        let dir = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
        println!("cargo:rustc-link-arg=-T{}", dir.join("link.ld").display());
    }
}
