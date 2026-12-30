//! Builds Keel package assets and ARM linker config.

#![deny(warnings)]

#[path = "build_support.rs"]
mod build_support;

fn main() {
    generate_settings_assets();
    vescpkg_build_support::build_current_package();
}

fn generate_settings_assets() {
    use std::{env, fs, num::NonZeroU64, path::PathBuf};

    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").expect("manifest dir"));
    let output = PathBuf::from(env::var_os("OUT_DIR").expect("output dir"));
    let schema_path = manifest.join("config.schema");
    println!("cargo::rerun-if-changed={}", schema_path.display());
    let schema = fs::read_to_string(&schema_path).expect("read Keel settings declaration");
    let (xml, rust, _) = build_support::generate(&schema).unwrap_or_else(|error| {
        panic!(
            "invalid Keel settings declaration {}: {error}",
            schema_path.display()
        );
    });
    let xml = vescpkg_build_support::minify_config_xml(&xml);
    let mut compressed = Vec::with_capacity(4 + xml.len() / 2);
    compressed.extend_from_slice(
        &u32::try_from(xml.len())
            .expect("XML length fits u32")
            .to_be_bytes(),
    );
    let options = zopfli::Options {
        iteration_count: NonZeroU64::new(15).expect("non-zero iterations"),
        iterations_without_improvement: NonZeroU64::new(u64::MAX).expect("non-zero limit"),
        maximum_block_splits: 15,
    };
    zopfli::compress(
        options,
        zopfli::Format::Zlib,
        xml.as_bytes(),
        &mut compressed,
    )
    .expect("compress Keel settings XML");
    fs::write(output.join("config_xml.xml"), xml).expect("write generated Keel XML");
    fs::write(output.join("config_xml.dat"), compressed).expect("write compressed Keel XML");
    fs::write(output.join("keel_settings.rs"), rust)
        .expect("write generated Keel setting constants");
}
