//! Builds the Float Out Boy VESC package metadata.

#![deny(warnings)]

use flate2::{Compression, write::ZlibEncoder};
use std::{env, fs, io::Write, path::Path, process::Command};

fn git(args: &[&str]) -> Option<String> {
    let output = Command::new("git").args(args).output().ok()?;
    if !output.status.success() {
        return None;
    }
    Some(String::from_utf8(output.stdout).ok()?.trim().to_owned())
}

fn revision() -> Option<u32> {
    // Source distributions may be unpacked inside an unrelated checkout.
    if !Path::new("../../.git").exists() {
        return None;
    }
    // HEAD is per worktree. An ordinary commit usually changes only the branch ref.
    let branch = git(&["symbolic-ref", "-q", "HEAD"]);
    for name in ["HEAD", "logs/HEAD", "packed-refs"]
        .into_iter()
        .chain(branch.as_deref())
    {
        if let Some(path) = git(&["rev-parse", "--git-path", name])
            && Path::new(&path).is_file()
        {
            println!("cargo::rerun-if-changed={path}");
        }
    }
    let commit = git(&["rev-parse", "--verify", "HEAD"])?;
    u32::from_str_radix(commit.get(..8)?, 16).ok()
}

fn main() -> std::io::Result<()> {
    vescpkg_build_support::build_package(Path::new(env!("CARGO_MANIFEST_DIR")));
    let out = env::var_os("OUT_DIR").expect("Cargo sets OUT_DIR");
    let out = Path::new(&out);

    // VESC Tool expects Qt's qCompress framing, a big-endian length and a zlib stream.
    let xml = include_bytes!("src/conf/settings.xml");
    let size = u32::try_from(xml.len()).expect("settings XML fits the VESC length field");
    let mut encoder = ZlibEncoder::new(size.to_be_bytes().to_vec(), Compression::best());
    encoder.write_all(xml)?;
    fs::write(out.join("settings.dat"), encoder.finish()?)?;

    let hash = revision().unwrap_or_default();
    fs::write(out.join("revision.bin"), hash.to_be_bytes())?;
    // The AppUI checks the Package Store description for the Version list item.
    let mut readme = fs::OpenOptions::new()
        .append(true)
        .open(out.join("vescpkg/README.md"))?;
    let version = env!("CARGO_PKG_VERSION");
    writeln!(
        readme,
        "\n### Build Info\n\n- Version: {version}\n- Git Commit: #{hash:08x}"
    )
}
