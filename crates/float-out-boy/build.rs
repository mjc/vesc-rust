//! Builds the Float Out Boy VESC package metadata.

#![deny(warnings)]

use std::{env, fs, io::Write, num::NonZeroU64, path::Path, process::Command};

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
    for name in ["HEAD", "logs/HEAD", "packed-refs"] {
        if let Some(path) = git(&["rev-parse", "--git-path", name])
            && Path::new(&path).is_file()
        {
            println!("cargo::rerun-if-changed={path}");
        }
    }
    // A packed branch has no loose file yet. Watch its closest existing
    // directory so the first commit invalidates the build even without reflogs.
    if let Some(branch) = git(&["symbolic-ref", "-q", "HEAD"])
        && let Some(path) = git(&["rev-parse", "--git-path", &branch])
        && let Some(existing) = Path::new(&path).ancestors().find(|entry| entry.exists())
    {
        println!("cargo::rerun-if-changed={}", existing.display());
    }
    let commit = git(&["rev-parse", "--verify", "HEAD"])?;
    u32::from_str_radix(commit.get(..8)?, 16).ok()
}

// The rainbow has only 256 hues. Evaluate the nonlinear channel curves once
// here so the firmware needs neither powf nor per-pixel floating-point math.
#[expect(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "Each channel is a brightness in 0..=255, truncated to match the wire colors."
)]
fn rainbow(hue: u8) -> [u8; 3] {
    let phase = f32::from(hue) / 255.0 * 3.0;
    [(0.5, 3.2), (2.5, 2.4), (1.5, 2.2)].map(|(offset, exponent)| {
        let channel = (phase + offset) % 3.0;
        if channel >= 2.0 {
            return 0;
        }
        let distance = (channel - 1.0).abs().powf(exponent);
        let x = distance.min(1.0 - distance) * std::f32::consts::PI;
        let fade = 2.5 * (x * x) / (x * x + std::f32::consts::PI * std::f32::consts::PI);
        let brightness = if distance < 0.5 { 1.0 - fade } else { fade };
        (brightness * 255.0) as u8
    })
}

fn main() -> std::io::Result<()> {
    vescpkg_build_support::build_package(Path::new(env!("CARGO_MANIFEST_DIR")));
    let out = env::var_os("OUT_DIR").expect("Cargo sets OUT_DIR");
    let out = Path::new(&out);
    let colors: Vec<_> = (0..=u8::MAX).flat_map(rainbow).collect();
    fs::write(out.join("rainbow.rgb"), colors)?;

    // VESC Tool expects Qt's qCompress framing, a big-endian length and a zlib stream.
    let xml = vescpkg_build_support::minify_config_xml(include_str!("src/conf/settings.xml"));
    let size = u32::try_from(xml.len()).expect("settings XML fits the VESC length field");
    let mut compressed = Vec::with_capacity(4 + xml.len() / 4);
    compressed.extend_from_slice(&size.to_be_bytes());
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
    )?;
    fs::write(out.join("settings.xml"), &xml)?;
    fs::write(out.join("settings.dat"), compressed)?;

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
