# Build and inspect a Rust VESC package

In the [vesc-rust development shell](../README.md#start-without-hardware),
run these commands from the workspace root. They leave the controller untouched.

```sh
cargo vesc doctor
archive=$(cargo vesc build -p float-out-boy)
cargo vesc inspect "$archive"
cargo vesc size -p float-out-boy
```

The `cargo vesc` command runs the standalone [`cargo-vesc`](../crates/cargo-vescpkg/src/bin/cargo-vesc.rs)
binary shipped alongside [`cargo vescpkg`](cargo-vescpkg-command.md), so it
works both inside this checkout and in standalone consumer projects without
`xtask`. Use `cargo vesc` for host-only package work, `test`, `new`, `init`,
shell `completions`, and `--version`. Keep controller operations explicit
with `cargo vescpkg`.

## Start a package

[Install the CLI and build dependencies](../README.md#write-your-own-package).
On Linux the Bluetooth client needs D-Bus development headers. The SDK needs
libclang to generate bindings for host tests and an Arm toolchain to build
the controller image. Run these commands outside the SDK checkout.

```sh
cargo vesc new my-monitor --template monitor
cd my-monitor
cargo test
cargo vesc build
```

The starter includes an editable `package/ui.qml`. To initialize an existing
directory, use `cargo vesc init --template monitor`. Existing scaffold files
are protected. An existing `.vscode` directory is left alone.

Both commands pin the SDK by default. Use `--sdk-path <checkout>` for a local
SDK or `--sdk-git <url>` with `--sdk-rev`, `--sdk-branch`, or `--sdk-tag`
to select a different Git source.

### Update the SDK

Set the same new `rev` in all three SDK entries in `Cargo.toml`. Update
`vescpkg-rs` in both `[dependencies]` and `[dev-dependencies]` and
`vescpkg-build-support` in `[build-dependencies]`. Cargo updates the
lockfile on the next test run.

```sh
cargo test
archive=$(cargo vesc build)
cargo vesc inspect "$archive"
git diff -- Cargo.toml Cargo.lock
```

Review the pinned revision in both files and keep the lockfile with the
project. Check [SDK compatibility](sdk-compatibility.md) before installing.

Back in the SDK checkout, use `-p keel` to switch products. For smaller
progressive examples, see [`examples/README.md`](../examples/README.md)
(`-p vesc-example-echo`, `-p vesc-example-worker`, `-p vesc-example-hardware`,
or `-p vesc-example-alloc`).

## How selection works

`cargo vesc test` passes every argument to `cargo test` in the current
directory. At a virtual workspace root, Cargo chooses the default members.
Try `cargo vesc test -p keel-core -p vesc-protocol --lib` to run library
tests without building a firmware package.

An explicit `-p` wins. For `build`, `check`, `audit` and `size`, you can omit
it inside a package that declares `[package.metadata.vescpkg]`, or point
`--manifest-path` at that package. From a virtual workspace root the CLI
uses the sole declared VESC package or lists the candidates. Commands that
can install a build (`deploy` and `watch`) require `-p`.

Each archive contains one binary or static library. If the package has
several of these targets, choose a binary with `--bin NAME` or the static
library with `--lib`. If the package has one binary and a `cdylib`, the
builder selects the binary automatically. To see the library's metadata,
run `cargo vesc resolve --lib`. Packaging a `cdylib` is unsupported.

## What to run after an edit

- `cargo vesc build -p float-out-boy` prints only the archive path to stdout.
  Use `--compression fast` for a quicker edit cycle. `check` runs the same
  build and validation and prints a confirmation.
- `cargo vesc audit -p float-out-boy` checks an existing ARM ELF. Set
  `VESCPKG_REPORT_STACK=1` for the static stack estimates.
- `cargo vesc size -p float-out-boy` reports ELF sections and symbols. It includes
  the native payload and archive when the staged build matches the ELF.
  Use `--build` to rebuild first or `--compare old.vescpkg` to compare archives.
- `cargo vesc inspect "$archive" --json` decodes a specific file.
  `cargo vesc size --vescpkg "$archive"` measures it independently of Cargo
  package selection.

## Where the files go

For a single payload the CLI writes
`<target-dir>/vescpkg/<slug>-<version>/<slug>-<version>.vescpkg`.
For multiple payloads, the directory and archive names include the selected
target's kind and name.
Use the printed path in scripts so a custom `CARGO_TARGET_DIR` works too.

`size` and `audit` look up the last packaged ELF using the path Cargo
reported. The stamp records the selected target, profile, features and
digests of the ELF, flat payload and archive. Source and QML edits take
effect on the next build. Use `size --build` for a fresh measurement. See [size reports](package-size.md) for symbol and archive comparisons.

Run `cargo vescpkg build -p keel` (or `cargo vesc build -p keel`) for the Keel
archive. Ordinary `cargo build --release -p keel` builds the Rust targets
without creating a `.vescpkg` archive.

## Package inputs

A package contains the following files and settings.

- one or more Rust binaries, a static library, or both
- `[package.metadata.vescpkg]` metadata
- a small `build.rs` calling `vescpkg_build_support::build_current_package()`
  or `vescpkg_build_support::build_package(...)`
- an optional recursive `package/` asset tree.

`src/package_lib.bin` is reserved for the compiled native payload. Both
`vescpkg-build-support` and `cargo-vescpkg` reject a conflicting asset at that
path.

Supported `[package.metadata.vescpkg]` keys are `name`, `version`,
`audit-builtins` (default `true`), `deny-panic` (default `false`),
`deny-double-soft-float` (default `true`), `deny-alloc` (default `false`),
`allow-alloc-feature`, `qml-fullscreen` (default `false`), `capabilities`,
`qml`, `readme` and `description`. When `deny-alloc` is true,
`allow-alloc-feature` names a Cargo feature whose resolved activation opts
that package out of the allocator-symbol audit. Cargo's resolved package
features are used, including defaults and indirect feature activation. The
last three keys are accepted for compatibility. Assets come from the package
directory.

`cargo vesc resolve --json` reports the selected source path and implemented
operations in `capabilities`. Optional manifest hints appear separately in
`declared_capabilities`. The accepted names are `build`, `test`, `audit`,
`size`, `inspect`, `sim`, `emulate` and `debug`. Declaring a name does
not create a handler. Unknown names and device writes are rejected.

When `package/pkgdesc.qml`
is present, its `pkgDescriptionMd` (`README.md`), `pkgLisp` (`code.lisp`),
`pkgQml` (`ui.qml` or `""`), and `pkgOutput` (the selected archive name) values
are validated against the staged files, and `pkgQmlIsFullscreen` must match
`qml-fullscreen`.

The [package UI and asset authoring reference](package-ui.md) documents the QML,
LispBM, description, descriptor, and generated-UI contracts.

## Build pipeline

The CLI resolves Cargo metadata, builds a single binary or static library
for `thumbv7em-none-eabihf`, and performs the final ARM link for a static
library. It checks the ELF layout, relocations, stack budgets and package
audit policy before converting the image to a flat native payload. It stages
the assets in the target directory, assembles the archive and decodes it
through the same reader used by the installer.

## Installation is separate

`deploy` builds and installs a package. `package-install` starts from an
existing archive. Both can replace the controller's installed package and
request that it start. `run start` and `run stop` change the installed program's
state without uploading anything. `watch` installs only with `--auto-install`.
See the [command reference](cargo-vescpkg-command.md) for device selection
and the [workspace guide](../README.md) for product tests and repository checks.
