# Build and inspect a Rust VESC package

In the [vesc-rust development shell](../README.md#start-without-hardware),
run these commands from the workspace root. They leave the controller untouched.

```sh
cargo vesc doctor
archive=$(cargo vesc build -p float-out-boy)
cargo vesc inspect "$archive"
cargo vesc size -p float-out-boy
```

The checkout shortcut `cargo vesc` forwards these package operations to
[`cargo vescpkg`](cargo-vescpkg-command.md). In a standalone project with
the package CLI installed, use `cargo vescpkg` instead.

Use `-p keel` to switch products. For a smaller example,
try `-p vesc-example-control-loop-smoke`, `-p vesc-example-alloc-smoke` or
`-p vesc-example-loopback`.

## How selection works

An explicit `-p` wins. For `build`, `check`, `audit` and `size`, you can omit
it inside a package that declares `[package.metadata.vescpkg]`, or point
`--manifest-path` at that package. From a virtual workspace root the CLI
uses the sole declared VESC package or lists the candidates. Commands that
can install a build (`deploy`, `control-loop-deploy` and `watch`) require `-p`.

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

The CLI stages assets and writes the archive under
`<target-dir>/vescpkg/<slug>-<version>/`. The development environment can set
`CARGO_TARGET_DIR`, so use the printed path in scripts. A build stamp records
the package, target, profile, features and ELF digest. A matching stamp lets
`size` and `audit` find the ELF even when a nested build produced it.

[Keel's build script](../crates/keel/build.rs) also supports
`cargo build --release -p keel`. It runs the package builder with a separate
nested Cargo target directory and stages the result under the outer target
directory. The standard `cargo vesc build` path works across all packages.

## Package inputs

Each package owns:

- exactly one Rust binary or static-library target;
- `[package.metadata.vescpkg]` metadata;
- a small `build.rs` calling `vescpkg_build_support::build_current_package()`
  or `vescpkg_build_support::build_package(...)`; and
- an optional recursive `package/` asset tree.

`src/package_lib.bin` is reserved for the compiled native payload; both
`vescpkg-build-support` and `cargo-vescpkg` reject a conflicting asset at that
path.

Supported `[package.metadata.vescpkg]` keys are `name`, `version`,
`audit-builtins` (default `true`), `deny-panic` (default `false`),
`qml-fullscreen` (default `false`), `capabilities` (optional array of known
safe names: `build`, `test`, `audit`, `size`, `inspect`, `sim`, `emulate`,
`debug`), `qml`, `readme`, and `description`. Unknown keys, unknown or
device-write capability names, and wrong types are rejected; `qml`, `readme`,
and `description` are currently parsed and ignored during archive assembly.
`cargo vescpkg resolve --json` shares this resolution with CLI commands, editor
tasks, and CI, and reports the selected target's declared `src_path`. When `package/pkgdesc.qml`
is present, its `pkgDescriptionMd` (`README.md`), `pkgLisp` (`code.lisp`),
`pkgQml` (`ui.qml` or `""`), and `pkgOutput` (`<slug>-<version>.vescpkg`) values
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
