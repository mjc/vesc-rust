# vesc-rust workspace map

The [quick start](../README.md#start-without-hardware) builds and tests a
VESC package with the `vescpkg-rs` SDK.

## Where commands go

- [`cargo vesc`](../crates/cargo-vescpkg/src/vesc.rs) shares the package
  commands with `cargo vescpkg`. Its `test` command calls Cargo directly.
  Both binaries work outside this workspace.
- [`cargo vescpkg`](../crates/cargo-vescpkg/src/main.rs) creates, builds,
  inspects and installs packages. Its [command reference](cargo-vescpkg-command.md)
  covers USB, BLE and [package companions](package-commands.md).
- [`cargo xtask`](../crates/xtask/src/main.rs) runs workspace checks,
  ARM package builds and size audits.

## SDK and shared packages

- [`crates/vescpkg-rs/src/lib.rs`](../crates/vescpkg-rs/src/lib.rs) is the target SDK root. Its modules expose
  firmware calls, callbacks, threads, settings, I/O, and package lifecycle.
- [`crates/vescpkg-rs-sys/src/lib.rs`](../crates/vescpkg-rs-sys/src/lib.rs) owns the raw firmware ABI; `vescpkg-rs`
  provides the safe package-facing wrapper.
- [`vescpkg-build-support`](../crates/vescpkg-build-support/src/lib.rs) prepares package builds from `build.rs`.
- [`crates/vesc-protocol/src/lib.rs`](../crates/vesc-protocol/src/lib.rs) contains shared VESC framing and wire
  codecs. [`crates/refloat-protocol/src/lib.rs`](../crates/refloat-protocol/src/lib.rs) contains Refloat and LCM wire
  types shared by packages and host tools.
- `examples/` has small SDK consumers. `crates/float-out-boy/` is a larger
  package example. See [SDK compatibility](sdk-compatibility.md) for supported
  API boundaries.

## Keel

[`crates/keel/src/main.rs`](../crates/keel/src/main.rs) is the VESC package binary entry point;
[`crates/keel/src/lib.rs`](../crates/keel/src/lib.rs) declares its package library and subsystem modules.
Control, startup, worker, and service coordination are in `control.rs`,
`startup.rs`, `worker.rs`, and `services.rs` under `crates/keel/src/`.
Shared balance and ride calculations live in `crates/keel-core/`; wire types
live in `crates/keel-protocol/`. Simulation and trace tooling are in
`crates/keel-sim/` and `crates/keel-trace/`, and the companion CLI starts at
[`crates/keel/cli/src/main.rs`](../crates/keel/cli/src/main.rs). See the [Keel README](../crates/keel/README.md)
for build and capture commands.

## Float Out Boy

Float Out Boy lives in `crates/float-out-boy/`. Its package entry point is
[`src/main.rs`](../crates/float-out-boy/src/main.rs). Balance logic, package callbacks and state, and app-data codecs
are in `src/balance/`, `src/package/`, and `src/protocol/`. Shipped LispBM and
QML assets are in `package/`. The companion CLI is a separate crate at
`crates/float-out-boy/cli/`.

Start with the [package README](../crates/float-out-boy/README.md), the
[architecture reference](float-out-boy-architecture.md), or the
[protocol reference](float-out-boy-protocol.md), according to whether you are
changing package behavior, internal boundaries, or client wire formats.

## Host tools and UI

- `crates/vescpkg-client/` contains reusable host VESC discovery and transport
  code. `crates/cargo-vescpkg/` contains package management and companion
  command dispatch.
- `crates/vesc-ui-schema/`, `crates/vesc-ui-macros/`,
  `crates/vesc-ui-codegen/`, and `crates/qml-components/` implement declarative
  package UI validation and generation. See [package UI authoring](package-ui.md).

Host-only dependencies belong in `cargo-vescpkg`, `vescpkg-client`, companion
CLI crates, and the UI generation crates. Target code belongs in the SDK,
package crates, and their shared `no_std` crates. Firmware target dependencies
must not include host clients, companion CLIs, or UI generation crates; host
tools must not depend on package SDK code except when building examples.
