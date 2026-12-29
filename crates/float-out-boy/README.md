# Float Out Boy

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="package/resources/icon.svg">
  <img align="right" src="package/resources/icon_light.svg" width="112" height="112" alt="A one-wheeled board with a pink-streaked emo fringe">
</picture>

Float Out Boy is an unofficial Rust port of [Refloat](https://github.com/lukash/refloat), built as a real-world example of the `vescpkg-rs` SDK and `cargo-vescpkg` packaging flow.

The port has a different name on purpose. It follows Refloat's behavior and package design, but it is a separate implementation; retaining the Refloat name would create confusion around releases, bugs, and support.

## Daily development

Run these commands from the workspace root in the
[vesc-rust development shell](../../README.md#start-without-hardware).

```console
$ archive=$(cargo vesc build -p float-out-boy)
$ cargo vesc inspect "$archive"
$ cargo vesc size -p float-out-boy
```

`build` prints the archive path. `inspect` validates that archive and summarizes
its package metadata, Lisp data, and QML. `size -p` reports the selected
package's ELF and archive size details.

For focused host checks, run the deterministic normal-balance trace and the
runtime-thread stack-budget test:

```console
$ cargo vesc test -p float-out-boy app_data_normal_algorithm_trace_matches_float_out_boy_loop_order
$ cargo vesc test -p float-out-boy float_out_boy_runtime_threads_reserve_their_measured_rust_working_areas
```

Run the full host-side package test suite with `cargo vesc test -p float-out-boy`.
For the package companion CLI's current command surface, use:

```console
$ cargo vescpkg --local fob --help
```

See the [package build guide](../../docs/package-flow.md),
[command reference](../../docs/cargo-vescpkg-command.md),
[shell completions](../../docs/completions.md), and
[VS Code setup](../../docs/vscode.md) for the shared workflow.

## Device work

Commands that capture telemetry or install/run a package communicate with a
connected controller. For example, `cargo vescpkg --local fob log` captures
realtime command 31 responses; it needs a reachable device. Treat device
capture and install checks as separate from the host tests and archive checks
above.

## Protocol compatibility

The legacy realtime and all-data commands remain implemented for existing clients. New integrations should use the mask-selected realtime command; the package AppUI uses the internal realtime path and recorder protocol from the pinned cutoff.

See the [app-data protocol](../../docs/float-out-boy-protocol.md) for client
wire formats and the
[architecture reference](../../docs/float-out-boy-architecture.md) for
maintainer-facing control, timing, and persistence boundaries.

## Layout

- `src/` contains the Rust package implementation and host-side tests.
- `package/` contains the QML, LispBM, and rider-facing package assets.
- [`package/README.md`](package/README.md) contains installation, safety, and configuration guidance shown with the packaged application.

## Upstream lineage

Refloat is authored by Lukáš Hrázký and builds on the original Float package by Mitch Lustig, Dado Mista, and Nico Aleman.

- [Refloat source](https://github.com/lukash/refloat)
- [Refloat releases](https://github.com/lukash/refloat/releases)
- [Refloat 1.2 release notes](https://pev.dev/t/refloat-version-1-2/2795)
- [Refloat 1.3 release notes](https://pev.dev/t/refloat-version-1-3/2995)
