# Float Out Boy

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="package/resources/icon.svg">
  <img align="right" src="package/resources/icon_light.svg" width="112" height="112" alt="A one-wheeled board with a pink-streaked emo fringe">
</picture>

Float Out Boy is an unofficial Rust port of Refloat, built as a real-world example of the `vescpkg-rs` SDK and `cargo-vescpkg` packaging flow.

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

The AppUI writes `1.3.2` to exported tunes for migration compatibility.
The package and its `Info` response use Float Out Boy’s own version, `0.1.0`.

Use the mask-selected realtime command for new integrations. The AppUI uses
the internal realtime and recorder commands. Legacy realtime and all-data
commands remain available for existing clients.

See the [app-data protocol](../../docs/float-out-boy-protocol.md) for client
wire formats. The [architecture guide](../../docs/float-out-boy-architecture.md)
and [interactive diagrams](../../docs/float-out-boy-architecture.html) trace
control, timing and persistence. Open the HTML file locally to explore it.

## Layout

- `src/` contains the Rust package implementation and host-side tests.
- `package/` contains the QML, LispBM, and rider-facing package assets.
- [`package/README.md`](package/README.md) contains installation, safety, and configuration guidance shown with the packaged application.

## Credits

Refloat is authored by Lukáš Hrázký and builds on the original Float package by Mitch Lustig, Dado Mista, and Nico Aleman.
