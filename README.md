# vescpkg-rs

Build native [VESC](https://vesc-project.com/) packages in Rust, run their
logic on your laptop, or build the HK32 light controller firmware. This
experimental SDK is unofficial and its APIs can change.

## Start in this checkout

From the repository root, run `devenv shell` unless the environment is already
active. For a one-time check, run `devenv shell -- cargo vesc doctor`.
The [Cargo aliases](.cargo/config.toml) run the tools from this checkout.
No separate CLI installation is needed.

`cargo vesc` is the checkout-only alias for packages and the LCM firmware.
`cargo vescpkg` stays the package tool, and `cargo xtask` runs repo gates.

```sh
cargo vesc doctor
cargo vesc --help
```

Pick a row. These commands work without a connected device.

| Project | Test on the host | Build and audit |
| --- | --- | --- |
| [Keel](crates/keel/README.md) | `cargo vesc test -p keel tests::braking` | `cargo vesc build -p keel` |
| [Float Out Boy](crates/float-out-boy/README.md) | `cargo vesc test -p float-out-boy` | `cargo vesc build -p float-out-boy` |
| [LCM bridge on the ESC](crates/lcm-bridge/src/lib.rs) | `cargo vesc test -p lcm-bridge` | `cargo vesc build -p lcm-bridge` |
| [LCM firmware on the HK32](crates/lcm-fw/README.md) | `cargo vesc test -p lcm-fw` | `cargo vesc build -p lcm-fw --board adv2` |

`cargo vesc test -p NAME [filter]` runs host tests for one crate. For
`lcm-fw` only (there is no emulation for other projects):

```sh
cargo vesc sim -p lcm-fw           # interactive; add --demo for a scripted tour
cargo vesc emulate -p lcm-fw       # Unicorn firmware tests
cargo vesc size -p lcm-fw          # six linked firmware size budgets
```

For PintV firmware builds, pass `--board pintv`. In the simulator, type
`ride`, `standby` or `help`.

## Inspect a package

`build` prints the path to the audited archive. Capture it to inspect the
exact file, even with a custom `CARGO_TARGET_DIR`.

```sh
archive=$(cargo vesc build -p keel)
cargo vesc inspect "$archive"
cargo vesc size -p keel
```

Inside a package directory, `cargo vesc build` and `size` (as well as
`cargo vescpkg` `build`, `check`, `audit` and `size`) infer the package from
Cargo metadata. At the workspace root, use `-p` to choose one. For local
companion help, run `cargo vesc --local keel --help`; see the
[package companions](docs/package-commands.md) for full `cargo vescpkg`
commands.

**Deploy replaces the installed package.** Read the
[device command reference](docs/cargo-vescpkg-command.md) before installing
over USB or BLE. Updating the HK32 is a separate operation covered by the
[LCM flash guide](crates/lcm-flash/README.md).

## Write a package

`cargo vescpkg new my-monitor --template monitor` creates a standalone
package. The other templates are `minimal` and `worker`. Start with the
[package build guide](docs/package-flow.md), [UI and assets](docs/package-ui.md)
and [SDK compatibility](docs/sdk-compatibility.md). The
[workspace map](docs/workspace-layout.md) points to the source for each
product, the SDK and the host tools.

## Check the workspace

Use `cargo xtask check` for the standard contributor checks and
`cargo xtask check-full` for the extended suite. `cargo xtask --help`
lists the individual tasks.
