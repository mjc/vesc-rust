# vescpkg-rs

Build native [VESC](https://vesc-project.com/) packages in Rust, run their
logic on your laptop, or build the HK32 light controller firmware. This
experimental SDK is unofficial and its APIs can change.

## Start in this checkout

From the repository root, run `direnv allow` to load the Nix environment
or enter it with `nix develop`. The [Cargo aliases](.cargo/config.toml) run
the tools from this checkout. No separate CLI installation is needed.

```sh
cargo vescpkg doctor
cargo vescpkg --help
```

Pick a row. These commands work without a connected device.

| Project | Test on the host | Build and audit |
| --- | --- | --- |
| [Keel](crates/keel/README.md) | `cargo test -p keel --lib tests::braking` | `cargo vescpkg build -p keel` |
| [Float Out Boy](crates/float-out-boy/README.md) | `cargo test -p float-out-boy` | `cargo vescpkg build -p float-out-boy` |
| [LCM bridge on the ESC](crates/lcm-bridge/src/lib.rs) | `cargo test -p lcm-bridge --test ota` | `cargo vescpkg build -p lcm-bridge` |
| [LCM firmware on the HK32](crates/lcm-fw/README.md) | `cargo xtask lcm-sim` | `cargo xtask lcm-build --board adv2` |

For PintV, use `--board pintv`. In the simulator, type `ride`, `standby`
or `help`. To watch a scripted tour, run `cargo xtask lcm-sim --demo`.

## Inspect a package

`build` prints the path to the audited archive. Capture it to inspect the
exact file, even with a custom `CARGO_TARGET_DIR`.

```sh
archive=$(cargo vescpkg build -p keel)
cargo vescpkg inspect "$archive"
cargo vescpkg size -p keel
```

Inside a package directory, `build`, `check`, `audit` and `size` infer the
package from Cargo metadata. At the workspace root, use `-p` to choose one.
Run `cargo vescpkg --local keel --help` or `cargo vescpkg --local fob --help`
to explore the [package companions](docs/package-commands.md).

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
