# vesc-rust

Full-Featured Toolkit for doing VESC development with Rust.

Build native [VESC](https://vesc-project.com/) packages, test your Rust code
on a laptop, or run the Light Control Module (LCM) firmware in a simulator.
The [`vescpkg-rs` SDK](crates/vescpkg-rs/src/lib.rs) gives packages access to
VESC firmware calls, callbacks, threads and settings. This project is
unofficial and the APIs can change.

## Start without hardware

With [devenv](https://devenv.sh/) installed, clone the repository and enter
the development shell. If your editor or terminal already activates devenv,
skip `devenv shell`.

```sh
git clone --recurse-submodules https://github.com/mjc/vesc-rust.git
cd vesc-rust
devenv shell
cargo vesc doctor
```

For a one-time toolchain check from the checkout, run
`devenv shell -- cargo vesc doctor`. The [Cargo aliases](.cargo/config.toml)
run the tools from this checkout without a separate CLI install.

### Build your first package

[Float Out Boy](crates/float-out-boy/README.md) is a Rust port of Refloat.
Run its tests on your laptop, then build and inspect the ARM package.

```sh
cargo vesc test -p float-out-boy
archive=$(cargo vesc build -p float-out-boy)
cargo vesc inspect "$archive"
cargo vesc size -p float-out-boy
```

The build audits the package and prints the path to its `.vescpkg` file.
Capturing that path works even with a custom `CARGO_TARGET_DIR`. Inside a
package directory, `build`, `check`, `audit` and `size` infer the package
from Cargo metadata. At the workspace root, choose one with `-p`.

### Try the light bar

```sh
cargo vesc sim -p lcm-fw --board adv2 --demo
cargo vesc sim -p lcm-fw --board adv2
```

The demo runs the light controller's Rust logic with simulated inputs.
In the interactive session, type `ride`, `standby`, `help` or `quit`.
To run the compiled HK32 firmware under Unicorn, use
`cargo vesc emulate -p lcm-fw`. Simulation and emulation currently support
only the LCM.

## Choose a project

All of these commands run without a connected device.

| Project | Test on the host | Build and audit |
| --- | --- | --- |
| [Float Out Boy](crates/float-out-boy/README.md) | `cargo vesc test -p float-out-boy` | `cargo vesc build -p float-out-boy` |
| [Keel](crates/keel/README.md) | `cargo vesc test -p keel` | `cargo vesc build -p keel` |
| [LCM bridge on the ESC](crates/lcm-bridge/src/lib.rs) | `cargo vesc test -p lcm-bridge` | `cargo vesc build -p lcm-bridge` |
| [LCM firmware on the HK32](crates/lcm-fw/README.md) | `cargo vesc test -p lcm-fw` | `cargo vesc build -p lcm-fw --board adv2` |

For PintV firmware, use `--board pintv`. Run `cargo vesc size -p lcm-fw` to
check the flash budgets for all six board profiles.

## Write your own package

Run `cargo vescpkg new my-monitor --template monitor` to create a standalone
package. The other templates are `minimal` and `worker`. See the
[package build guide](docs/package-flow.md), [UI and assets](docs/package-ui.md)
and [SDK compatibility](docs/sdk-compatibility.md).

**Deploying replaces the installed package.** Read the
[device command reference](docs/cargo-vescpkg-command.md) before installing
over USB or BLE. Updating the HK32 is a separate operation covered by the
[LCM flash guide](crates/lcm-flash/README.md).

## Find a command

- `cargo vesc --help` lists the checkout shortcuts for packages and LCM firmware.
- `cargo vescpkg --help` covers package creation, deployment and device access.
  For [package companions](docs/package-commands.md), try
  `cargo vesc --local fob --help`.
- `cargo xtask check` runs the standard contributor checks. Use
  `cargo xtask check-full` for the extended suite or `cargo xtask --help`
  to list individual tasks.

The [workspace map](docs/workspace-layout.md) points to the code behind
each command, package and firmware image.
