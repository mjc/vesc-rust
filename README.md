# vesc-rust

Full-Featured Toolkit for doing VESC development with Rust.

Build native [VESC](https://vesc-project.com/) packages and test your Rust code
on a laptop.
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

## Choose a project

All of these commands run without a connected device.

| Project | Test on the host | Build and audit |
| --- | --- | --- |
| [Float Out Boy](crates/float-out-boy/README.md) | `cargo vesc test -p float-out-boy` | `cargo vesc build -p float-out-boy` |
| [Keel](crates/keel/README.md) | `cargo vesc test -p keel` | `cargo vesc build -p keel` |

The Floatwheel LCM firmware, simulator, flasher and VESC bridge live in
[Ferrous Wheel](https://github.com/mjc/ferrous-wheel-lcm).

## Write your own package

Start with a Rust toolchain. On Linux the CLI needs `pkg-config` and D-Bus
development headers for Bluetooth. The SDK uses libclang to generate VESC
bindings, even for host tests. Building the controller image also needs the
Arm cross compiler and C headers.

On Debian or Ubuntu, install the native dependencies with `apt-get`.

```sh
sudo apt-get install --no-install-recommends pkg-config libdbus-1-dev libclang-dev \
    gcc-arm-none-eabi libnewlib-arm-none-eabi
```

If you manage Rust with rustup, add the target and binary tools once.

```sh
rustup target add thumbv7em-none-eabihf
rustup component add llvm-tools-preview
cargo install --locked cargo-binutils
```

Install both Cargo commands once. To install from Git without a checkout, run

```sh
cargo install --locked --git https://github.com/mjc/vesc-rust cargo-vescpkg
```

If you already have this checkout, use
`cargo install --locked --path crates/cargo-vescpkg` from its root.
`cargo vesc doctor` checks the Rust and Arm tools needed to build packages.

From your projects directory, create and build a monitor.

```sh
cargo vesc new my-monitor --template monitor
cd my-monitor
cargo test
cargo vesc build
```

Edit `gauge_voltage` in `src/main.rs` to calibrate the reading. Change the
display in `package/ui.qml`. The starter pins the SDK to a Git revision.
To work against a local SDK, pass `--sdk-path <checkout>` when creating it.

See [package setup and SDK upgrades](docs/package-flow.md#start-a-package),
[VS Code tasks and debugging](docs/vscode.md), [UI and assets](docs/package-ui.md)
and [SDK compatibility](docs/sdk-compatibility.md).

**Deploying replaces the installed package.** Read the
[device command reference](docs/cargo-vescpkg-command.md) before installing
over USB or BLE.

## Find a command

- `cargo vesc --help` lists the offline package commands. `cargo vesc test`
  forwards its arguments to `cargo test`, including repeated `-p` options.
- `cargo vesc --version` prints the short command's version. Use
  [shell completions](docs/completions.md) for either binary.
- `cargo vescpkg --help` covers package creation, deployment and device access.
  For [package companions](docs/package-commands.md), try
  `cargo vesc --local fob --help`.
- `cargo vescpkg lisp --usb` opens a [LispBM prompt](docs/lisp.md) on the controller.
- [Package size reports](docs/package-size.md) show the ELF and largest symbols.
  [Optional dependency checks](docs/dependency-checks.md) run in a separate devenv profile.
- `cargo xtask check` runs the standard contributor checks. Use
  `cargo xtask check-full` for the extended suite or `cargo xtask --help`
  to list individual tasks.

The [workspace map](docs/workspace-layout.md) points to the code behind
each command and package.
