# VS Code for Rust VESC packages

Open the checkout or a generated project with the Rust and Arm tools on
your PATH. For the checkout, run `code .` from the devenv shell. Install the
recommended rust-analyzer and CodeLLDB extensions.

Use **Terminal → Run Task** for these commands.

| Task | Command |
| --- | --- |
| VESC: Host tests | `cargo vesc test` |
| VESC: Build package | `cargo vesc build` |
| VESC: Check package | `cargo vesc check` |
| VESC: Size report | `cargo vesc size --build` |

In this checkout each task asks for a Cargo package name and passes it as
`-p NAME`. Try `float-out-boy`. A generated project runs the command directly
from its own root. None of these tasks connects to hardware.

## Debug a host test

In a new monitor project, set a breakpoint in `gauge_voltage` in
`src/main.rs`. Choose **VESC: Debug host package tests** and press F5.
CodeLLDB asks Cargo to build the tests with `cargo test --no-run` and
launches a host test binary. Select the binary containing your test if
prompted. In the checkout, enter the package name first.

The generator leaves an existing `.vscode` directory alone. You can
[copy the standalone settings](../crates/cargo-vescpkg/src/cli/vscode)
into an older project or merge individual tasks with your own.
