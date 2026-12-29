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

In a generated project, set a breakpoint in `gauge_voltage` in `src/main.rs`.
Choose **VESC: Debug starter binary tests** and press F5. Enter the binary
target name (usually the package name). CodeLLDB builds only that binary's unit
test executable with `cargo test --bin TARGET --no-run`, so adding integration
tests does not introduce another artifact for F5 to choose.

In this checkout, use **VESC: Debug workspace library tests** to debug a
package's library unit tests, or **VESC: Debug workspace binary tests** to
debug one binary target's unit tests. Enter the package name, and for the
binary configuration also enter its binary target name. To debug Float Out
Boy, enter `float-out-boy` for both prompts. For Keel, choose the library
or binary configuration and enter `keel` when prompted.

The generator leaves an existing `.vscode` directory alone. You can
[copy the standalone settings](../crates/cargo-vescpkg/src/cli/vscode)
into an older project or merge individual tasks with your own.
