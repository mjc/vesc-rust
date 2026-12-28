# Keel

Keel is a VESC direct-drive balance package (`Keel-0.1.0.vescpkg`). Run these commands from the workspace root in the
[vesc-rust development shell](../../README.md#start-without-hardware).
You can build and test Keel without a board.

```sh
archive=$(cargo vesc build -p keel)
cargo vesc size -p keel
cargo vesc inspect "$archive"
cargo vesc test -p keel --lib tests::braking
cargo vesc --local keel --help
```

See the [package build guide](../../docs/package-flow.md),
[command reference](../../docs/cargo-vescpkg-command.md),
[shell completions](../../docs/completions.md), and
[VS Code setup](../../docs/vscode.md) for the shared workflow.

The build prints the archive path, so `$archive` works with a custom
`CARGO_TARGET_DIR`. For companion commands beyond help, use
[`cargo vescpkg --local keel`](../../docs/package-commands.md). It runs
the workspace's `vescpkg-keel` binary even if another version is on `PATH`.

Use `cargo vesc build -p keel` to build and validate the firmware archive. A
plain `cargo build --release -p keel` builds Keel's Rust targets and generated
settings assets without launching another Cargo build.

For scripts that still need archive creation from a release build, enable the legacy helper explicitly:

```sh
cargo build --release -p keel --features legacy-release-build
```

The helper stages the archive under the target directory. Nested package builds set `VESCPKG_IN_BUILD_SCRIPT`, so they do not start another release build even when the outer Cargo command enables `--all-features`.

## Offline checks

Run these checks without a controller.

```sh
cargo test -p keel -p keel-core
cargo test --locked -p keel --lib tests::replay -- --nocapture
cargo test --locked -p keel --lib interrupted_keel_saves
cargo test --locked -p vescpkg-keel --test replacement -- --nocapture
QT_QUICK_CONTROLS_STYLE=Basic qmltestrunner -platform offscreen -import crates/keel/tests/imports -input crates/keel/tests/tst_panel.qml
```

Choose another [test module](src/tests/) in place of `tests::braking`.
The UI test requires `qmltestrunner`, Qt Quick Controls and Qt Test.

`tests::replay` runs the registered callbacks and worker against simulated
firmware. Set `KEEL_PRINT_REPLAY=1` for the ordered event trace. Host timings
use a laptop clock and simulated firmware calls. Use `keel status` to measure
controller timings separately.

For rider and board simulations, see the [Keel simulator](../keel-sim/README.md).

  ```sh
  cargo test -p keel-sim --lib --examples
  cargo run -p keel-sim --release --example compare > pairs.csv
  ```

- **Stack audit:** Pass `VESCPKG_REPORT_STACK=1` during a build to print ARM call-chain stack estimates (`package stack: <fn> <used>/<budget> bytes`):

  ```sh
  VESCPKG_REPORT_STACK=1 cargo vescpkg size-report -p keel --build
  ```

  Estimates cover package call chains visible in the ARM disassembly; indirect firmware calls can consume extra stack.
- **Offline trace tools:** `trace-align` and `trace-rundown` work strictly on local CSV files:

  ```sh
  cargo vescpkg --local keel trace-align old.csv > aligned.csv
  cargo vescpkg --local keel trace-rundown ride.csv
  cargo vescpkg --local keel trace-rundown ride.csv --motion motion.csv --json
  ```

- **Package replacement (simulated flash):** `cargo test --locked -p vescpkg-keel --test replacement -- --nocapture` builds both release archives, prints their SHA-256 digests, and exercises full and interrupted uploads against simulated flash, restoring Float Out Boy on interruption. Identity and digest checks belong to that test fixture.
- **Interrupted settings saves (simulated EEPROM):** Keel uses custom EEPROM words 112–127. The current Float Out Boy image occupies words 0–79. `interrupted_keel_saves` exercises every write interruption in the 64-byte Keel settings record (`failed_write` 0 through 16). If a save fails after Keel clears the signature, Keel falls back to firmware calibration on restart. Retrying a save requires the intended settings.

## Device operations

> **Keel starts armed in Ride mode on every load.** Closing the panel does
> not disarm the board. Use a setup that prevents motor output for diagnostics.

See [device selectors](../../docs/cargo-vescpkg-command.md) and [companion dispatch](../../docs/package-commands.md) before connecting to a controller.

| Command | Controller effect |
| --- | --- |
| `cargo vescpkg --local keel status` | Read-only status and diagnostics query (`KEEL\x02\x00`, `KEEL\x02\x0c`). |
| `cargo vescpkg --local keel timing` | Read-only control-loop timing query (`KEEL\x02\x05`). |
| `cargo vescpkg --local keel config` (no override flags) | Read-only settings and persistence query (`KEEL\x02\x0a`, `KEEL\x02\x0d`). |
| `cargo vescpkg --local keel config --<field> <value> ...` | **Mutating:** validates, updates live settings (`KEEL\x02\x0b`), verifies RAM readback, and queues an EEPROM write once idle. |
| `cargo vescpkg --local keel trace --aligned --output ride.csv` | **Freezes passive capture** (`KEEL\x02\x06`) on the board until resumed; downloads trace pages (`KEEL\x02\x07`) and action 14 target pages (`KEEL\x02\x0e`). |
| `cargo vescpkg --local keel trace ... --resume` | Same capture freeze and download, then **resumes passive capture** (`KEEL\x02\x08`) after writing the CSV (and syncing it when `--aligned` is set). |
| VESC terminal `keel status` / `keel config` / `keel plot` | Read-only queries. |
| VESC terminal `keel plot on` / `keel plot off` | **Mutating:** toggles runtime plotting state. |
| `cargo vescpkg package-install` / `deploy` / `erase-package` | **Mutating:** replaces or erases package Lisp, QML, and native payload (`package-install` and `deploy` also request start; `erase-package` stops and erases). |

Reinstalling an archive replaces package code and UI; it cannot restore a changed firmware configuration or another package's saved settings. Back up those independently and keep original archives and digests. An interrupted transfer can leave mismatched code and UI.

## Startup, dismount, and braking

Keel starts armed in Ride mode on every load. It waits for clear pads and a stable mount before commanding the motor. A dismount ends balance control and leaves Ride armed. Closing the panel does not disarm the board.

During a healthy dismount, Keel maintains balance through the 250 ms contact delay. If both pads remain clear and opposing current is authorized, it switches directly to a 6 A brake request without releasing the motor. High duty saturates balance assistance while Ride remains active; `assist_limit` reports that limit. Full voltage and thermal margin are required. Contact, reversal, stale data or another hard protection fault ends braking without a retry.

Keel refreshes the 6 A request while the motor remains above 10 ERPM, so braking can continue beyond one second while the wheel is moving. At 49 ERPM, Refloat latches its idle parking brake: Keel requests zero duty while speed stays below 2,000 ERPM. After more than one second without motion, it sets current to zero. This describes the requested output behavior, not a verified hold force.

During braking, status stage 13 identifies the brake request. The signed drive command is zero. The terminal `keel status` output reports the most recent protection limit as `last_limit`. The frozen trace keeps its numeric stop reason for older readers. `vescpkg-keel trace` also prints the reason's name in human and JSON output. The last sample at the balance stop triggers the post-contact rundown capture. It keeps 12 dense samples, then records at roughly 20 ms intervals through up to a third of the ring. In a long rundown, the periodic allowance can fill, leaving larger gaps between later timestamps.

## Configuration and VESC Tool

The package stores its settings in a versioned `KL02` EEPROM image. Its custom configuration XML defines the fields shown by VESC Tool. Configuration changes are validated before they replace the saved settings.

## App data and trace capture

The `KEEL\x02` app-data protocol provides status and diagnostics, balance controls, settings access, and CCM trace capture. Trace data can be downloaded to a CSV file with the `cargo vescpkg --local keel trace` command in `cargo-vescpkg`. Use `cargo run -p cargo-vescpkg -- keel --help` and `cargo run -p cargo-vescpkg -- keel trace --help` for available options.

With updated firmware and a refreshed `vescpkg-keel` CLI, `vescpkg-keel trace --aligned --output ride.csv` writes an aligned capture and decodes reserved action 14 output markers. To align an older CSV offline, run `cargo vescpkg --local keel trace-align old.csv > aligned.csv`. The aligned CSV includes `elapsed_s`, `cmd_time_s`, `cmd_age_ticks`, `target_pitch_rad`, and optional `brake_a` and `park_zero_duty` fields. `brake_a` reports the 6 A brake request separately from the signed drive command `cmd_a` and measured current `iq_a`. `park_zero_duty=true` marks zero-duty parking. These markers do not appear as pitch targets. Command times are relative to the first sample and can be negative. `cmd_time_s` is derived from the age of the previous command and is blank when the age is absent or saturated at 65534 ticks. Target pitch is positive nose down and records the Ride reference associated with the most recently issued command, not a value sent directly to the motor. Captures without a previous issued command have no target, and older captures do not contain target values.

Use `cargo vescpkg --local keel trace-rundown ride.csv` to summarize an aligned trace without connecting to a board. Add `--motion motion.csv` to include a separate VESC motion capture from the same session, or `--json` for machine-readable output. The report uses the sample before the first brake or park marker as its reference. If the trace has no such marker, the final trace sample is only a reference point; it does not establish a brake request or stopping time. Sampled zero ERPM is the first recorded zero-speed sample, not an exact stopping time. Motion current (`motor_total_a`) is measured telemetry and is not the Keel brake command.

Each stored sample now uses 26 bytes instead of 24. The heap fallback keeps its 10,752-byte allocation and holds 413 rows instead of 448. The 24 KiB firmware recorder holds 945 rows instead of 1024.

The VESC terminal command `keel status` reports two peak durations in microseconds since package startup. `max_callback_us` covers the IMU handler from before the first state lock through publication or rejection. `max_work_us` covers the worker's controller calculation. Both use the firmware timer. The callback measurement excludes the firmware wrapper and final unlock.

The `ext-keel-bms` LispBM extension supplies battery telemetry to Keel.

The host tests never connect to a board. Physical qualification requires separate authorization and a stationary check of controller identity, package and UI, settings readback and fault state before any ride evaluation. Use a setup that prevents motor output for diagnostics. The normal Keel release can drive the motor.
