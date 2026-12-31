# Float Out Boy architecture

The main worker decides **whether to balance and what angle to target**.
The IMU callback decides **how much current to request** from the latest target
and sensor sample. The auxiliary worker owns the internal LED strip.
[Shared channels](../crates/float-out-boy/src/package/state/shared.rs) carry
snapshots, ordered commands, and the latest motor settings. Only the recorder
uses a firmware mutex.

Open the [interactive diagrams](float-out-boy-architecture.html) in a local
browser to follow a ride, inspect lock boundaries or find the files that own
each step. The diagrams work offline.

## What runs where

```mermaid
flowchart TD
    build["ARM binary + Lisp + QML + store assets"] --> pkg[".vescpkg"]
    pkg -.-> ui["VESC Tool · AppUI"]
    pkg -.-> loader["Controller · LispBM"]
    loader -->|load native library| rust["Float Out Boy · Rust"]
    loader -->|optional polling| bms["BMS worker"]
    bms -->|ext-bms| rust
    ui <-->|app data and custom config| rust
    cli["vescpkg-fob log"] <-->|command 31| rust
    lcm["External light controller"] <-->|commands 24–29| rust
    rust <-->|vescpkg-rs| fw["VESC firmware and hardware"]
```

The [build script](../crates/float-out-boy/build.rs) compresses the settings
XML and records the source revision. The [package description](../crates/float-out-boy/package/pkgdesc.qml)
names the loader, interface, description and icons. The
[CLI](../crates/float-out-boy/cli/src/realtime.rs) runs separately and writes
realtime responses to CSV.

The [Lisp loader](../crates/float-out-boy/package/code.lisp) loads the native
library. [Package startup](../crates/float-out-boy/src/package.rs) initializes
`FloatOutBoyShared` in place (`main_state` and `aux_leds` in `OwnerCell`, cold
`data_recorder` in `PackageMutex`, and wait-free channels), reads the 282-byte
EEPROM image, and seeds the recorder buffer. The SDK then starts workers and
registers callbacks and extensions. Lisp can query `ext-bms` even before main
finishes startup. With monitoring enabled and firmware 6.05 or later, the
[BMS loop](../crates/float-out-boy/package/bms.lisp) pushes cell voltages,
temperatures and sample age every 200 ms into `bms_sample` (`ConfigMailbox`).
Main drains the mailbox and evaluates faults from the latest sample. Changing
thresholds keeps the sample. Disabling monitoring clears it.

Main reuses a successful early read. If it failed, main retries the EEPROM
load with default fallback. Main initializes timing and publishes readiness
before aux initializes the strip. On unload, the [SDK](../crates/vescpkg-rs/src/init/mod.rs)
blocks new callbacks and drains the workers. The package stops the recorder
and returns the payload to the SDK for disposal.

## One running ride

```mermaid
flowchart TD
    inputs["Footpads · controller · motor readings"] --> main["Main worker · 500 Hz target"]
    main -->|engagement, faults, target angles, ATR| state["Shared package state"]
    state -->|mode, targets, limits| imu["IMU callback"]
    sample["Acceleration · angular rate · period"] --> imu
    imu -->|attitude and balance current| state
    state -->|filter reconfigure flag| main
    imu --> motor["Motor output policy"]
    main -.->|IMU timeout| motor
    imu --> recorder["Recorder if due"]
    state -->|frame inputs and settings| aux["Aux worker · about 30 Hz"]
    aux -->|motor settings and pin status| state
    aux --> strip["LED rendering and DMA"]
    main -->|when parked and due| backup["Firmware backup"]
```

The arrows show data dependencies across wait-free channels. A main tick can
see the results of several IMU callbacks without either side blocking the other.
Only the cold data-recorder domain uses a `PackageMutex`, and the IMU callback
never locks it — samples move through a bounded `SpscQueue` that main drains.

- [Main](../crates/float-out-boy/src/package/threads/main_worker.rs) exclusively owns
  `FloatOutBoyPackageState` through `OwnerCell<FloatOutBoyPackageState, MainStateTag>`
  (including motor kinematics, ride-modifier history, config storage, and
  odometer backup tracking). Each 500 Hz tick [drains inputs](../crates/float-out-boy/src/package/threads/main_inputs.rs) from `pending_config`,
  `bms_sample`, `aux_motor_config`, `aux_events`, and `main_cmd_queue`. Main ingests
  the latest `imu_to_main` seqlock snapshot, updates ride state, alerts,
  charging, and BMS faults, gates EEPROM config saves and `store_backup_data`
  on the parked-idle predicate, and publishes `main_to_imu*`, `ride_telemetry`,
  `active_config`, `alerts_history`, `main_to_aux`, `runtime_flags`, and
  `lcm_sync`.
- The [IMU callback](../crates/float-out-boy/src/package/imu_callback.rs)
  owns `BalanceFilter`, `PidState`, and `MotorControl` inline in its exclusive
  callback slot. On each sample it reads `main_to_imu*` via wait-free seqlock
  reads, updates the balance filter, applies a 3-variant `MotorCommand`
  (`Disabled`, `IdleBrake`, `Drive`), publishes `imu_to_main`, and pushes
  recorder samples to `recorder_queue` when recording is active.
- [Aux](../crates/float-out-boy/src/package/threads/aux_worker.rs) exclusively owns `FloatOutBoyInternalLedOwner` through
  `OwnerCell<FloatOutBoyInternalLedOwner, AuxLedsTag>`, reads `main_to_aux` and
  `active_config` wait-free, renders LED frames, drives STM32 WS2812 DMA
  without a global allocator, and sends IMU rate and LED status changes through
  the eight-entry `aux_events` queue. Motor settings have one separate slot.
  A new snapshot replaces an unread one. If Main is reading the slot, Aux
  retries on its next pass.
  B6 stays reserved until the old driver closes. Odometer backup persistence
  lives on main alongside EEPROM config saves so flash writes are single-owner
  and parked-idle gated.

The [fixed-rate scheduler](../crates/vescpkg-rs/src/timer.rs) subtracts work
time from the 2 ms main period and sleeps for at least one system tick.
Control uses measured elapsed time. The [frequency trackers](../crates/float-out-boy/src/package/state/frequency_tracker.rs)
start with the configured IMU rate or a 620 Hz estimate if firmware reports
zero. Aux compares the firmware setting with the raw rate main used to
start the tracker. This catches changes during startup and keeps a firmware
setting of zero distinct from the estimated rate. Aux also checks when the
measured rates have settled.

## Engagement and motor output

```mermaid
stateDiagram-v2
    Disabled --> Startup : Enable
    Startup --> Disabled : Disable
    Startup --> Ready : IMU ready
    Ready --> Disabled : Disable
    Ready --> Running : Engagement checks pass
    Running --> Ready : Stop condition or IMU timeout
```

[Main evaluates transitions](../crates/float-out-boy/src/package/state/ride_transition.rs).
Startup and engagement reset control history and seed the board target from
pitch. A disable flag takes effect outside Running. Normal, Handtest and
Flywheel are modes. Inverted riding, wheelslip and target adjustment are
separate parts of [ride state](../crates/float-out-boy/src/protocol/ride_state.rs).

If more than 100 ms pass without an accepted IMU sample, main can move a
running board to Ready and apply the [motor policy](../crates/float-out-boy/src/package/motor_control.rs)
itself. Recovery needs fresh data and more than 200 ms since the last timeout
before engagement checks can pass. Ready can also accept a remote move.

### From a target angle to current

1. Main selects centering, reverse stop or protective pushback.
   [Reverse Stop](../crates/float-out-boy/src/package/state/reverse_stop.rs)
   scales a full 13° change over 0.18 m of travel and filters progress at 3 Hz.
   Reversing direction can bring the target back toward zero.
2. [Ride modifiers](../crates/float-out-boy/src/package/state/ride_modifiers.rs)
   combine the base target with remote, terrain, torque, brake and turn tilt.
   Each [smooth setpoint](../crates/vescpkg-rs/src/numeric/smooth_setpoint.rs)
   tracks its value and direction. Engagement clears motion history and
   keeps the filter coefficients. Inverted riding freezes some modifiers.
3. While Running, the IMU callback reads the targets and advances the
   [balance loop](../crates/float-out-boy/src/balance/step.rs). It uses the PID
   gains and booster settings prepared when the configuration or mode
   changed. The [motor constant](../crates/float-out-boy/src/motor_torque.rs)
   converts rate and booster torque to current for soft start. The loop adds
   the current from the angle and integral terms and clamps the result.
4. Traction control can zero the request. Otherwise the callback applies the
   orientation sign and smooths current. It passes the result directly to
   the [motor policy](../crates/float-out-boy/src/package/motor_control.rs).
   Telemetry reads the published current and booster torque from
   [RideData](../crates/float-out-boy/src/package/state.rs); private PID and
   soft-start state stay in `FloatOutBoyPackageState` so app-data replies do
   not copy them.
   A zero request commands zero current. With no request, the policy can
   still play a tone or apply the idle brake.

## Configuration and persistence

```mermaid
flowchart LR
    full["Custom config"] -->|parse once| candidate["Staged image"]
    candidate -->|Main checks live mode| active["Active settings in RAM"]
    tune["Tune commands"] -->|edit fields| active
    active -->|refresh gains and booster settings| gains["Balance loop settings"]
    gains --> imu["Running IMU callback"]
    active -->|custom write or save| pending["Pending image"]
    pending -->|eligible to write| storage["EEPROM"]
    storage -->|startup or restore| active
```

The [serialized image](../crates/float-out-boy/src/config.rs) occupies the first
282 bytes of a 320-byte EEPROM slot, including the four signature bytes
`19 1a 6c 1b`. The [writer](../crates/vescpkg-rs/src/eeprom.rs) zero-fills the
tail, invalidates the signature, writes the payload and commits the signature
last. [Defaults](../crates/float-out-boy/src/conf/default_config.dat) are
embedded in the native image.

The [custom configuration callback](../crates/float-out-boy/src/package/custom_config.rs)
checks the wire image and mode before publishing it. A malformed update leaves
the last valid pending image intact. Main checks its current mode again since
the board can enter Handtest or Flywheel between publication and consumption.
Only a normal-mode borrow can apply the image. Main preserves the running
enablement rule, publishes the active image, then acknowledges the generation.

A [tune packet](../crates/float-out-boy/src/package/state/tuning.rs) changes
active fields in RAM. Runtime tuning uses the latest pending tune and keeps
its order relative to queued edits. Command 4 requests a save and command 5
requests a restore.

[Main owns persistence](../crates/float-out-boy/src/package/state/config_storage.rs).
A full configuration update or explicit save can queue an image while riding.
Only Main can write it, and only after checking live conditions. Running
always defers the write. Ready requires normal mode, low motor speed, a clear
footpad when configured, no remote move or darkride, and elapsed disengagement
and brake cooldowns. Disabled still requires the disengagement delay.
Startup permits configuration writes but excludes odometer backups.

## Telemetry and recording

The [dispatcher](../crates/float-out-boy/src/package/app_data.rs) routes
package ID 101. The [AppUI](../crates/float-out-boy/package/ui.qml) looks up
field IDs with command 32 and requests realtime values with 31. Command 33
lets a client select fields. A pitch-only request skips battery, temperature,
trip, d-axis current and GNSS reads. The [reply code](../crates/float-out-boy/src/package/app_data/replies.rs)
reads the selected firmware values and merges Main’s snapshot with a published
IMU sample. It updates current and booster torque only when the sample belongs
to the same balance reset epoch. Command 10 also reads
d-axis current when building its reply. The recorder uses the readings from
control and never needs those extra firmware calls.

The [recorder](../crates/float-out-boy/src/package/state/data_recorder.rs)
uses a separate ring buffer. The SDK checks whether a sample is due before
Float Out Boy encodes its fields. Command 41 controls recording and requests
data. Missing storage and malformed packets return before the recorder lock.
Valid requests drain pending samples and prepare their replies under the same
lock. Commands 42 and 43 carry header and sample replies. See the
[app-data protocol](float-out-boy-protocol.md) for packet layouts.
