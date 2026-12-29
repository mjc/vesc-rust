# Float Out Boy architecture

The main worker decides **whether to balance and what angle to target**.
The IMU callback decides **how much current to request** from the latest target
and sensor sample. The auxiliary worker owns the LED strip and maintenance
timers. They share one SDK-managed
[`FloatOutBoyPackageState`](../crates/float-out-boy/src/package/state.rs).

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
library. [Package startup](../crates/float-out-boy/src/package.rs) installs
state and reads the 282-byte EEPROM image outside the state lock. One lock
acquisition covers recorder setup and parsing the complete image into package
storage. The SDK then starts workers and registers callbacks and extensions. Lisp can
then query `ext-bms` even if main has yet to finish startup. With monitoring
enabled and firmware 6.05 or later, the [BMS loop](../crates/float-out-boy/package/bms.lisp)
sends cell voltages, temperatures and sample age every 200 ms when available.
The monitor accepts samples as soon as monitoring is enabled, including
before the first main tick. Main evaluates faults from the latest sample.
Changing thresholds keeps the sample. Disabling monitoring clears it.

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
    aux -->|when stopped and due| backup["Firmware backup"]
```

The arrows show data dependencies. A main tick can see the results of several
IMU callbacks. Each takes the state lock independently. On ARM, read-only and
mutable access both use the [same state lock](../crates/vescpkg-rs/src/runtime/mod.rs).
The SDK protects the reply buffer separately.

- [Main](../crates/float-out-boy/src/package/threads.rs) owns motor kinematics
  and ride-modifier history in its worker state and samples footpads and
  motor telemetry before locking. Signed trip distance feeds reverse stop.
  Motor and MOSFET temperatures feed thermal protection. Those three readings
  live for one tick. Main publishes smoothed motor speed, ATR outputs and
  setpoints to shared state. With physical input disabled, one acquisition
  covers an ordinary tick. With UART or PPM selected, main releases the lock
  to sample that input. It checks the source and sample age again under the
  lock. Both paths honor recent app commands, read attitude and update ride
  state, alerts, charging and BMS faults. GPIO and haptic audio run after
  release. A pending settings read or write takes additional acquisitions.
- The [IMU callback](../crates/float-out-boy/src/package/imu_callback.rs)
  samples firmware attitude before taking the lock. It accepts samples less
  than 100 ms old, updates the balance filter, applies motor output and offers
  the recorder a sample while holding the lock. The recorder checks whether
  the sample is due before the callback collects flags and live values.
- Aux checks its renderer and any pending lighting command while taking a
  [snapshot](../crates/float-out-boy/src/package/state/internal_leds.rs).
  A change to effects leaves the wiring alone. Ordinary frames reuse the
  settings in the renderer. With no strip, during startup or after the strip
  fades to black, aux skips frame inputs, current ratios and the animation
  clock. Rendering and device reads happen outside the lock. Only initial
  setup, a hardware refresh or a change in driver health needs a second
  acquisition for the strip.
  B6 stays reserved until the old driver closes. Housekeeping is separate.
  Aux checks distance and retry time locally before locking to check ride state. Backup
  requires more than 200 m since the baseline and a board outside Running.
  Failed writes leave the baseline intact and block retries for five seconds.
  The motor configuration refresh has its own 500 ms timer.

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

[Main evaluates transitions](../crates/float-out-boy/src/package/state/imu_runtime.rs).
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
   Each [smooth setpoint](../crates/vescpkg-rs/src/numeric/smooth_setpoint_compat.rs)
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
    full["Custom config"] -->|parse outside lock| candidate["Staged image"]
    candidate -->|check ride mode under lock| active["Active settings in RAM"]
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
parses the image before taking the state lock. A malformed image never needs
the lock. Under the lock, the callback rejects writes in Handtest or Flywheel
and keeps the board enabled while running. It applies accepted settings in RAM
and requests persistence. A [tune packet](../crates/float-out-boy/src/package/state/tuning.rs)
changes active fields in place. Runtime tuning updates control filters without
queuing a lighting update. Command 4 requests a save and command 5
reloads stored settings.

The [persistence code](../crates/float-out-boy/src/package/state/config_storage.rs)
keeps one requested image in shared state while the active writer owns its
in-flight copy. It defers writes while Running. In Ready, more than a second
must have passed since disengagement. Startup and Disabled allow immediate
writes. A callback or main takes the pending image and a token, releases the
lock for EEPROM I/O, then reports the result with the token so it cannot
overwrite a newer request.

## Telemetry and recording

The [dispatcher](../crates/float-out-boy/src/package/callbacks.rs) routes
package ID 101. The [AppUI](../crates/float-out-boy/package/ui.qml) looks up
field IDs with command 32 and requests realtime values with 31. Command 33
lets a client select fields. A pitch-only request skips battery, temperature,
trip, d-axis current and GNSS reads. The callback reads GNSS if requested
and copies ride data under the lock. After releasing it, the callback reads
the requested firmware values and encodes the reply. Command 10 also reads
d-axis current when building its reply. The recorder uses the readings from
control and never needs those extra firmware calls.

The [recorder](../crates/float-out-boy/src/package/state/data_recorder.rs)
uses a separate ring buffer. The SDK checks whether a sample is due before
Float Out Boy encodes its fields. Command 41 controls recording and requests
data. Commands 42 and 43 carry header and sample replies. See the
[app-data protocol](float-out-boy-protocol.md) for packet layouts.
