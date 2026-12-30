# 02: Worker (shared state + periodic loop + `VescMessage`)

Builds on [01-echo](../01-echo/README.md) by adding SDK-managed shared runtime
state, a periodic `Worker` thread that releases the state lock before sleeping,
and locally derived `#[derive(VescMessage)]` wire codecs. It does not move a
motor.

Commands:

- `01 <lo> <hi>` — sets a signed little-endian `i16` setpoint; replies `01 00`.
- `02` — replies `02` followed by little-endian `setpoint: i16`,
  `sampled_input: i16`, `output: i16`, and `tick_count: u32` (11 bytes total).
- `03 <ms>` — sets the worker period in milliseconds (`10..=250`, default `33`);
  echoes `03 <ms>` on accept or `03 00` when out of range.

Optional Cargo features:

- `log-output` — logs `output=<n>` through fixed-storage `FirmwareLog` after
  releasing the state lock.
- `multi-worker` — spawns a second lower-priority `Worker` sharing the same
  state.

## Test and build

```sh
cargo vesc test -p vesc-example-worker
cargo vesc test -p vesc-example-worker --features "log-output multi-worker"
cargo vesc build -p vesc-example-worker
cargo vesc size -p vesc-example-worker --build --features log-output
```

## Talk to it on hardware

```sh
cargo vescpkg deploy -p vesc-example-worker --usb
cargo vescpkg device message app-data 1,100,0 --usb
cargo vescpkg device message app-data 2 --usb
```
