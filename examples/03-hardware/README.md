# 03: Hardware (LispBM extensions, EEPROM, GPIO, FOC audio, clocks)

Shows how a safe, allocation-free VESC package interacts with firmware
peripherals and LispBM without `unsafe` or raw `vescpkg-rs-sys` bindings:

- **LispBM extensions**: registers `(ext-triple n)` and `(ext-hw-diag)` during
  package startup.
- **Clocks (`01`)**: reads system ticks, firmware float uptime, and the
  high-resolution timer into a derived `VescMessage`.
- **EEPROM config (`02` read / `03 <u32 le>` write)**: persists a
  signature-checked `CustomConfigImage<8>` in package custom EEPROM only on
  explicit request.
- **FOC audio (`04`)**: requests one restrained 440 Hz, 50 ms, 0.5 V motor beep
  and reports whether firmware played, rejected, or lacked audio support.
- **Leased GPIO (`05`)**: acquires exclusive `DigitalGpioLease` handles for
  `HW_1` and `HW_2`, pulses the clock pin once, and releases both pins on drop.

## Test and build

```sh
cargo vesc test -p vesc-example-hardware
cargo vesc build -p vesc-example-hardware
```

## Talk to it on hardware

```sh
cargo vescpkg deploy -p vesc-example-hardware --usb
cargo vescpkg device message app-data 1 --usb
cargo vescpkg device message app-data 3,120,86,52,18 --usb
cargo vescpkg device message app-data 2 --usb
cargo vescpkg lisp --usb
# (ext-triple 14) -> 42
```

Command `04` drives the motor with a short 0.5 V tone; keep the wheel clear.
