# HK32F030M LCM firmware

Dual-slot bootloader and foreground Light Control Module (LCM) firmware for
the PintV / ADV2 HK32F030MF4P6 (16 KiB flash, 2 KiB SRAM). Run builds and tests
in the [vesc-rust development shell](../../README.md#start-without-hardware).
Test new images on an isolated spare with the motor
and charger disconnected, an independent power cutoff, and a working SWD
restore path. Charging stays disabled (`PC5` strictly LOW).

## Try the light bar on your laptop

Run these commands from the workspace root using the checkout-only
`cargo vesc` alias. The simulator runs the firmware's `App` state machine
with simulated inputs and production shutdown semantics (`App<B, false>`).
`cargo vesc sim -p lcm-fw` starts interactive mode on PintV. Use `standby`,
`park`, `ride`, `vesc`, `click`, `hold`, `step`, `help`, or `quit` (for
example, `ride v=600` simulates 60.0 V).

```sh
cargo vesc sim -p lcm-fw --board adv2 --demo --delay-ms 0 --no-ansi
cargo vesc test -p lcm-fw
cargo vesc emulate -p lcm-fw
```

`cargo vesc emulate -p lcm-fw` runs the Unicorn firmware tests (emulation is
LCM-only). To narrow host tests, pass a filter:
`cargo vesc test -p lcm-fw [filter]`.

## Build the HK32 firmware

```sh
cargo vesc build -p lcm-fw --board pintv
cargo vesc build -p lcm-fw --board adv2
```

Each command builds and audits the loader and both application slots
(`--board pintv` is the default). It prints paths, sizes and SHA-256 digests
for `lcm-loader.bin`, `lcm-a.bin` and `lcm-b.bin`. Use `--out-dir DIR` to copy
all three binaries together, or `--bench-ota` for the bench profile. Under
Cargo's target directory:

- `pintv`: `thumbv6m-none-eabi/release/`
- `pintv --bench-ota`: `lcm-profiles/pintv-bench-ota/thumbv6m-none-eabi/release/`
- `adv2`: `lcm-profiles/adv2/thumbv6m-none-eabi/release/`
- `adv2 --bench-ota`: `lcm-profiles/adv2-bench-ota/thumbv6m-none-eabi/release/`

`--bench-ota` selects a separate bench profile with an automatic boot poll window.
Because `lcm-loader`, `lcm-a`, and `lcm-b` declare `required-features = ["pintv"]`,
`xtask` passes `pintv,adv2` (and appends `,bench-ota` with `--bench-ota`) for ADV2.

- `cargo xtask lcm` checks `adv2,bench-ota` and then production `pintv` (leaving `pintv` in the default target directory), then reports flash and stack budgets.
- `cargo vesc size -p lcm-fw` links all six profiles (`pintv`, `xrv`, `gtv`, `adv-p42a`, `adv-dg40`, `adv2`) against `budget.ld` for firmware size measurements (not stack; use `cargo xtask lcm` for stack budgets). These images are for analysis only.

## Build the bridge or update hardware

`cargo vesc build -p lcm-bridge` produces the BLE-to-UART bridge package
for the VESC controller. The HK32 runs the separate firmware images above.

All commands above run without a device. Treat `cargo xtask lcm-ota` and
SWD flashing as separate device operations. Unlike `lcm-build`, `cargo xtask lcm-ota`
defaults to `--board adv2` and `--ble-name "VESC BLE UART"`; pass `--dry-run`
to build, audit, and print the `lcm-flash ota ble` command without BLE access.
See the [LCM flash guide](../lcm-flash/README.md) before updating a board.

## Architecture

```text
hk32f030m         Memory map, typed register/pin builders, bare-metal Cortex-M0 HAL
vesc-protocol     Short VESC framing (0x02 <len> <payload> <crc16> 0x03)
refloat-protocol  Refloat wire types and LCM poll codec
lcm-protocol      Dual-slot layout, recovery frames, CRC-16/XMODEM, host HMAC (uses hk32f030m, vesc-protocol)
  ├─ lcm-core     Refloat wire codec, battery curves, Display/Lights policy (also uses refloat-protocol, vesc-protocol)
  │    └─ lcm-fw  Bootloader (lcm-loader) + app slots (lcm-a, lcm-b)
  ├─ lcm-bridge   VESC BLE-to-UART OTA bridge package
  └─ lcm-flash    Host packager, ST-Link flasher, Thumb-1 static auditor
```

- `crates/lcm-fw/src/app.rs`: hardware-agnostic `App<B: BoardProfile, BENCH_OTA>`
  controller over `ActiveInput`/`ActiveOutput` polarity ZSTs and `DelayNs`
  (status LED blink, Refloat poll, short-click headlight toggle, stale telemetry
  standby bar, alarm buzzer cadence, guarded shutdown).
- `crates/lcm-fw/src/signal.rs`: zero-sized `ActiveLow<P>` / `ActiveHigh<P>`
  polarity wrappers (`ActiveInput` / `ActiveOutput`).
- `crates/lcm-fw/src/board.rs`: PintV / ADV2 board adapter with compile-time
  `PC5`-guarded `BoardOutput<PORT, PIN>` ZSTs connecting `App` to `hk32f030m::hal`.
- `crates/lcm-fw/src/bin/lcm-loader.rs`: cold-boot init via `UnlockedGpio` →
  `LockedGpio` and `RamcodeReady` typestate tokens, button hold / IWDG fallback
  selection, UART maintenance mode, `GPIOx_LCKR` lock, and slot boot.

## `unsafe` boundary

- `crates/lcm-fw/src/lib.rs` sets `#![deny(unsafe_code)]`, with
  `#![forbid(unsafe_code)]` on `app`, `power`, `signal`, and `module`, and a
  single scoped `#[expect(unsafe_code, ...)]` bootloader-inherited handle claim
  in `board.rs` (`InheritedPeripherals::from_bootloader` in `run_app`);
  `init_loader_hardware` returns `LoaderPeripherals` and threads the zero-sized
  `MillisecondTick`, `Uart1Ready`, and `Pwm100Hz` capabilities directly through
  `board.rs` and `lcm-loader`.
- `crates/hk32f030m/src/memory.rs`, `crates/hk32f030m/src/regs/`, and
  `crates/lcm-core` are `#![forbid(unsafe_code)]`.
- Bare-metal MMIO, `GPIOx_LCKR`, `.ramcode` flash programming, and Cortex-M0
  bootloading live inside `hk32f030m::hal` and the thin `no_std` entry points
  (`lcm-loader`).
- On `target_os = "none"`, `lcm-protocol` excludes SHA-256 and HMAC to stay
  within the 8 KiB loader budget; `hmac`/`sha2` are host-only dependencies.

## HK32F030MF4P6 pinout (TSSOP-20)

| Pin | Function | Mode / safety constraint |
| --- | --- | --- |
| `PA1` | Status LED | Push-pull output, active-low |
| `PA2` | Power latch | Push-pull output, active-high |
| `PA3` | Buzzer | Push-pull output, active-high |
| `PB4` | Headlight / taillight PWM | `TIM1_CH2N` `AF3`, 100 Hz inverted |
| `PB5` | `SWCLK` | Strictly preserved (compile-time checked) |
| `PC3` | Power button | Input with internal pull-up, active-low |
| `PC4` | `ADC1` input | Analog `AF7` |
| `PC5` | Charge MOSFET | Output, **strictly LOW** (never enabled) |
| `PC6` | Reverse headlight direction | Push-pull output, LOW at boot |
| `PC7` | Forward headlight direction | Push-pull output, LOW at boot |
| `PD1` | `USART1` TX | `AF1` push-pull, 115200 8N1 |
| `PD2` | `ADC1` input | Analog `AF7` |
| `PD3` | `ADC1` input | Analog `AF7` |
| `PD4` | 10-LED WS2812 status bar | Push-pull output (medium speed), GRB order |
| `PD5` | `SWDIO` | Strictly preserved (compile-time checked) |
| `PD6` | `USART1` RX | `AF1` open-drain, 115200 8N1 |

## Flash layout and boot flow

| Region | Start | Capacity | Reserved | Budget |
| --- | --- | ---: | --- | ---: |
| Loader (`lcm-loader`) | `0x0800_0000` | 8192 B | last 32 B key | <= 8160 B |
| Slot A (`lcm-a`) | `0x0800_2000` | 4096 B | last 128 B manifest | <= 3968 B |
| Slot B (`lcm-b`) | `0x0800_3000` | 4096 B | last 128 B manifest | <= 3968 B |

1. **Dual-slot boot**: `lcm-loader` checks `RCC_CSR`, initializes clocks and
   peripherals, keeps `PC5` LOW and `PB5`/`PD5` intact, and selects the newest
   verified slot using wrapping 32-bit versions (`1..=u32::MAX`, forward window
   `1..=2^31 - 1`).
2. **IWDG auto-fallback**: when a fallback slot exists, the loader arms the
   independent watchdog (~3 s at `PR = /256`, `RLR = 1335`). If `IWDGRSTF` is
   set on the next reset, the loader boots the older slot without arming `IWDG`.
3. **Button fallback (1.5–4.0 s)**: holding `PC3` for 1.5–4.0 s blinks the
   status LED every 64 ms and boots the older slot for that boot only.
4. **Maintenance mode (>= 4.0 s)**: holding `PC3` for 4.0 s turns the LED solid
   until release, then enters inactive-slot UART recovery (requiring
   `FLASH_WRPR == 0xFFFF_0000` on production builds). Immediately following an
   `IWDG` fallback reset (`IWDGRSTF` set), recovery protects the working
   fallback slot for that single boot only and requests the newer failed slot;
   after a subsequent power cycle or `bench-ota` soft reboot, `IWDGRSTF` is
   cleared and maintenance again targets the older inactive slot.
5. **BLE / UART OTA flow**: `lcm-bridge` buffers a slot image over BLE
   (verifying full-slot CRC-16 before arming), then serves 128-byte pages as
   the loader requests them. The loader programs and reads back each page,
   commits the manifest (with trailing CRC-16/XMODEM in bytes `126..128`) last,
   and emits the 48-byte completion frame three times (10 ms apart). With
   `bench-ota`, a short ~3 s boot poll window runs automatically on normal
   boots and `BENCH_REBOOT_FRAME` triggers `SYSRESETREQ`.
6. **Lockdown**: before jumping to an app slot, the loader locks `GPIOA` and
   `GPIOB` with `GPIOx_LCKR` (confirming `LCKK` on the second read; failing
   closed if either fails) and attempts `GPIOC`/`GPIOD` when clocked (the
   HK32F030M vendor driver restricts `GPIO_PinLockConfig` to ports A/B, so
   static auditing remains mandatory for `GPIOC`/`GPIOD` incl. `PD5` SWDIO).
   The loader never touches Option Bytes (`0x1FFF_F800..0x1FFF_F818`,
   `FLASH_OPTKEYR`, or `FLASH_CR` bits `0x2230`).

## Runtime behavior

- Short click on `PC3` (`1..12` ticks, ~50–900 ms) toggles headlights on release.
- With no telemetry (or after 20 missed polls), the bar runs a soft teal
  standby sweep and headlights use the standby level (25%).
- With Refloat telemetry, `Display` drives direction/brightness, battery or
  duty bar, fault red bar, and alarm buzzer cadence.
- Shutdown requires releasing `PC3` and then holding it through 31 consecutive
  parked Refloat replies (`state` in `6..=13 | 15`, excluding `14`, pads
  clear, no handtest, `|erpm| <= 10`, `|current| <= 1 A`). On production builds,
  missing replies, motion, or fallback telemetry cancel the hold; `bench-ota`
  builds permit shutdown after 31 held samples with missing or disabled
  telemetry while fresh unsafe telemetry still cancels the hold.

## Useful verification commands

```sh
cargo fmt --all --check
cargo clippy -p hk32f030m --target thumbv6m-none-eabi -- -D warnings -W clippy::pedantic
cargo clippy -p lcm-fw --target thumbv6m-none-eabi --features pintv -- -D warnings
cargo vesc emulate -p lcm-fw
cargo test --locked -p hk32f030m -p lcm-core -p lcm-protocol -p lcm-fw
cargo xtask doc-all
cargo doc -p hk32f030m --target thumbv6m-none-eabi --no-deps
```

See [lcm-flash/README.md](../lcm-flash/README.md) for ST-Link backup,
packaging, and recovery workflows.
