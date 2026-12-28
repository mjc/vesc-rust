# LCM flasher

Build a private factory image and check it without connecting a board.
The flasher uses Rust and the HK32F030MF4P6 target included in probe-rs 0.32.0.
It needs no Python, external pack, OpenOCD or separate probe-rs installation.

```sh
cargo build --locked -p lcm-flash
TOOL="${CARGO_TARGET_DIR:-target}/debug/lcm-flash"
"$TOOL" --help
```

**Bench only.** This build supports only the PintV board profile. Confirm the
LCM wiring independently of the MCU marking. The [firmware](../lcm-fw/README.md) disables charging and
requires parked Refloat replies for button shutdown. Physical programming and
power behavior still need testing. Use an isolated spare, motor and charger
disconnected, stable power through reset and an independent cutoff. Confirm
the chip marking before attaching. Do not use a rideable board.

## Offline

Set `B` to the directory containing `lcm-loader.bin`, `lcm-a.bin` and
`lcm-b.bin` from the same LCM firmware build. The flasher build above
produces only the host tool.

Choose a private directory outside the checkout. Keep one factory file per
device and retain the original loader binary. Anyone with the factory image
or a backup containing its key can pass host-side image verification. Files must
be new and are created with owner-only access on Unix.

```sh
PRIVATE=$(mktemp -d "$HOME/lcm.XXXXXXXX")
cp "$B/lcm-loader.bin" "$PRIVATE/loader.bin"
"$TOOL" bundle create "$PRIVATE/loader.bin" 1 "$B/lcm-a.bin" "$B/lcm-b.bin" "$PRIVATE/bundle.bin"
"$TOOL" bundle plan "$PRIVATE/bundle.bin" "$PRIVATE/loader.bin"
```

`bundle plan` checks the loader against the trusted copy, validates slot A and the
empty slot B, runs the static Thumb-1 binary verifier, assembles the flash
algorithm in the target SRAM map and stages all 128 pages in memory. The vendor
pack declares an erased value of `0xaa`. The factory format explicitly pads with
`0xff`. All bytes are supplied and verified. Confirm physical erase and
programming behavior on the spare.

Before writing or packaging, `lcm-flash` runs a fast, compiler-agnostic
ARMv6-M (Thumb-1) binary check (works on regular C/ALCM firmware as well as
Rust binaries) that scans literal pools and tracks basic-block register/store
writes:

- All images (standalone `.bin`/`.hex`, loader, and apps) are blocked from
  referencing Option Byte addresses (`0x1FFF_F800..0x1FFF_F818`),
  `FLASH_OPTKEYR` (`0x4002_2008`), `IOMUX` (`0x4001_7C00..0x4001_8000`), or
  legacy STM32F4 Option Byte unlock keys (`0x0819_2A3B`, `0x4C5D_6E7F`), and
  from writing Option Bytes or setting `FLASH_CR` option bits (`OPTPG`, `OPTER`,
  `OPTWRE`, `OBL_LAUNCH`).
- Standalone images (`lcm-flash flash`, `lcm-flash audit`, and `lcm-loader`)
  allow normal cold-boot GPIO setup while blocking reconfiguration of the
  HK32F030MF4P6 SWD debug pins (`PD5` SWDIO, `PB5` SWCLK, and `PA13`/`PA14`).
- Dual-slot applications (`lcm-a`, `lcm-b`, or `lcm-flash audit --slot 0|1`)
  are blocked from reconfiguring any GPIO register, referencing HK32 Option Byte
  unlock keys (`0x4567_0123`, `0xCDEF_89AB`, shared with `FLASH_KEYR`), or
  writing to the Flash controller, Option Bytes, RCC, `SYSCFG` (`0x4001_0000`),
  `IOMUX`, or `GPIOC` outputs (`PC5` charging).

Use `audit` to check any `.bin` or Intel `.hex` image offline before flashing:

```sh
"$TOOL" audit firmware.hex
"$TOOL" audit --slot 0 "$B/lcm-a.bin"
```

## ST-Link over SWD

The [ALCM installer](https://github.com/MrTheConductor/alcm/blob/d025fb503926901964d5d6fca07cce970e468a84/tools/battery_lut_patch/flash.py)
selects `hk32f030mf4p6`, runs `pyocd erase -c` and loads an addressed HEX file.
For that target, pyOCD 0.34.3 and 0.35.1 select the same 780 bytes of main
flash code from `HKMicroChip.HK32F030xMxx_DFP.1.0.17.pack` as probe-rs.
The `main_flash_algorithm_matches_alcm_pyocd_pack` test checks the code and
entry offsets. This flasher uses sector erase and writes a complete 16 KiB
binary at `0x08000000`. Probe connection, erase and reset still need bench tests.

**Keep power on through reset.** Reset can release the firmware's power latch.
If your isolated bench setup relies on the button for power, follow
[ALCM's instructions](https://github.com/MrTheConductor/alcm/wiki/Installing-ALCM)
and hold it from before SWD attachment until the command exits. Use `inspect`
to check the probe's voltage reading before programming. Resolve any unexpected
reading first. The voltage message is advisory.

probe-rs 0.32.0 requires ST-Link V2 J26 or newer, or V3 J3 or newer.
An older V2 that works with pyOCD may fail to open here.

`probe list` enumerates probes without attaching. Read-only commands (`probe inspect`,
`probe backup`, `probe verify`) accept an optional `--probe VID:PID:SERIAL`; when omitted,
`lcm-flash` auto-selects the ST-Link if exactly one is attached and otherwise
fails listing the discovered probes. `probe inspect --json` emits machine-readable
JSON. Write commands (`flash`, `bundle install`, `probe restore`) always require
an explicit `--probe`. A missing or duplicate serial blocks attachment. SWD access
can interrupt a running controller. The tool checks for a Cortex-M0 and checks
the family ID when its debug clock is enabled. Neither identifies the exact board
revision.

```sh
"$TOOL" probe list
"$TOOL" probe inspect
"$TOOL" probe inspect --json
"$TOOL" probe backup "$PRIVATE/original.bin"
"$TOOL" probe verify "$PRIVATE/original.bin"
# Or explicitly select one when multiple ST-Links are connected:
"$TOOL" probe inspect --probe "$PROBE"
```

Keep the printed backup SHA-256 separately. A backup contains two matching
reads of the 16 KiB main flash. It excludes EEPROM and option bytes. `lcm-flash`
keeps SHA-256 verification on the host for backups, `bundle plan`, and
`probe restore`. Stop if the original firmware cannot be read or the restore
path is unproven.

`probe inspect` prints `FLASH_WRPR`, `FLASH_OBR` (`OPTERR`, `RDPRT1`, `RDPRT2`), and
decodes all six Option Byte words at `0x1FFF_F800..0x1FFF_F818` (`OB0` RDP +
USER including `IWDG_SW`, `OB1` `DATA0`/`DATA1`, `OB2` `WRP0`/`WRP1`, `OB3`
`WRP2`/`WRP3`, `OB4` HK32 `IWDG_INI_KEY`/`IWDG_RL_IV`, and `OB5` HK32
`LSI_LP_CTL`/`DBG_CLK_CTL`) with both raw hex and plain-English status.
`flash`, `bundle install`, and `probe restore` also verify unlocked RDP0
(`0x55AA`) and unchanged Option Bytes. `lcm-flash` strips `probe-rs`'s built-in
Option Byte and EEPROM NVM regions and flash algorithms before creating a session
or loader, and refuses to stage writes outside main flash (`0x0800_0000..0x0800_4000`).

`flash` writes any regular standalone HK32F030M firmware (`.bin` or Intel
`.hex`, such as ALCM or stock firmware) strictly inside main flash, rejecting
any Intel HEX record targeting Option Bytes, System Memory, EEPROM, or
peripherals. Pass `--dry-run` to parse, check vectors, run the Thumb-1 audit,
and stage all 128 pages offline with no probe, backup, or `--write`:

```sh
"$TOOL" flash --dry-run firmware.hex
"$TOOL" flash --probe "$PROBE" --current "$PRIVATE/original.bin" --write firmware.hex
```

`flash`, `bundle install`, and `probe restore` replace **all main flash**. All
three require `--write`, an unprotected target (`FLASH_WRPR = 0xffff_ffff`),
unlocked unchanged Option Bytes, and a `--current` file matching the current
main flash byte for byte. They use sector erase, program one page at a time,
read back the entire image, and confirm `FLASH_OBR` and `0x1FFF_F800..0x1FFF_F818`
are unchanged before resetting the target. It may run as soon as the probe
disconnects. None grants mass erase permission or changes option bytes. See
`"$TOOL" flash --help`, `"$TOOL" bundle install --help`, and
`"$TOOL" probe restore --help` for the required arguments. For a restore, first
back up the current contents to a new file. Pass that file as `--current` and
the original backup's recorded digest as `--sha256`. A successful readback
confirms storage only. Check boot separately.

If a write fails, keep the spare powered and preserve the original backup.
After fixing the fault, run `probe backup` to a new file and `probe verify` it.
Use that snapshot of the partial write as `--current` for a retry or restore.
Stop if you cannot get a stable readback.

## Direct UART and BLE OTA

**A fresh SWD install leaves UART updates disabled.** The loader requires
`FLASH_WRPR = 0xffff0000` after reset. That setting protects the first 8 KiB
and prevents full SWD replacement. Provisioning those option bytes is a
separate hardware step pending validation. Use `probe inspect` to check the
register.

On a provisioned spare, use the original bundle file, a newer version, both
new app binaries and an exclusive serial port. Versions are `1..=u32::MAX` and
wrap modulo `2^32` using a forward window of `1..=2^31-1`, so `1` follows
`u32::MAX` while an exact half-space jump (`2^31`) is rejected. Hold the button
for four seconds at startup and release to enter maintenance. Normally the
loader requests the older inactive slot over 115200 8N1; immediately following
an `IWDG` fallback reset (`IWDGRSTF` set), recovery protects the working
fallback slot for that single boot only and requests the newer failed slot
(and any subsequent power cycle or `bench-ota` soft reboot reverts to
targeting the older slot; `--slot` on `ota ble` must match). Stock Refloat
provides telemetry only.

```sh
"$TOOL" ota uart "$PRIVATE/bundle.bin" 2 "$B/lcm-a.bin" "$B/lcm-b.bin" "$PORT"
"$TOOL" ota ble --device "VESC BLE UART" --slot 1 "$PRIVATE/bundle.bin" 2 "$B/lcm-a.bin" "$B/lcm-b.bin"
```

The bootloader performs no SHA-256 or HMAC on-device. It checks CRC-16/XMODEM
manifest and frame integrity, header fields, vector bounds, RFC 1982 version
ordering, flash readback, and commit-last manifest writes with a trailing
CRC-16. `lcm-flash` retains host-side HMAC-SHA256 for bundle/package integrity
and SHA-256 for backup/restore verification. After flash commit and readback the
loader sends a 48-byte CRC-framed completion frame with zeroed tag bytes bound
to the slot and new version. That frame proves flash commit and readback, not
that the new application booted and not a cryptographic device signature. If all
pages were sent and `lcm-flash ota uart` exits with a timeout, the loader may
have already committed the new slot and dropped the completion frame; re-running
the same version then fails with `wrong page or non-increasing version`. Confirm
the running firmware separately after reset. A direct UART update cannot replace
the loader.
