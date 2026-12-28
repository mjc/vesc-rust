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
LCM wiring independently of the MCU marking. The firmware disables charging and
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
or a backup containing its key can authorize updates. Files must be new and
are created with owner-only access on Unix.

```sh
PRIVATE=$(mktemp -d "$HOME/lcm.XXXXXXXX")
cp "$B/lcm-loader.bin" "$PRIVATE/loader.bin"
"$TOOL" factory "$PRIVATE/loader.bin" 1 "$B/lcm-a.bin" "$B/lcm-b.bin" "$PRIVATE/factory.bin"
"$TOOL" plan "$PRIVATE/factory.bin" "$PRIVATE/loader.bin"
```

`plan` checks the loader against the trusted copy, validates slot A and the
empty slot B, assembles the flash algorithm in the target SRAM map and stages
all 128 pages in memory. The vendor pack declares an erased value of `0xaa`.
The factory format explicitly pads with `0xff`. All bytes are supplied and
verified. Confirm physical erase and programming behavior on the spare.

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

`list` enumerates probes without attaching. Set `PROBE` to the exact
`VID:PID:SERIAL` it prints. A missing or duplicate serial blocks attachment.
SWD access can interrupt a running controller. The tool checks for a Cortex-M0
and checks the family ID when its debug clock is enabled. Neither identifies
the exact board revision.

```sh
"$TOOL" list
"$TOOL" inspect --probe "$PROBE"
"$TOOL" backup --probe "$PROBE" "$PRIVATE/original.bin"
"$TOOL" verify --probe "$PROBE" "$PRIVATE/original.bin"
```

Keep the printed backup SHA-256 separately. A backup contains two matching
reads of the 16 KiB main flash. It excludes EEPROM and option bytes. Stop if
the original firmware cannot be read or the restore path is unproven.

`install` and `restore` replace **all main flash**. Both require `--write`, an
unprotected target and a `--current` file matching the current main flash
byte for byte. They use sector erase, program one page at a time and read back the
entire image. After a verified write the tool resets the target. It may run
as soon as the probe disconnects. Neither grants mass erase permission or changes option bytes.
See `"$TOOL" install --help` and `"$TOOL" restore --help` for the required
arguments. For a restore, first back up the current contents to a new file.
Pass that file as `--current` and the original backup's recorded digest as
`--sha256`. A successful readback confirms storage only. Check boot separately.

If a write fails, keep the spare powered and preserve the original backup.
After fixing the fault, run `backup` to a new file and `verify` it. Use that
snapshot of the partial write as `--current` for a retry or restore. Stop if
you cannot get a stable readback.

## Direct UART

**A fresh SWD install leaves UART updates disabled.** The loader requires
`FLASH_WRPR = 0xffff0000` after reset. That setting protects the first 8 KiB
and prevents full SWD replacement. Provisioning those option bytes is a
separate hardware step pending validation. Use `inspect` to check the register.

On a provisioned spare, use the original factory file, a newer version, both
new app binaries and an exclusive serial port. Versions are `1..=u32::MAX` and
wrap modulo `2^32` using a forward window of `1..=2^31-1`, so `1` follows
`u32::MAX` while an exact half-space jump (`2^31`) is rejected. Hold the button
for four seconds at startup and release to enter maintenance. The loader
requests the inactive slot over 115200 8N1. Stock Refloat provides telemetry
only.

```sh
"$TOOL" uart "$PRIVATE/factory.bin" 2 "$B/lcm-a.bin" "$B/lcm-b.bin" "$PORT"
```

The loader verifies the application before committing its manifest and sends an
authenticated completion frame bound to the device key, slot, new version and
committed manifest tag. That frame proves flash commit and readback on the
keyed device, not that the new application booted. If all pages were sent and
`lcm-flash uart` exits with a timeout, the loader may have already committed
the new slot and dropped the completion frame; re-running the same version then
fails with `wrong page or non-increasing version`. Confirm the running firmware
separately after reset. A direct UART update cannot replace the loader.
