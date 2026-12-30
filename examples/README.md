# Examples

Each example is a self-contained crate that introduces one SDK layer. All four
VESC packages (`01` through `04`) forbid `unsafe`, run host tests through
`FirmwareTest`, and are built and ELF-audited for `thumbv7em-none-eabihf` by
`cargo xtask arm-gates`.

| Example | Package | Layer |
| --- | --- | --- |
| [01-echo](01-echo/README.md) | `vesc-example-echo` | Stateless `VescPackage`, `vesc_package!`, and `AppDataHandler` |
| [02-worker](02-worker/README.md) | `vesc-example-worker` | Shared runtime state, periodic `Worker`, `#[derive(VescMessage)]`, and `FirmwareLog` |
| [03-hardware](03-hardware/README.md) | `vesc-example-hardware` | `LispBM` extensions, signature-checked `Eeprom`, leased `Gpio`, `FocAudio`, and `FirmwareClock` |
| [04-alloc](04-alloc/README.md) | `vesc-example-alloc` | Opt-in `VescAllocator` (`global-allocator`) and `extern crate alloc` |
| [05-cortex-m0](05-cortex-m0/README.md) | `vesc-example-cortex-m0` | Bare-metal `thumbv6m-none-eabi` binary linking `vesc-math`, `vesc-units`, `vesc-protocol`, and `refloat-protocol` under 16 KiB |

## Run without hardware

```sh
cargo vesc test -p vesc-example-echo -p vesc-example-worker -p vesc-example-hardware -p vesc-example-alloc
cargo vesc build -p vesc-example-echo
cargo xtask package-examples
cargo xtask thumbv6m-check
```

## Deploy and talk to a package

Use the generic `cargo vescpkg` deploy and app-data commands — examples do not
need custom CLI subcommands:

```sh
cargo vescpkg deploy -p vesc-example-echo --usb
cargo vescpkg device message app-data 1,9,8 --usb
```
