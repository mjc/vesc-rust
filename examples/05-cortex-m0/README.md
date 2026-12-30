# 05: Cortex-M0 (bare-metal companion MCU portability)

Demonstrates using the portable `no_std` crates (`vesc-math`, `vesc-units`,
`vesc-protocol`, and `refloat-protocol`) on a 16 KiB flash / 4 KiB RAM
Cortex-M0 (`thumbv6m-none-eabi`) companion controller such as a light control
module (LCM).

Its linker script ([link.ld](link.ld)) enforces the 16 KiB flash ceiling and
rejects soft-float, integer division, and 64-bit multiply libcalls at link
time under release LTO.

## Check

```sh
cargo xtask thumbv6m-check
```
