# 01: Echo (stateless package + app data)

Smallest complete native VESC package: no shared state, no background threads,
and no heap allocator. It registers one `AppDataHandler` through
`vesc_package!` and replies to three commands:

- `00` — ping; replies `00`.
- `01 <bytes...>` — echoes the request back unchanged.
- `02` — replies `02` followed by the wrapping firmware uptime in milliseconds
  as a little-endian `u32`.

## Test and build

```sh
cargo vesc test -p vesc-example-echo
cargo vesc build -p vesc-example-echo
```

## Talk to it on hardware

```sh
cargo vescpkg deploy -p vesc-example-echo --usb
cargo vescpkg device message app-data 1,9,8 --usb
cargo vescpkg device message app-data 2 --usb
```
