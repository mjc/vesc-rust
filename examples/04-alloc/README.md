# 04: Alloc (opt-in `VescAllocator`)

Most VESC packages stay allocation-free (`01-echo` through `03-hardware`).
When a package genuinely needs dynamic collections, enable `vescpkg-rs`'s
`global-allocator` feature to wire `extern crate alloc` onto VESC's firmware
allocator and opt out of the default zero-panic builtin audit in
`[package.metadata.vescpkg]`.

This package accepts an app-data payload, builds a reversed copy in a heap
`Vec<u8>`, and returns it.

## Test and build

```sh
cargo vesc test -p vesc-example-alloc
cargo vesc build -p vesc-example-alloc
```

## Talk to it on hardware

```sh
cargo vescpkg deploy -p vesc-example-alloc --usb
cargo vescpkg device message app-data 1,2,3,4 --usb
```
