# Optional Rust checks

Run these commands from the checkout to load the extra tools for one shell.

```sh
devenv --profile dependency-checks shell
cargo machete
cargo deny check bans sources
cargo bloat --release --crates --bin cargo-vescpkg
```

`cargo machete` flags direct dependencies it cannot find in source. Check
generated Rust, macro expansions, and target-specific features before removing
one. The repository has no custom `deny.toml`, so `cargo deny` uses its
defaults. These reports are advisory and run independently of CI.

The bloat example analyzes the host CLI. For the exact ARM ELF in a package,
use the [package size report](package-size.md).
