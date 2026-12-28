# Package size reports

`cargo vesc size` resolves the package's selected Cargo artifact and reports
its ELF and, when available, the staged `.vescpkg` archive. It reuses existing
artifacts by default. Add `--build` to rebuild the selected target before
reporting.

Use `--top N` to set the number of largest ELF symbols included in the text
report and JSON `top_symbols` array. The default is 20.

Use `--compare PATH` to compare the current `.vescpkg` archive with a captured
upstream archive. The command does not build the upstream package. For a
previously built current package, its staged archive must match the selected
ELF; otherwise pass `--build` or explicitly supply artifacts with `--elf` and
`--vescpkg`.

## Get the exact ELF path

Add `--json` and read `elf_path` from the JSON object. This field is the path of
the ELF that the size report inspected, resolved by Cargo artifact identity;
it can be passed directly to another tool without guessing a target directory.
For example:

```sh
cargo vesc size -p float-out-boy --json > size.json
elf=$(jq -r '.elf_path' size.json)
printf 'Inspected ELF: %s\n' "$elf"
```

JSON handles paths containing spaces. Keep the path as one quoted argument
when using shell tools:

```sh
cargo vesc size --elf "/tmp/build output/firmware.elf" --json > size.json
elf=$(jq -r '.elf_path' size.json)
some-tool "$elf"
```

For an explicit ELF, `elf_path` preserves the supplied path spelling. For a
Cargo-selected artifact, it reports the resolved artifact path. If no ELF is
part of the report, `elf_path` is `null`.

## cargo-bloat

`cargo-bloat` is useful for symbol-level exploration when rebuilding or
re-resolving a Cargo target is acceptable. It does not accept an arbitrary ELF
path as its primary input; it selects and builds a Cargo target itself. That
makes it unsuitable for scripts that must analyze the exact existing artifact
selected by `cargo vesc size`. Use the report's `elf_path` as the artifact
identity and choose a tool that accepts that ELF path directly.
