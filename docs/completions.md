# Shell completions

Generate completions from the same command definitions used by the CLI.
Use `cargo vesc completions` for the package tools and
`cargo vescpkg completions` for the full CLI, including device commands.

The scripts register the installed executables `cargo-vesc` and
`cargo-vescpkg`. Type the hyphenated name to use their completions. The
space-separated forms use Cargo's own shell integration.

For Bash, run these commands once from the development shell.

```sh
mkdir -p ~/.config/vesc
cargo vesc completions bash > ~/.config/vesc/cargo-vesc.bash
cargo vescpkg completions bash > ~/.config/vesc/cargo-vescpkg.bash
source ~/.config/vesc/cargo-vesc.bash
source ~/.config/vesc/cargo-vescpkg.bash
```

Put only the two `source` lines in your Bash startup file to load these
definitions in future shells without building anything. Regenerate after
upgrading the CLI.

For Zsh, use `zsh` and save each script as `_cargo-vesc` or
`_cargo-vescpkg` in a directory on `fpath` before `compinit`. For Fish,
use `fish` and save the scripts in `~/.config/fish/completions/` with the
executable name and a `.fish` extension. For PowerShell, use `powershell`
and dot-source the saved `.ps1` files from your profile.
