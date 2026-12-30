{pkgs, inputs, config, ...}: let
  armEmbedded =
    if builtins.hasAttr "gcc-arm-embedded-13" pkgs
    then pkgs."gcc-arm-embedded-13"
    else pkgs.gcc-arm-embedded;
  armTargets = ["thumbv7em-none-eabihf" "thumbv6m-none-eabi"];
  # shortcut: wraps prebuilt rust-overlay 1.101.0 because upstream's arm_none.rs
  # sets `frame_pointer: FramePointer::Always` (to preserve LR across noreturn
  # calls for debugging) and `FramePointer::ratchet` is one-way so
  # `-C force-frame-pointers=no` cannot lower it; prebuilt rust-std also bakes
  # frame pointers in. Upstream lowered it to NonLeaf in rust-lang/rust
  # 555a777654 (after 1.101.0), which still keeps frame pointers in non-leaf
  # functions. Keep the jq assertion so a future bump flags the change.
  armNoFpOverlay = final: prev: let
    rustBase = prev.rust-bin.stable."1.101.0".default.override {
      extensions = ["llvm-tools-preview" "rust-src"];
    };
    armSpecs = final.runCommand "rust-arm-no-fp-specs-1.101.0" {
      nativeBuildInputs = [final.jq];
    } ''
      mkdir -p "$out"
      for target in ${final.lib.escapeShellArgs armTargets}; do
        RUSTC_BOOTSTRAP=1 ${rustBase}/bin/rustc \
          --print target-spec-json -Z unstable-options --target "$target" \
          | jq -e 'if ."frame-pointer" == "always" then ."frame-pointer" = "may-omit" else error("unexpected frame-pointer for " + $target) end' \
            --arg target "$target" > "$out/$target.json"
      done
    '';
    buildArmStd = target: final.stdenv.mkDerivation {
      name = "rust-std-no-fp-1.101.0-${target}";
      dontUnpack = true;
      buildCommand = ''
        export HOME="$TMPDIR" CARGO_HOME="$TMPDIR/cargo"
        mkdir -p "$CARGO_HOME" "$TMPDIR/ws/library" "$out/lib/rustlib/${target}/lib"
        printf '[source.crates-io]\nreplace-with = "vendored"\n[source.vendored]\ndirectory = "${rustBase}/lib/rustlib/src/rust/library/vendor"\n' > "$CARGO_HOME/config.toml"
        ln -s "${rustBase}/lib/rustlib/src/rust/library/"{core,alloc,compiler-builtins,stdarch,portable-simd} "$TMPDIR/ws/library/"
        printf 'cargo-features = ["public-dependency"]\n[workspace]\nresolver = "2"\nmembers = ["library/alloc"]\n[profile.release]\nopt-level = "z"\ncodegen-units = 1\npanic = "abort"\n[profile.release.package.compiler_builtins]\ncodegen-units = 10000\n' > "$TMPDIR/ws/Cargo.toml"
        RUSTC="${rustBase}/bin/rustc" RUSTC_BOOTSTRAP=1 CARGO_TARGET_DIR="$TMPDIR/target" \
        CARGO_ENCODED_RUSTFLAGS="-Cembed-bitcode=yes" \
          ${rustBase}/bin/cargo build --offline --release --package alloc --features compiler-builtins-mem \
            --manifest-path "$TMPDIR/ws/Cargo.toml" --target "${armSpecs}/${target}.json" -Z json-target-spec
        cp "$TMPDIR/target/${target}/release/"{build/{core,compiler_builtins,alloc}/*/out,deps}/lib{core,compiler_builtins,alloc}-*.{rlib,rmeta} \
          "$out/lib/rustlib/${target}/lib/" 2>/dev/null || true
        for c in core compiler_builtins alloc; do
          ls "$out/lib/rustlib/${target}/lib/lib$c-"*.rlib >/dev/null
          ls "$out/lib/rustlib/${target}/lib/lib$c-"*.rmeta >/dev/null
        done
      '';
    };
  in {
    rust-arm-base = rustBase;
    rust-arm-no-fp = final.runCommand "rust-arm-no-fp-1.101.0" {} ''
      cp -rs --no-preserve=mode "${rustBase}/." "$out"
      rm -rf "$out/lib/rustlib/"{${final.lib.concatStringsSep "," armTargets}}
      ${final.lib.concatMapStringsSep "\n" (t: ''ln -s "${buildArmStd t}/lib/rustlib/${t}" "$out/lib/rustlib/${t}"'') armTargets}
      rm -f "$out/bin/cargo-clippy"
      cp "${rustBase}/bin/cargo-clippy" "$out/bin/cargo-clippy"
      for tool in rustc clippy-driver rustdoc; do
        rm -f "$out/bin/$tool"
        cat > "$out/bin/$tool" <<'EOF'
      #!@BASH@
      set -euo pipefail
      args=(); rewrite=false; has_sysroot=false; next=false
      for arg in "$@"; do
        if "$next"; then
          next=false
          case "$arg" in
            thumbv6m-none-eabi|thumbv7em-none-eabihf)
              args+=("@SPECS@/$arg.json"); rewrite=true; continue ;;
          esac
        fi
        case "$arg" in
          --target) next=true ;;
          --target=thumbv6m-none-eabi|--target=thumbv7em-none-eabihf)
            args+=("--target=@SPECS@/''${arg#--target=}.json"); rewrite=true; continue ;;
          --sysroot|--sysroot=*) has_sysroot=true ;;
        esac
        args+=("$arg")
      done
      if "$rewrite"; then
        "$has_sysroot" || args+=("--sysroot" "@SYSROOT@")
        exec env RUSTC_BOOTSTRAP=1 @RUST_BASE@/bin/@TOOL@ "''${args[@]}" -Z unstable-options
      fi
      exec @RUST_BASE@/bin/@TOOL@ "''${args[@]}"
      EOF
        substituteInPlace "$out/bin/$tool" \
          --replace-fail '@BASH@' '${final.bash}/bin/bash' \
          --replace-fail '@SPECS@' '${armSpecs}' \
          --replace-fail '@SYSROOT@' "$out" \
          --replace-fail '@RUST_BASE@' '${rustBase}' \
          --replace-fail '@TOOL@' "$tool"
        chmod +x "$out/bin/$tool"
      done
    '';
  };
  system = pkgs.stdenv.hostPlatform.system;
  rustPkgs = import inputs.nixpkgs {
    inherit system;
    overlays = [(import inputs.rust-overlay) armNoFpOverlay];
  };
  rustToolchain = rustPkgs.rust-arm-no-fp;
  xtasks = {
    check = "Run formatting, Clippy, workspace tests, and doc tests";
    check-full = "Run the full verification gate including ARM checks and package builds";
    pre-commit = "Run fast staged-diff formatting, Clippy, tests, and relevant safety audits";
    fmt = "Check Rust formatting across the workspace";
    clippy = "Run pedantic, target, ARM, and workspace Clippy checks";
    clippy-pedantic = "Run clippy::pedantic across core crates and examples";
    vescpkg-rs-sys-target-check = "Verify vescpkg-rs-sys zero normal deps and thumbv7em check";
    thumb-dispatch-smoke = "Lower thumbv7em bitcode and verify VescIf dispatch offsets";
    thumbv6m-check = "Check portable protocol/unit crates on thumbv6m-none-eabi and audit forbidden symbols";
    arm-gates = "Run ARM target checks, Thumb smoke, and representative package builds";
    safe-example-check = "Verify safe examples forbid/deny unsafe and avoid vescpkg-rs-sys";
    fob-elf-audit = "Run pure-Rust Float Out Boy ARM ELF section and builtin audit";
    test = "Run workspace nextest suite with test-support";
    doc-test = "Run workspace doc tests";
    doc-all = "Build workspace documentation with all features";
    package = "Run checks and build Float-Out-Boy .vescpkg";
    package-only = "Build and audit Float-Out-Boy .vescpkg without running checks";
    package-examples = "Build all representative example packages";
    fob-production-loc = "Count Float Out Boy production Rust LOC";
    clean = "Clean Cargo build artifacts";
  };
in {
  languages.rust.enable = false;

  packages = with pkgs; [
    armEmbedded
    cargo-binutils
    cargo-nextest
    coreutils
    gcc
    git
    libclang.lib
    pkg-config
  ] ++ [rustToolchain] ++ pkgs.lib.optionals pkgs.stdenv.hostPlatform.isLinux [pkgs.dbus.dev];

  env.CARGO_TARGET_DIR = "${config.devenv.root}/target/devenv-rust-1.101.0";
  env.LIBCLANG_PATH = "${pkgs.libclang.lib}/lib";
  env.RUSTC = "${rustToolchain}/bin/rustc";
  # The host Cargo config can point at a cross-worktree cache with incompatible rustc metadata.
  env.RUSTC_WRAPPER = "";

  profiles.dependency-checks.module.packages = with pkgs; [
    cargo-bloat
    cargo-deny
    cargo-machete
  ];

  tasks = pkgs.lib.mapAttrs' (name: description:
    pkgs.lib.nameValuePair "repo:${name}" {
      inherit description;
      cwd = config.devenv.root;
      exec = "exec cargo xtask ${name}";
    })
  xtasks;
}
