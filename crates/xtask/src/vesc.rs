use std::path::Path;
use std::process::Command;
use std::{env, fs};

use super::{
    cargo_program, command_status, next_deploy_value, parse_member_manifest, value_after_equals,
};

const USAGE: &str = "\
Usage: cargo vesc <COMMAND> [ARGS...]
  build | size   -p <PKG> [ARGS...]   delegate to `cargo vescpkg`
  audit | check | inspect | doctor    delegate to `cargo vescpkg`
  resolve [-p <PKG>] [--json]         resolve package, target, and capabilities
  --local <NS> --help                 delegate local companion help only
  test           -p <PKG> [FILTER...] run `cargo test -p <PKG> [FILTER...]`

  cargo vesc build -p float-out-boy

Omit -p inside a package directory. Use `cargo vescpkg` or `cargo xtask` for device commands.";

#[derive(Debug, PartialEq, Eq)]
enum Action {
    Help,
    Vescpkg(Vec<String>),
    Test(String, Vec<String>),
}

fn has_help(args: &[String]) -> bool {
    args.iter()
        .take_while(|a| a.as_str() != "--")
        .any(|a| matches!(a.as_str(), "-h" | "--help"))
}

fn parse_pkg_args(args: &[String]) -> Result<(Vec<String>, Vec<String>, bool), String> {
    let (mut pkgs, mut rest, mut path_override) = (Vec::new(), Vec::new(), false);
    let mut it = args.iter();
    while let Some(arg) = it.next() {
        let s = arg.as_str();
        if s == "--" {
            rest.push(arg.clone());
            rest.extend(it.cloned());
            break;
        }
        match s {
            "-p" | "--package" => pkgs.push(next_deploy_value(&mut it, s)?),
            _ if s.starts_with("--package=") => pkgs.push(value_after_equals(s, "--package")?),
            _ if s.starts_with("-p=") => pkgs.push(value_after_equals(s, "-p")?),
            _ if s.starts_with("-p") && s.len() > 2 => pkgs.push(s[2..].to_owned()),
            "--manifest-path" | "--elf" | "--vescpkg" => {
                path_override = true;
                rest.extend([arg.clone(), next_deploy_value(&mut it, s)?]);
            }
            _ => {
                if ["--manifest-path=", "--elf=", "--vescpkg="]
                    .iter()
                    .any(|p| s.starts_with(p))
                {
                    path_override = true;
                }
                rest.push(arg.clone());
            }
        }
    }
    Ok((pkgs, rest, path_override))
}

fn infer_package_from_cwd(root: &Path, cwd: &Path) -> Option<String> {
    let root = fs::canonicalize(root).unwrap_or_else(|_| root.to_path_buf());
    let cwd = fs::canonicalize(cwd).unwrap_or_else(|_| cwd.to_path_buf());
    let mut dir = cwd.as_path();
    while dir.starts_with(&root) {
        let manifest = dir.join("Cargo.toml");
        if manifest.is_file() {
            let text = fs::read_to_string(manifest).ok()?;
            return parse_member_manifest(String::new(), &text).map(|m| m.name);
        }
        dir = dir.parent()?;
    }
    None
}

fn resolve_package_via_vescpkg(cwd: &Path) -> Result<String, String> {
    let output = Command::new(cargo_program())
        .current_dir(cwd)
        .args([
            "run",
            "--quiet",
            "--package",
            "cargo-vescpkg",
            "--",
            "resolve",
        ])
        .output()
        .map_err(|e| format!("failed to run `cargo vescpkg resolve`: {e}"))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        let detail = stderr.trim();
        return Err(if detail.is_empty() {
            "usage: cargo vesc test -p <PKG> [FILTER]".to_owned()
        } else {
            detail.to_owned()
        });
    }
    let stdout = String::from_utf8_lossy(&output.stdout);
    stdout
        .lines()
        .find_map(|line| line.strip_prefix("package: ").map(str::trim))
        .filter(|name| !name.is_empty())
        .map(ToOwned::to_owned)
        .ok_or_else(|| "cargo vescpkg resolve did not report a package name".to_owned())
}

fn resolve(
    all: &[String],
    infer: impl FnOnce() -> Result<String, String>,
) -> Result<Action, String> {
    let Some((cmd, args)) = all.split_first() else {
        return Ok(Action::Help);
    };
    match cmd.as_str() {
        "-h" | "--help" | "help" => Ok(Action::Help),
        "--local" => match args {
            [ns, flag] if !ns.starts_with('-') && matches!(flag.as_str(), "-h" | "--help") => {
                Ok(Action::Vescpkg(all.to_vec()))
            }
            _ => Err("usage: cargo vesc --local <namespace> --help (help only)".to_owned()),
        },
        "audit" | "check" | "inspect" | "doctor" | "build" | "size" | "resolve" => {
            Ok(Action::Vescpkg(all.to_vec()))
        }
        "test" => {
            if has_help(args) {
                return Ok(Action::Help);
            }
            let (pkgs, rest, path_override) = parse_pkg_args(args)?;
            let pkg = match pkgs.as_slice() {
                [p] => p.clone(),
                [] if !path_override => infer()?,
                _ => return Err("usage: cargo vesc test -p <PKG> [FILTER]".to_owned()),
            };
            Ok(Action::Test(pkg, rest))
        }
        other => Err(format!(
            "unknown `cargo vesc` command `{other}` (run `--help`; use `cargo vescpkg` or `cargo xtask` for device commands)"
        )),
    }
}

pub(crate) fn run(root: &Path, args: &[String]) -> Result<(), String> {
    let cwd = env::current_dir().map_err(|e| format!("failed to resolve cwd: {e}"))?;
    match resolve(args, || {
        infer_package_from_cwd(root, &cwd).map_or_else(|| resolve_package_via_vescpkg(&cwd), Ok)
    })? {
        Action::Help => {
            println!("{USAGE}");
            Ok(())
        }
        Action::Vescpkg(fwd) => command_status(
            Command::new(cargo_program())
                .current_dir(cwd)
                .args(["run", "--quiet", "--package", "cargo-vescpkg", "--"])
                .args(fwd),
        ),
        Action::Test(pkg, fwd) => command_status(
            Command::new(cargo_program())
                .current_dir(cwd)
                .args(["test", "-p", &pkg])
                .args(fwd),
        ),
    }
}

#[cfg(test)]
mod tests {
    use super::{Action, infer_package_from_cwd, resolve};
    use crate::TempDir;
    use std::fs;

    fn r(args: &[&str], pkg: Option<&str>) -> Result<Action, String> {
        let owned: Vec<String> = args.iter().map(|s| (*s).to_owned()).collect();
        resolve(&owned, || {
            pkg.map(str::to_owned)
                .ok_or_else(|| "usage: cargo vesc test -p <PKG> [FILTER]".to_owned())
        })
    }
    fn v(items: &[&str]) -> Vec<String> {
        items.iter().map(|s| (*s).to_owned()).collect()
    }

    #[test]
    fn delegation_help_and_local_guard() {
        assert_eq!(r(&[], None), Ok(Action::Help));
        assert_eq!(r(&["--help"], None), Ok(Action::Help));
        for a in [
            vec!["build", "-p", "keel"],
            vec!["build", "-p", "float-out-boy", "--release"],
            vec!["size", "-p", "keel"],
            vec!["audit", "-p", "keel"],
            vec!["check"],
            vec!["inspect", "a.vescpkg"],
            vec!["doctor", "--json"],
            vec!["resolve", "--json"],
            vec!["resolve", "-p", "keel", "--bin", "keel", "--json"],
            vec!["--local", "keel", "--help"],
        ] {
            assert_eq!(r(&a, None), Ok(Action::Vescpkg(v(&a))));
        }
        for bad in [
            vec!["--local", "keel"],
            vec!["--local", "keel", "deploy"],
            vec!["--local", "keel", "deploy", "--help"],
            vec!["--local", "--help", "--help"],
        ] {
            assert!(r(&bad, None).is_err(), "{bad:?}");
        }
    }

    #[test]
    fn short_package_flag_accepts_cargo_spellings() {
        for args in [
            &["test", "-p", "keel-core"][..],
            &["test", "-pkeel-core"],
            &["test", "-p=keel-core"],
        ] {
            assert_eq!(r(args, None), Ok(Action::Test("keel-core".into(), vec![])));
        }
        assert!(r(&["test", "-p="], None).is_err());
    }

    #[test]
    fn build_and_size_forward_package_and_deployment_arguments() {
        for args in [
            &[
                "build",
                "-p=keel",
                "--elf",
                "target/keel.elf",
                "--vescpkg=out/keel.vescpkg",
            ][..],
            &[
                "size",
                "-pfloat-out-boy",
                "--manifest-path",
                "crates/keel/Cargo.toml",
            ],
            &["build", "-p", "keel", "--", "--device", "local"],
        ] {
            assert_eq!(r(args, None), Ok(Action::Vescpkg(v(args))));
        }
        assert_eq!(
            r(&["build", "--help"], None),
            Ok(Action::Vescpkg(v(&["build", "--help"])))
        );
        assert_eq!(
            r(&["size", "--help"], None),
            Ok(Action::Vescpkg(v(&["size", "--help"])))
        );
    }

    #[test]
    fn test_package_selection_and_invalid_commands() {
        let test = Ok(Action::Test("keel-core".into(), v(&["parse_"])));
        assert_eq!(r(&["test", "-p", "keel-core", "parse_"], None), test);
        let inferred = Ok(Action::Test("keel-core".into(), v(&["smoke"])));
        assert_eq!(r(&["test", "smoke"], Some("keel-core")), inferred);
        for bad in [
            vec!["test", "--manifest-path", "Cargo.toml"],
            vec!["deploy", "-p", "float-out-boy"],
            vec!["bogus"],
        ] {
            assert!(r(&bad, Some("keel")).is_err(), "{bad:?}");
        }
        let tmp = TempDir::new("vesc-infer").expect("tempdir");
        let cli_src = tmp.path().join("crates/keel/cli/src");
        fs::create_dir_all(&cli_src).expect("dirs");
        for (path, body) in [
            ("Cargo.toml", "[workspace]\n"),
            ("crates/keel/Cargo.toml", "[package]\nname = \"keel\"\n"),
            (
                "crates/keel/cli/Cargo.toml",
                "[package]\nname = \"vescpkg-keel\"\n",
            ),
        ] {
            fs::write(tmp.path().join(path), body).expect("manifest");
        }
        assert_eq!(infer_package_from_cwd(tmp.path(), tmp.path()), None);
        let found = infer_package_from_cwd(tmp.path(), &cli_src);
        assert_eq!(found, Some("vescpkg-keel".into()));
    }
}
