use std::path::Path;
use std::process::Command;
use std::{env, fs};

use super::{
    Task, cargo_program, command_status, execute_task, next_deploy_value, parse_lcm_build,
    parse_member_manifest, value_after_equals,
};

const USAGE: &str = "\
Usage: cargo vesc <COMMAND> [ARGS...]
  build | size   -p <PKG> [ARGS...]   vescpkg, or lcm-build / lcm-size for lcm-fw
  audit | check | inspect | doctor    delegate to `cargo vescpkg`
  --local <NS> --help                 delegate local companion help only
  sim | emulate  -p lcm-fw [ARGS...]  LCM simulator or Unicorn firmware tests
  test           -p <PKG> [FILTER...] run `cargo test -p <PKG> [FILTER...]`

  cargo vesc build -p float-out-boy
  cargo vesc build -p lcm-fw --board adv2
  cargo vesc sim -p lcm-fw --demo

Omit -p inside a package directory. Use `cargo vescpkg` or `cargo xtask` for device commands.";

#[derive(Debug, PartialEq, Eq)]
enum Action {
    Help,
    Task(Task),
    Vescpkg(Vec<String>),
    LcmEmulate,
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

fn resolve(all: &[String], infer: impl FnOnce() -> Option<String>) -> Result<Action, String> {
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
        "audit" | "check" | "inspect" | "doctor" => Ok(Action::Vescpkg(all.to_vec())),
        "build" | "size" => {
            let (pkgs, rest, path_override) = parse_pkg_args(args)?;
            let is_lcm = match pkgs.as_slice() {
                [] => !path_override && infer().as_deref() == Some("lcm-fw"),
                [p] => p == "lcm-fw",
                _ if pkgs.iter().any(|p| p == "lcm-fw") => {
                    return Err(format!(
                        "cannot combine `lcm-fw` with other packages in `{cmd}`"
                    ));
                }
                _ => false,
            };
            if !is_lcm {
                Ok(Action::Vescpkg(all.to_vec()))
            } else if has_help(&rest) {
                Ok(Action::Help)
            } else if cmd == "build" {
                parse_lcm_build(&rest).map(|i| Action::Task(Task::LcmBuild(i)))
            } else if rest.is_empty() {
                Ok(Action::Task(Task::LcmSize))
            } else {
                Err(format!("unexpected args for `size -p lcm-fw`: {rest:?}"))
            }
        }
        "sim" | "emulate" => {
            if has_help(args) {
                return Ok(Action::Help);
            }
            let (pkgs, mut rest, path_override) = parse_pkg_args(args)?;
            let pkg = match pkgs.as_slice() {
                [] if !path_override => infer(),
                [p] => Some(p.clone()),
                [] => None,
                _ => return Err(format!("`cargo vesc {cmd}` accepts one `-p <PACKAGE>`")),
            };
            match pkg.as_deref() {
                Some("lcm-fw") if cmd == "sim" => {
                    if rest.first().map(String::as_str) == Some("--") {
                        rest.remove(0);
                    }
                    Ok(Action::Task(Task::LcmSim(rest)))
                }
                Some("lcm-fw") if rest.is_empty() => Ok(Action::LcmEmulate),
                Some("lcm-fw") => Err(format!("unexpected args for `emulate -p lcm-fw`: {rest:?}")),
                Some(p) => Err(format!(
                    "`{cmd}` only supports `lcm-fw`, not `{p}` (not implemented)"
                )),
                None => Err(format!(
                    "`{cmd}` requires `-p lcm-fw` or running in `crates/lcm-fw`"
                )),
            }
        }
        "test" => {
            if has_help(args) {
                return Ok(Action::Help);
            }
            let (pkgs, rest, path_override) = parse_pkg_args(args)?;
            let pkg = match pkgs.as_slice() {
                [p] => p.clone(),
                [] if !path_override => {
                    infer().ok_or("usage: cargo vesc test -p <PKG> [FILTER]")?
                }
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
    match resolve(args, || infer_package_from_cwd(root, &cwd))? {
        Action::Help => {
            println!("{USAGE}");
            Ok(())
        }
        Action::Task(task) => execute_task(task),
        Action::Vescpkg(fwd) => command_status(
            Command::new(cargo_program())
                .current_dir(cwd)
                .args(["run", "--quiet", "--package", "cargo-vescpkg", "--"])
                .args(fwd),
        ),
        Action::LcmEmulate => {
            command_status(Command::new(cargo_program()).current_dir(root).args([
                "test",
                "--locked",
                "-p",
                "lcm-fw",
                "--features",
                "emulator",
                "--test",
                "emulator",
            ]))
        }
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
    use crate::{LcmBoard, LcmBuildInvocation, Task, TempDir};
    use std::{fs, path::PathBuf};

    fn r(args: &[&str], pkg: Option<&str>) -> Result<Action, String> {
        let owned: Vec<String> = args.iter().map(|s| (*s).to_owned()).collect();
        resolve(&owned, || pkg.map(str::to_owned))
    }
    fn v(items: &[&str]) -> Vec<String> {
        items.iter().map(|s| (*s).to_owned()).collect()
    }

    #[test]
    fn delegation_help_and_local_guard() {
        assert_eq!(r(&[], Some("lcm-fw")), Ok(Action::Help));
        assert_eq!(r(&["--help"], None), Ok(Action::Help));
        for a in [
            vec!["build", "-p", "keel"],
            vec!["build", "-p", "float-out-boy", "--release"],
            vec!["size", "-p", "lcm-bridge"],
            vec!["audit", "-p", "keel"],
            vec!["check"],
            vec!["inspect", "a.vescpkg"],
            vec!["doctor", "--json"],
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
            &["test", "-p", "lcm-core"][..],
            &["test", "-plcm-core"],
            &["test", "-p=lcm-core"],
        ] {
            assert_eq!(r(args, None), Ok(Action::Test("lcm-core".into(), vec![])));
        }
        assert_eq!(
            r(&["build", "-p=lcm-fw"], None),
            r(&["build", "-p", "lcm-fw"], None)
        );
        assert!(r(&["test", "-p="], None).is_err());
    }

    #[test]
    fn lcm_overrides_conflicts_and_inference() {
        let adv2 = LcmBuildInvocation {
            board: LcmBoard::Adv2,
            bench_ota: true,
            out_dir: Some(PathBuf::from("out")),
        };
        let bld = &[
            "build",
            "-p",
            "lcm-fw",
            "--board",
            "adv2",
            "--bench-ota",
            "--out-dir",
            "out",
        ];
        assert_eq!(r(bld, None), Ok(Action::Task(Task::LcmBuild(adv2))));
        assert_eq!(r(&["build", "-plcm-fw", "--help"], None), Ok(Action::Help));
        let size = Ok(Action::Task(Task::LcmSize));
        assert_eq!(r(&["size"], Some("lcm-fw")), size);
        let demo = Ok(Action::Task(Task::LcmSim(v(&["--demo"]))));
        assert_eq!(r(&["sim", "--", "--demo"], Some("lcm-fw")), demo);
        assert_eq!(r(&["emulate"], Some("lcm-fw")), Ok(Action::LcmEmulate));
        for fwd in [
            vec!["build", "--manifest-path", "crates/keel/Cargo.toml"],
            vec!["size", "--elf=a.elf"],
            vec!["size", "--vescpkg", "a.vescpkg"],
        ] {
            assert_eq!(r(&fwd, Some("lcm-fw")), Ok(Action::Vescpkg(v(&fwd))));
        }
        let test = Ok(Action::Test("keel-core".into(), v(&["parse_"])));
        assert_eq!(r(&["test", "-p", "keel-core", "parse_"], None), test);
        let inferred = Ok(Action::Test("lcm-core".into(), v(&["smoke"])));
        assert_eq!(r(&["test", "smoke"], Some("lcm-core")), inferred);
        for bad in [
            vec!["build", "-p", "lcm-fw", "-p", "keel"],
            vec!["size", "-p", "lcm-fw", "-p", "keel"],
            vec!["sim", "-p", "lcm-fw", "-p", "keel"],
            vec!["emulate", "-p", "lcm-fw", "-p", "keel"],
            vec!["size", "-p", "lcm-fw", "--json"],
            vec!["emulate", "-p", "lcm-fw", "extra"],
            vec!["test", "--manifest-path", "Cargo.toml"],
            vec!["deploy", "-p", "float-out-boy"],
            vec!["bogus"],
        ] {
            assert!(r(&bad, Some("keel")).is_err(), "{bad:?}");
        }
        for (cmd, p) in [("sim", "keel"), ("emulate", "float-out-boy")] {
            assert!(r(&[cmd, "-p", p], None).unwrap_err().contains("lcm-fw"));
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
