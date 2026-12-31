use super::{
    BuildOptions, PackageCompression, PackageMetadata, PayloadKind, TargetSelection, VESC_TARGET,
    VESCPKG_IN_BUILD_SCRIPT_ENV, build_package_bytes, cargo_build_command,
    cargo_build_command_with_target_dir, cargo_message_artifacts, command_failure_message,
    fixture_metadata, package_slug, package_watch_roots, select_package, select_payload,
    stage_generated_assets, stamped_artifact_paths, sync_staged_directory,
    validate_descriptor_fullscreen, validate_target, write_build_stamp,
};
use crate::package::Package;
use crate::package_wire::parse_vescpkg;
use serde_json::json;
use std::collections::BTreeSet;
use std::fs;
use std::path::Path;

fn cargo_message(mut message: serde_json::Value) -> cargo_metadata::Message {
    if message["reason"] == "compiler-artifact" {
        message["target"]["src_path"] = json!("/tmp/src/main.rs");
        message["profile"] = json!({"opt_level":"s","debug_assertions":false,"overflow_checks":false,"test":false,"debuginfo":0});
        message["features"] = json!([]);
        message["fresh"] = json!(false);
        message
            .as_object_mut()
            .unwrap()
            .entry("filenames")
            .or_insert(json!([]));
    } else {
        for field in ["linked_libs", "linked_paths", "cfgs", "env"] {
            message[field] = json!([]);
        }
    }
    serde_json::from_value(message).expect("Cargo message fixture")
}

#[test]
fn package_slug_matches_existing_artifact_names() {
    assert_eq!(package_slug("A minimal package"), "A-minimal-package");
}

#[test]
fn rejects_non_vesc_build_targets() {
    let error = validate_target("aarch64-apple-darwin").expect_err("host target");

    assert_eq!(
        error.to_string(),
        "unsupported VESC package target `aarch64-apple-darwin`"
    );
}

#[test]
fn accepts_the_vesc_build_target() {
    assert!(validate_target("thumbv7em-none-eabihf").is_ok());
}

#[test]
fn package_watch_roots_include_workspace_metadata_and_selected_local_crate() {
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let root = manifest_dir.join("../..");
    let expected_workspace = root.canonicalize().expect("workspace root");
    let expected_package = manifest_dir.canonicalize().expect("package root");
    let options = BuildOptions {
        package: Some("cargo-vescpkg".to_owned()),
        manifest_path: None,
        target: VESC_TARGET.to_owned(),
        profile: "release".to_owned(),
        features: None,
        compression: PackageCompression::Fast,
        target_selection: TargetSelection::Bin("cargo-vescpkg".to_owned()),
    };

    let roots = package_watch_roots(&root, &options).expect("Cargo watch roots");

    assert!(roots.contains(&expected_workspace.join("Cargo.toml")));
    assert!(roots.contains(&expected_package.join("src")));
    assert!(roots.contains(&expected_package.join("Cargo.toml")));
}

#[test]
fn watch_refreshes_local_dependencies_without_watching_dev_only_packages() {
    let temp = tempfile::tempdir().unwrap();
    let root = temp.path().canonicalize().unwrap();
    for name in ["app", "test-only", "helper"] {
        let dir = root.join(name);
        fs::create_dir_all(dir.join("src")).unwrap();
        fs::write(dir.join("src/lib.rs"), "").unwrap();
        fs::write(
            dir.join("Cargo.toml"),
            format!("[package]\nname = \"{name}\"\nversion = \"0.1.0\"\nedition = \"2024\"\n"),
        )
        .unwrap();
    }
    let app = root.join("app");
    let manifest = app.join("Cargo.toml");
    let contents = format!(
        "{}\n[lib]\ncrate-type = [\"staticlib\"]\n[package.metadata.vescpkg]\n[dev-dependencies]\ntest-only = {{path = \"../test-only\"}}\n",
        fs::read_to_string(&manifest).unwrap()
    );
    fs::write(&manifest, &contents).unwrap();
    let options = BuildOptions {
        package: None,
        manifest_path: None,
        target: VESC_TARGET.into(),
        profile: "release".into(),
        features: None,
        compression: PackageCompression::Fast,
        target_selection: TargetSelection::Lib,
    };
    let initial = package_watch_roots(&app, &options).unwrap();
    assert!(initial.contains(&app.join("package")));
    assert!(
        !initial
            .iter()
            .any(|p| p.starts_with(root.join("test-only")))
    );
    fs::write(
        &manifest,
        format!("{contents}\n[build-dependencies]\nhelper = {{path = \"../helper\"}}\n"),
    )
    .unwrap();
    let updated = package_watch_roots(&app, &options).unwrap();
    assert!(updated.contains(&root.join("helper/src")));
    assert!(
        !updated
            .iter()
            .any(|p| p.starts_with(root.join("test-only")))
    );
}

#[test]
fn preserves_rendered_cargo_diagnostics() {
    let stdout =
        br#"{"reason":"compiler-message","message":{"rendered":"error[E0308]: mismatched types\n"}}
{"reason":"build-finished","success":false}
"#;

    assert_eq!(
        command_failure_message(stdout, b"error: could not compile `broken`"),
        "error[E0308]: mismatched types\n"
    );
}

#[test]
fn stages_generated_qml_and_lisp_imports() {
    let temp = tempfile::tempdir().expect("tempdir");
    let generated = temp.path().join("generated");
    let output = temp.path().join("output");
    std::fs::create_dir_all(&generated).expect("generated directory");
    std::fs::create_dir_all(&output).expect("output directory");
    std::fs::write(generated.join("ui.qml"), "Item {}\n").expect("QML");
    std::fs::write(generated.join("bms.lisp"), "(define bms true)\n").expect("BMS Lisp");

    stage_generated_assets(&generated, &output).expect("stage assets");

    assert_eq!(
        std::fs::read_to_string(output.join("ui.qml")).expect("staged QML"),
        "Item {}\n"
    );
    assert_eq!(
        std::fs::read_to_string(output.join("bms.lisp")).expect("staged BMS Lisp"),
        "(define bms true)\n"
    );
}

#[test]
fn stages_nested_generated_assets() {
    let temp = tempfile::tempdir().expect("tempdir");
    let generated = temp.path().join("generated");
    let output = temp.path().join("output");
    std::fs::create_dir_all(generated.join("lib/config")).expect("generated directory");
    std::fs::create_dir_all(&output).expect("output directory");
    std::fs::write(generated.join("lib/config/defaults.lisp"), "(define x 1)\n")
        .expect("nested Lisp");

    stage_generated_assets(&generated, &output).expect("stage assets");

    assert_eq!(
        std::fs::read_to_string(output.join("lib/config/defaults.lisp"))
            .expect("staged nested Lisp"),
        "(define x 1)\n"
    );
}

#[test]
fn generated_assets_cannot_replace_the_native_payload() {
    let temp = tempfile::tempdir().expect("tempdir");
    let generated = temp.path().join("generated");
    let output = temp.path().join("output");
    std::fs::create_dir_all(generated.join("src")).expect("generated directory");
    std::fs::create_dir_all(output.join("src")).expect("output directory");
    std::fs::write(generated.join("src/package_lib.bin"), b"asset").expect("asset payload");
    std::fs::write(output.join("src/package_lib.bin"), b"native").expect("native payload");

    let error = stage_generated_assets(&generated, &output).expect_err("reserved payload");

    assert!(error.to_string().contains("src/package_lib.bin"));
    assert_eq!(
        std::fs::read(output.join("src/package_lib.bin")).expect("native payload"),
        b"native"
    );
}

#[test]
fn selects_any_single_binary_package_from_cargo_metadata() {
    let metadata = json!({
        "packages": [{
            "name": "minimal-package",
            "id": "path+file:///tmp/minimal-package#0.1.0",
            "version": "0.1.0",
            "targets": [{"name": "minimal-package", "kind": ["bin"]}],
            "metadata": {"vescpkg": {"name": "Minimal package"}}
        }]
    });

    let package = select_package(&metadata, "minimal-package").expect("package metadata");

    assert_eq!(package.name, "minimal-package");
    assert_eq!(package.target_name, "minimal-package");
    assert_eq!(package.display_name, "Minimal package");
    assert_eq!(package.payload_kind, PayloadKind::Binary);
    assert!(package.audit_builtins);
    assert!(!package.deny_panic);
    assert!(package.deny_double_soft_float);
    assert!(!package.deny_alloc);
}

#[test]
fn parses_explicit_audit_builtins_opt_out_and_deny_panic_metadata() {
    let metadata = json!({
        "packages": [{
            "name": "minimal-package",
            "id": "path+file:///tmp/minimal-package#0.1.0",
            "version": "0.1.0",
            "targets": [{"name": "minimal-package", "kind": ["bin"]}],
            "metadata": {"vescpkg": {"audit-builtins": false, "deny-panic": true}}
        }]
    });

    let package = select_package(&metadata, "minimal-package").expect("package metadata");
    assert!(!package.audit_builtins);
    assert!(package.deny_panic);
    assert!(package.deny_double_soft_float);
    assert!(!package.deny_alloc);
}

#[test]
fn parses_deny_double_soft_float_and_deny_alloc_metadata() {
    let default_metadata = json!({
        "packages": [{
            "name": "minimal-package",
            "id": "path+file:///tmp/minimal-package#0.1.0",
            "version": "0.1.0",
            "targets": [{"name": "minimal-package", "kind": ["bin"]}],
            "metadata": {"vescpkg": {}}
        }]
    });
    let defaults = select_package(&default_metadata, "minimal-package").expect("default metadata");
    assert!(defaults.deny_double_soft_float);
    assert!(!defaults.deny_alloc);

    let explicit_metadata = json!({
        "packages": [{
            "name": "minimal-package",
            "id": "path+file:///tmp/minimal-package#0.1.0",
            "version": "0.1.0",
            "targets": [{"name": "minimal-package", "kind": ["bin"]}],
            "metadata": {"vescpkg": {"deny-double-soft-float": false, "deny-alloc": true}}
        }]
    });
    let explicit =
        select_package(&explicit_metadata, "minimal-package").expect("explicit metadata");
    assert!(!explicit.deny_double_soft_float);
    assert!(explicit.deny_alloc);

    for (key, value) in [
        ("deny-double-soft-float", json!("false")),
        ("deny-alloc", json!(1)),
    ] {
        let invalid = json!({
            "packages": [{
                "name": "minimal-package",
                "id": "path+file:///tmp/minimal-package#0.1.0",
                "version": "0.1.0",
                "targets": [{"name": "minimal-package", "kind": ["bin"]}],
                "metadata": {"vescpkg": {key: value}}
            }]
        });
        let error = select_package(&invalid, "minimal-package")
            .expect_err("wrong-typed gate metadata must fail");
        assert!(error.to_string().contains("must be a boolean"), "{error}");
    }
}

#[test]
fn package_audit_policy_is_shared_between_build_and_cli_overrides() {
    let package = PackageMetadata {
        id: "fixture".to_owned(),
        name: "fixture".to_owned(),
        manifest_path: Default::default(),
        multiple_payloads: false,
        target_name: "fixture".to_owned(),
        target_src_path: Default::default(),
        version: "0.1.0".to_owned(),
        display_name: "Fixture".to_owned(),
        payload_kind: PayloadKind::Binary,
        qml_fullscreen: false,
        audit_builtins: true,
        deny_panic: false,
        deny_double_soft_float: true,
        deny_alloc: true,
        allow_alloc_feature: None,
        resolved_features: BTreeSet::new(),
        capabilities: Vec::new(),
        declared_capabilities: BTreeSet::new(),
    };

    assert_eq!(
        package.audit_options(None, false),
        crate::elf_audit::AuditOptions {
            audit_builtins: true,
            strict_writable_and_got: true,
            deny_panic: false,
            deny_double_soft_float: true,
            deny_alloc: true,
        }
    );
    assert_eq!(
        package.audit_options(Some(false), true),
        crate::elf_audit::AuditOptions {
            audit_builtins: false,
            strict_writable_and_got: true,
            deny_panic: true,
            deny_double_soft_float: true,
            deny_alloc: true,
        }
    );
    assert!(package.audit_options(None, false).deny_alloc);

    let mut opted_in = package;
    opted_in.allow_alloc_feature = Some("alloc".to_owned());
    opted_in.resolved_features.insert("alloc".to_owned());
    assert!(!opted_in.audit_options(None, false).deny_alloc);
}

#[test]
fn alloc_audit_opt_in_uses_cargo_resolved_package_features() {
    let temp = tempfile::tempdir().unwrap();
    fs::create_dir_all(temp.path().join("src")).unwrap();
    fs::write(temp.path().join("src/main.rs"), "fn main() {}\n").unwrap();
    fs::write(
        temp.path().join("Cargo.toml"),
        "[package]\nname = \"audit-fixture\"\nversion = \"0.1.0\"\nedition = \"2024\"\n\n[package.metadata.vescpkg]\ndeny-alloc = true\nallow-alloc-feature = \"alloc\"\n\n[features]\ndefault = [\"wrapped-alloc\"]\nwrapped-alloc = [\"alloc\"]\nalloc = []\n",
    )
    .unwrap();

    let default_metadata = super::run_cargo_metadata(temp.path(), None, false, None).unwrap();
    let defaults = select_payload(
        temp.path(),
        &default_metadata,
        Some("audit-fixture"),
        None,
        &TargetSelection::Auto,
    )
    .unwrap();
    assert!(defaults.resolved_features.contains("alloc"));
    assert!(!defaults.audit_options(None, false).deny_alloc);

    let forwarded_metadata =
        super::run_cargo_metadata(temp.path(), None, false, Some("audit-fixture/alloc")).unwrap();
    let forwarded = select_payload(
        temp.path(),
        &forwarded_metadata,
        Some("audit-fixture"),
        None,
        &TargetSelection::Auto,
    )
    .unwrap();
    assert!(forwarded.resolved_features.contains("alloc"));
    assert!(!forwarded.audit_options(None, false).deny_alloc);

    let no_opt_in_manifest = fs::read_to_string(temp.path().join("Cargo.toml"))
        .unwrap()
        .replace("allow-alloc-feature = \"alloc\"\n", "");
    fs::write(temp.path().join("Cargo.toml"), no_opt_in_manifest).unwrap();
    let explicit_deny_metadata =
        super::run_cargo_metadata(temp.path(), None, false, Some("alloc")).unwrap();
    let explicit_deny = select_payload(
        temp.path(),
        &explicit_deny_metadata,
        Some("audit-fixture"),
        None,
        &TargetSelection::Auto,
    )
    .unwrap();
    assert!(explicit_deny.resolved_features.contains("alloc"));
    assert!(explicit_deny.audit_options(None, false).deny_alloc);

    let unrelated = temp.path().join("unrelated");
    fs::create_dir_all(unrelated.join("src")).unwrap();
    fs::write(unrelated.join("src/main.rs"), "fn main() {}\n").unwrap();
    fs::write(
        unrelated.join("Cargo.toml"),
        "[package]\nname = \"unrelated\"\nversion = \"0.1.0\"\nedition = \"2024\"\n\n[package.metadata.vescpkg]\ndeny-alloc = true\n\n[features]\nalloc = []\n",
    )
    .unwrap();
    fs::write(
        temp.path().join("Cargo.toml"),
        format!(
            "{}\n[workspace]\nmembers = [\"unrelated\"]\n",
            fs::read_to_string(temp.path().join("Cargo.toml")).unwrap()
        ),
    )
    .unwrap();
    let unrelated_metadata =
        super::run_cargo_metadata(temp.path(), None, false, Some("unrelated/alloc")).unwrap();
    let unrelated_package = select_payload(
        temp.path(),
        &unrelated_metadata,
        Some("unrelated"),
        None,
        &TargetSelection::Auto,
    )
    .unwrap();
    assert!(unrelated_package.resolved_features.contains("alloc"));
    assert!(unrelated_package.audit_options(None, false).deny_alloc);
}

#[test]
fn selects_a_staticlib_package_from_cargo_metadata() {
    let metadata = json!({
        "packages": [{
            "name": "static-package",
            "id": "path+file:///tmp/static-package#0.1.0",
            "version": "0.1.0",
            "targets": [{
                "name": "static_package",
                "kind": ["lib"],
                "crate_types": ["staticlib"]
            }],
            "metadata": {"vescpkg": {
                "name": "Static package",
                "version": "1.2.1",
                "qml-fullscreen": true
            }}
        }]
    });

    let package = select_package(&metadata, "static-package").expect("package metadata");

    assert_eq!(package.payload_kind, PayloadKind::Staticlib);
    assert_eq!(package.version, "1.2.1");
    assert!(package.qml_fullscreen);
}

#[test]
fn builds_and_decodes_a_fullscreen_qml_package() {
    let temp = tempfile::tempdir().expect("tempdir");
    std::fs::write(temp.path().join("ui.qml"), "import QtQuick 2.15\nItem {}\n")
        .expect("QML fixture");
    std::fs::write(
        temp.path().join("pkgdesc.qml"),
        "Item {\n\
                 property string pkgDescriptionMd: \"README.md\"\n\
                 property string pkgLisp: \"code.lisp\"\n\
                 property string pkgQml: \"ui.qml\"\n\
                 property bool pkgQmlIsFullscreen: true\n\
                 property string pkgOutput: \"Fullscreen-fixture-0.1.0.vescpkg\"\n\
             }\n",
    )
    .expect("descriptor fixture");
    std::fs::write(temp.path().join("README.md"), "fixture\n").expect("README fixture");
    std::fs::write(temp.path().join("code.lisp"), "(print \"fixture\")\n").expect("Lisp fixture");
    std::fs::create_dir(temp.path().join("src")).expect("payload directory");
    std::fs::write(temp.path().join("src/package_lib.bin"), b"native").expect("payload fixture");
    let package = PackageMetadata {
        id: "fixture".to_owned(),
        name: "fixture".to_owned(),
        manifest_path: Default::default(),
        multiple_payloads: false,
        target_name: "fixture".to_owned(),
        target_src_path: Default::default(),
        version: "0.1.0".to_owned(),
        display_name: "Fullscreen fixture".to_owned(),
        payload_kind: PayloadKind::Binary,
        qml_fullscreen: true,
        audit_builtins: false,
        deny_panic: false,
        deny_double_soft_float: true,
        deny_alloc: false,
        allow_alloc_feature: None,
        resolved_features: BTreeSet::new(),
        capabilities: Vec::new(),
        declared_capabilities: BTreeSet::new(),
    };

    let bytes = build_package_bytes(
        &package,
        "Fullscreen-fixture-0.1.0",
        temp.path(),
        PackageCompression::Fast,
    )
    .expect("build package");
    let decoded = Package::from_bytes(&bytes).expect("decode package");

    assert!(decoded.qml_app_ui.expect("QML app UI").mode.is_fullscreen());
}

fn icon_fixture() -> (tempfile::TempDir, PackageMetadata) {
    let temp = tempfile::tempdir().expect("tempdir");
    for (name, contents) in [
        ("dark.svg", "<svg>dark</svg>"),
        ("light.svg", "<svg>light</svg>"),
        ("README.md", "# Test Package\n"),
        (
            "code.lisp",
            "(import \"src/package_lib.bin\" 'package-lib)\n",
        ),
        ("ui.qml", "import QtQuick 2.15\nItem {}\n"),
        (
            "pkgdesc.qml",
            "import QtQuick 2.15\n\
                 Item {\n\
                     property string pkgName: \"Fixture Pkg\"\n\
                     property string pkgDescriptionMd: \"README.md\"\n\
                     property string pkgLisp: \"code.lisp\"\n\
                     property string pkgQml: \"ui.qml\"\n\
                     property bool pkgQmlIsFullscreen: false\n\
                     property string icon: \"dark.svg\"\n\
                     property string iconLight: \"light.svg\"\n\
                     property string pkgOutput: \"Fixture-Pkg-0.1.0.vescpkg\"\n\
                     function isCompatible(fwRxParams) { return true; }\n\
                 }\n",
        ),
    ] {
        std::fs::write(temp.path().join(name), contents).expect("package fixture");
    }
    std::fs::create_dir(temp.path().join("src")).expect("payload directory");
    std::fs::write(temp.path().join("src/package_lib.bin"), b"native").expect("payload fixture");
    let package = PackageMetadata {
        id: "fixture-pkg".to_owned(),
        name: "vesc-example-fixture-pkg".to_owned(),
        manifest_path: Default::default(),
        multiple_payloads: false,
        target_name: "vesc-example-fixture-pkg".to_owned(),
        target_src_path: Default::default(),
        version: "0.1.0".to_owned(),
        display_name: "Fixture Pkg".to_owned(),
        payload_kind: PayloadKind::Binary,
        qml_fullscreen: false,
        audit_builtins: false,
        deny_panic: false,
        deny_double_soft_float: true,
        deny_alloc: false,
        allow_alloc_feature: None,
        resolved_features: BTreeSet::new(),
        capabilities: Vec::new(),
        declared_capabilities: BTreeSet::new(),
    };

    (temp, package)
}

#[test]
fn rejects_icons_that_would_be_overwritten_by_cargo_outputs() {
    for output in ["Fixture-Pkg-0.1.0.vescpkg", super::BUILD_STAMP_FILENAME] {
        let (temp, package) = icon_fixture();
        let descriptor = temp.path().join("pkgdesc.qml");
        let source = fs::read_to_string(&descriptor)
            .unwrap()
            .replace("dark.svg", output);
        fs::write(descriptor, source).unwrap();
        let icon = temp.path().join(output);
        fs::rename(temp.path().join("dark.svg"), &icon).unwrap();

        let error = build_package_bytes(
            &package,
            "Fixture-Pkg-0.1.0",
            temp.path(),
            PackageCompression::Fast,
        )
        .expect_err("reserved output used as icon");
        assert!(error.to_string().contains(output), "{error}");
        assert_eq!(fs::read_to_string(icon).unwrap(), "<svg>dark</svg>");
    }
}

#[test]
fn archive_embeds_a_descriptor_matching_its_staged_files() {
    let (temp, package) = icon_fixture();
    let bytes = build_package_bytes(
        &package,
        "Fixture-Pkg-0.1.0",
        temp.path(),
        PackageCompression::Fast,
    )
    .expect("build package");
    let fields = parse_vescpkg(&bytes).expect("decode package");
    let field = |key: &str| {
        fields
            .iter()
            .find(|field| field.key == key)
            .unwrap_or_else(|| panic!("missing package field {key}"))
            .value
            .as_slice()
    };
    assert_eq!(field("icon"), b"<svg>dark</svg>");
    assert_eq!(field("iconLight"), b"<svg>light</svg>");
    let descriptor = std::str::from_utf8(field("pkgDescQml")).expect("UTF-8 descriptor");

    assert!(descriptor.contains("pkgDescriptionMd: \"README.md\""));
    assert!(descriptor.contains("pkgLisp: \"code.lisp\""));
    assert!(descriptor.contains("pkgQml: \"ui.qml\""));
    assert!(descriptor.contains("pkgOutput: \"Fixture-Pkg-0.1.0.vescpkg\""));
    assert!(descriptor.contains("function isCompatible"));
}

#[test]
fn rejects_conflicting_fullscreen_metadata_and_descriptor() {
    let error = validate_descriptor_fullscreen("property bool pkgQmlIsFullscreen: true\n", false)
        .expect_err("contradictory descriptor");

    assert!(error.to_string().contains("Cargo metadata"));
}

#[test]
fn rejects_descriptor_paths_that_do_not_match_the_staged_artifact() {
    let temp = tempfile::tempdir().expect("tempdir");
    std::fs::write(temp.path().join("code.lisp"), "(print \"fixture\")\n").expect("Lisp fixture");
    std::fs::write(
        temp.path().join("pkgdesc.qml"),
        "Item {\n\
                 property string pkgDescriptionMd: \"README.md\"\n\
                 property string pkgLisp: \"code.lisp\"\n\
                 property string pkgQml: \"\"\n\
                 property string pkgOutput: \"Fixture-0.1.0.vescpkg\"\n\
             }\n",
    )
    .expect("descriptor fixture");
    let package = PackageMetadata {
        id: "fixture".to_owned(),
        name: "fixture".to_owned(),
        manifest_path: Default::default(),
        multiple_payloads: false,
        target_name: "fixture".to_owned(),
        target_src_path: Default::default(),
        version: "0.1.0".to_owned(),
        display_name: "Fixture".to_owned(),
        payload_kind: PayloadKind::Binary,
        qml_fullscreen: false,
        audit_builtins: false,
        deny_panic: false,
        deny_double_soft_float: true,
        deny_alloc: false,
        allow_alloc_feature: None,
        resolved_features: BTreeSet::new(),
        capabilities: Vec::new(),
        declared_capabilities: BTreeSet::new(),
    };

    let error = build_package_bytes(
        &package,
        "Fixture-0.1.0",
        temp.path(),
        PackageCompression::Fast,
    )
    .expect_err("stale descriptor path");

    assert!(
        error
            .to_string()
            .contains("pkgDescriptionMd names absent staged file `README.md`")
    );
}

#[test]
fn staticlib_build_uses_cargo_rustc_without_overriding_configured_flags() {
    let package = PackageMetadata {
        id: "fixture".to_owned(),
        name: "fixture".to_owned(),
        manifest_path: Default::default(),
        multiple_payloads: false,
        target_name: "fixture".to_owned(),
        target_src_path: Default::default(),
        version: "0.1.0".to_owned(),
        display_name: "Fixture".to_owned(),
        payload_kind: PayloadKind::Staticlib,
        qml_fullscreen: false,
        audit_builtins: false,
        deny_panic: false,
        deny_double_soft_float: true,
        deny_alloc: false,
        allow_alloc_feature: None,
        resolved_features: BTreeSet::new(),
        capabilities: Vec::new(),
        declared_capabilities: BTreeSet::new(),
    };
    let options = BuildOptions {
        package: Some("fixture".to_owned()),
        manifest_path: None,
        target: VESC_TARGET.to_owned(),
        profile: "release".to_owned(),
        features: None,
        compression: PackageCompression::Fast,
        target_selection: TargetSelection::Auto,
    };

    let command =
        cargo_build_command(Path::new("/repo"), &options, &package).expect("Cargo command");
    let args = command
        .get_args()
        .map(|arg| arg.to_string_lossy().into_owned())
        .collect::<Vec<_>>();
    let env = command
        .get_envs()
        .map(|(name, value)| (name.to_owned(), value.map(ToOwned::to_owned)))
        .collect::<Vec<_>>();

    assert_eq!(args.first().map(String::as_str), Some("rustc"));
    assert!(args.iter().any(|arg| arg == "--lib"));
    assert!(args.ends_with(&[
        "--".to_owned(),
        "-C".to_owned(),
        "relocation-model=pic".to_owned(),
        "-C".to_owned(),
        "target-cpu=cortex-m4".to_owned(),
        "-C".to_owned(),
        "llvm-args=-enable-ipra".to_owned(),
        "-C".to_owned(),
        "llvm-args=-enable-gvn-hoist".to_owned(),
    ]));
    assert!(env.is_empty());
}

#[test]
fn binary_build_uses_pic_for_the_selected_cargo_target() {
    let package = PackageMetadata {
        id: "fixture".to_owned(),
        name: "fixture".to_owned(),
        manifest_path: Default::default(),
        multiple_payloads: false,
        target_name: "fixture-bin".to_owned(),
        target_src_path: Default::default(),
        version: "0.1.0".to_owned(),
        display_name: "Fixture".to_owned(),
        payload_kind: PayloadKind::Binary,
        qml_fullscreen: false,
        audit_builtins: false,
        deny_panic: false,
        deny_double_soft_float: true,
        deny_alloc: false,
        allow_alloc_feature: None,
        resolved_features: BTreeSet::new(),
        capabilities: Vec::new(),
        declared_capabilities: BTreeSet::new(),
    };
    let options = BuildOptions {
        package: Some("fixture".to_owned()),
        manifest_path: None,
        target: VESC_TARGET.to_owned(),
        profile: "release".to_owned(),
        features: None,
        compression: PackageCompression::Fast,
        target_selection: TargetSelection::Auto,
    };

    let command =
        cargo_build_command(Path::new("/repo"), &options, &package).expect("Cargo command");
    let args = command
        .get_args()
        .map(|arg| arg.to_string_lossy().into_owned())
        .collect::<Vec<_>>();

    assert_eq!(args.first().map(String::as_str), Some("rustc"));
    assert!(args.windows(2).any(|args| args == ["--bin", "fixture-bin"]));
    assert!(args.ends_with(&[
        "--".to_owned(),
        "-C".to_owned(),
        "relocation-model=pic".to_owned(),
        "-C".to_owned(),
        "target-cpu=cortex-m4".to_owned(),
        "-C".to_owned(),
        "llvm-args=-enable-ipra".to_owned(),
        "-C".to_owned(),
        "llvm-args=-enable-gvn-hoist".to_owned(),
    ]));
}

#[test]
fn rejects_a_version_that_is_not_one_path_component() {
    let metadata = json!({
        "packages": [{
            "name": "static-package",
            "id": "path+file:///tmp/static-package#0.1.0",
            "version": "0.1.0",
            "targets": [{
                "name": "static_package",
                "kind": ["lib"],
                "crate_types": ["staticlib"]
            }],
            "metadata": {"vescpkg": {"version": "../../outside"}}
        }]
    });

    let error = select_package(&metadata, "static-package").expect_err("unsafe version");

    assert!(error.to_string().contains("version"));
}

#[test]
fn selects_only_matching_build_artifacts() {
    let package = PackageMetadata {
        id: "path+file:///tmp/minimal-package#0.1.0".to_owned(),
        name: "minimal-package".to_owned(),
        manifest_path: Default::default(),
        multiple_payloads: false,
        target_name: "minimal-package".to_owned(),
        target_src_path: Default::default(),
        version: "0.1.0".to_owned(),
        display_name: "Minimal package".to_owned(),
        payload_kind: PayloadKind::Binary,
        qml_fullscreen: false,
        audit_builtins: false,
        deny_panic: false,
        deny_double_soft_float: true,
        deny_alloc: false,
        allow_alloc_feature: None,
        resolved_features: BTreeSet::new(),
        capabilities: Vec::new(),
        declared_capabilities: BTreeSet::new(),
    };
    let artifact = json!({
        "reason": "compiler-artifact",
        "package_id": "path+file:///tmp/minimal-package#0.1.0",
        "target": {"name": "minimal-package", "kind": ["bin"]},
        "executable": "/tmp/minimal-package"
    });
    let build_script = json!({
        "reason": "build-script-executed",
        "package_id": "path+file:///tmp/minimal-package#0.1.0",
        "out_dir": "/tmp/out"
    });
    let unrelated = json!({
        "reason": "compiler-artifact",
        "package_id": "path+file:///tmp/other#0.1.0",
        "target": {"name": "minimal-package", "kind": ["bin"]},
        "executable": "/tmp/other"
    });

    assert_eq!(
        cargo_message_artifacts(&cargo_message(artifact), &package),
        (Some("/tmp/minimal-package".into()), None)
    );
    assert_eq!(
        cargo_message_artifacts(&cargo_message(build_script), &package),
        (None, Some("/tmp/out".into()))
    );
    assert_eq!(
        cargo_message_artifacts(&cargo_message(unrelated), &package),
        (None, None)
    );
}

#[test]
fn selects_staticlib_archive_from_build_artifacts() {
    let package = PackageMetadata {
        id: "path+file:///tmp/static-package#0.1.0".to_owned(),
        name: "static-package".to_owned(),
        manifest_path: Default::default(),
        multiple_payloads: false,
        target_name: "static_package".to_owned(),
        target_src_path: Default::default(),
        version: "0.1.0".to_owned(),
        display_name: "Static package".to_owned(),
        payload_kind: PayloadKind::Staticlib,
        qml_fullscreen: false,
        audit_builtins: false,
        deny_panic: false,
        deny_double_soft_float: true,
        deny_alloc: false,
        allow_alloc_feature: None,
        resolved_features: BTreeSet::new(),
        capabilities: Vec::new(),
        declared_capabilities: BTreeSet::new(),
    };
    let artifact = json!({
        "reason": "compiler-artifact",
        "package_id": "path+file:///tmp/static-package#0.1.0",
        "target": {
            "name": "static_package",
            "kind": ["lib"],
            "crate_types": ["staticlib"]
        },
        "filenames": ["/tmp/libstatic_package.a"]
    });

    assert_eq!(
        cargo_message_artifacts(&cargo_message(artifact), &package),
        (Some("/tmp/libstatic_package.a".into()), None)
    );
}

#[test]
fn bundled_build_support_linker_script_matches_canonical_script() {
    let candidate =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../vescpkg-build-support/vescpkg-link.ld");
    assert!(
        candidate.is_file(),
        "canonical linker script must exist at {}",
        candidate.display()
    );
    assert_eq!(
        vescpkg_build_support::LINKER_SCRIPT,
        std::fs::read(&candidate).expect("read canonical linker script")
    );
}

#[test]
fn staged_artifacts_stamp_requires_matching_elf_and_options() {
    let dir = tempfile::tempdir().expect("temp dir");
    let output_dir = dir.path().join("pkg-0.1.0");
    fs::create_dir_all(&output_dir).expect("output dir");
    let elf_path = dir.path().join("pkg.elf");
    fs::write(&elf_path, b"elf-v1").expect("write elf");

    let options = BuildOptions {
        package: Some("pkg".to_owned()),
        manifest_path: None,
        target: "thumbv7em-none-eabihf".to_owned(),
        profile: "release".to_owned(),
        features: Some("beta, alpha".to_owned()),
        compression: PackageCompression::Fast,
        target_selection: TargetSelection::Auto,
    };
    let resolve =
        |target, opts: &BuildOptions| stamped_artifact_paths(&output_dir, "pkg", target, opts);
    assert!(resolve("pkg", &options).is_none());
    fs::create_dir_all(output_dir.join("src")).unwrap();
    fs::write(output_dir.join("src/package_lib.bin"), b"payload").unwrap();
    fs::write(output_dir.join("pkg-0.1.0.vescpkg"), b"archive").unwrap();
    write_build_stamp(&output_dir, "pkg-0.1.0", "pkg", "pkg", &options, &elf_path).unwrap();
    assert_eq!(resolve("pkg", &options).unwrap().0, elf_path);
    for (features, expected) in [("alpha beta", true), ("gamma", false)] {
        let changed = BuildOptions {
            features: Some(features.into()),
            ..options.clone()
        };
        assert_eq!(resolve("pkg", &changed).is_some(), expected);
    }
    assert!(resolve("other", &options).is_none());
    fs::write(&elf_path, b"elf-v2").unwrap();
    assert!(resolve("pkg", &options).is_none());
}

#[test]
fn nested_build_script_command_isolates_target_dir_and_rustflags() {
    let package = PackageMetadata {
        id: "fixture".to_owned(),
        name: "keel".to_owned(),
        manifest_path: Default::default(),
        multiple_payloads: false,
        target_name: "keel".to_owned(),
        target_src_path: Default::default(),
        version: "0.1.0".to_owned(),
        display_name: "Keel".to_owned(),
        payload_kind: PayloadKind::Binary,
        qml_fullscreen: false,
        audit_builtins: true,
        deny_panic: false,
        deny_double_soft_float: true,
        deny_alloc: false,
        allow_alloc_feature: None,
        resolved_features: BTreeSet::new(),
        capabilities: Vec::new(),
        declared_capabilities: BTreeSet::new(),
    };
    let options = BuildOptions {
        package: Some("keel".to_owned()),
        manifest_path: None,
        target: VESC_TARGET.to_owned(),
        profile: "release".to_owned(),
        features: None,
        compression: PackageCompression::Zopfli,
        target_selection: TargetSelection::Auto,
    };
    let nested = Path::new("/tmp/outer/vescpkg-target");
    let command =
        cargo_build_command_with_target_dir(Path::new("/repo"), &options, &package, Some(nested))
            .expect("nested command");
    let envs = command
        .get_envs()
        .map(|(k, v)| {
            (
                k.to_string_lossy().into_owned(),
                v.map(|val| val.to_string_lossy().into_owned()),
            )
        })
        .collect::<Vec<_>>();
    assert!(envs.contains(&(
        "CARGO_TARGET_DIR".to_owned(),
        Some(nested.display().to_string()),
    )));
    assert!(envs.contains(&(VESCPKG_IN_BUILD_SCRIPT_ENV.to_owned(), Some("1".to_owned()),)));
    assert!(envs.contains(&("CARGO_ENCODED_RUSTFLAGS".to_owned(), None)));
    assert!(envs.contains(&("RUSTFLAGS".to_owned(), None)));
    assert!(envs.contains(&("CARGO_MAKEFLAGS".to_owned(), None)));
}

#[test]
fn sync_staged_directory_preserves_unchanged_output_and_replaces_changed_output() {
    let root = tempfile::tempdir().expect("temp root");
    let output_dir = root.path().join("Keel-0.1.0");

    let stage1 = tempfile::tempdir_in(root.path()).expect("stage1");
    fs::write(stage1.path().join("Keel-0.1.0.vescpkg"), b"v1").expect("write v1");
    sync_staged_directory(stage1, &output_dir, root.path()).expect("initial sync");
    assert_eq!(
        fs::read(output_dir.join("Keel-0.1.0.vescpkg")).expect("read v1"),
        b"v1"
    );

    let mtime_v1 = fs::metadata(output_dir.join("Keel-0.1.0.vescpkg"))
        .expect("v1 metadata")
        .modified()
        .expect("v1 mtime");
    std::thread::sleep(std::time::Duration::from_millis(50));

    let stage2 = tempfile::tempdir_in(root.path()).expect("stage2");
    fs::write(stage2.path().join("Keel-0.1.0.vescpkg"), b"v1").expect("write identical v1");
    sync_staged_directory(stage2, &output_dir, root.path()).expect("idempotent sync");
    let mtime_same = fs::metadata(output_dir.join("Keel-0.1.0.vescpkg"))
        .expect("same metadata")
        .modified()
        .expect("same mtime");
    assert_eq!(mtime_v1, mtime_same);

    let stage3 = tempfile::tempdir_in(root.path()).expect("stage3");
    fs::write(stage3.path().join("Keel-0.1.0.vescpkg"), b"v2").expect("write v2");
    sync_staged_directory(stage3, &output_dir, root.path()).expect("update sync");
    assert_eq!(
        fs::read(output_dir.join("Keel-0.1.0.vescpkg")).expect("read v2"),
        b"v2"
    );
}

#[test]
fn parses_explicit_capabilities_deduplicates_and_infers_only_safe_tasks() {
    let metadata = json!({
        "packages": [{
            "name": "cap-demo",
            "id": "path+file:///tmp/cap-demo#0.1.0",
            "version": "0.1.0",
            "manifest_path": "/tmp/cap-demo/Cargo.toml",
            "targets": [{
                "name": "cap-demo",
                "kind": ["bin"],
                "src_path": "/tmp/cap-demo/entry.rs"
            }],
            "metadata": {"vescpkg": {"capabilities": ["sim", "debug", "sim", "emulate"]}}
        }]
    });

    let package = select_package(&metadata, "cap-demo").expect("capability metadata");
    assert_eq!(package.manifest_path, Path::new("/tmp/cap-demo/Cargo.toml"));
    assert_eq!(package.target_src_path, Path::new("/tmp/cap-demo/entry.rs"));
    assert_eq!(
        package.declared_capabilities,
        BTreeSet::from(["debug".into(), "emulate".into(), "sim".into()])
    );
    assert_eq!(
        package.capabilities,
        ["build", "test", "audit", "size", "inspect"]
    );
}

#[test]
fn cargo_test_false_excludes_a_binary_from_the_test_capability() {
    let metadata = json!({"packages":[{
        "name":"demo", "version":"0.1.0", "id":"demo",
        "metadata":{"vescpkg":{"capabilities":["test"]}},
        "targets":[{"name":"demo", "kind":["bin"], "test":false}]
    }]});
    let package = select_package(&metadata, "demo").unwrap();
    assert!(package.declared_capabilities.contains("test"));
    assert!(!package.capabilities.contains(&"test"));
}

#[test]
fn rejects_unknown_wrong_type_and_device_write_capabilities() {
    let make_metadata = |caps: serde_json::Value| {
        json!({
            "packages": [{
                "name": "cap-demo",
                "id": "path+file:///tmp/cap-demo#0.1.0",
                "version": "0.1.0",
                "targets": [{"name": "cap-demo", "kind": ["bin"]}],
                "metadata": {"vescpkg": {"capabilities": caps}}
            }]
        })
    };

    let unknown = select_package(&make_metadata(json!(["magic"])), "cap-demo")
        .expect_err("unknown capability");
    assert!(unknown.to_string().contains("magic"), "{unknown}");
    assert!(unknown.to_string().contains("sim"), "{unknown}");

    for write_cap in [
        "deploy", "install", "flash", "erase", "write", "upload", "run",
    ] {
        let error = select_package(&make_metadata(json!([write_cap])), "cap-demo")
            .expect_err("device write capability must be rejected");
        let text = error.to_string();
        assert!(text.contains(write_cap), "{text}");
        assert!(text.contains("explicit device commands"), "{text}");
    }

    for bad_type in [json!("sim"), json!([42]), json!({"sim": true})] {
        let error = select_package(&make_metadata(bad_type), "cap-demo")
            .expect_err("wrong type must be rejected");
        assert!(
            error
                .to_string()
                .contains("capabilities must be an array of strings"),
            "{error}"
        );
    }
}

#[test]
fn never_infers_sim_emulate_debug_or_device_writes_without_declaration() {
    let metadata = json!({
        "packages": [{
            "name": "plain-pkg",
            "id": "path+file:///tmp/plain-pkg#0.1.0",
            "version": "0.1.0",
            "targets": [{"name": "plain-pkg", "kind": ["bin"]}],
            "metadata": {"vescpkg": {}}
        }]
    });

    let package = select_package(&metadata, "plain-pkg").expect("plain package");
    assert!(package.declared_capabilities.is_empty());
    assert_eq!(
        package.capabilities,
        ["build", "test", "audit", "size", "inspect"]
    );
}

#[test]
fn multiple_targets_error_names_every_candidate_and_ignores_examples() {
    let metadata = json!({
        "packages": [{
            "name": "multi-target",
            "id": "path+file:///tmp/multi-target#0.1.0",
            "version": "0.1.0",
            "targets": [
                {"name": "alpha-bin", "kind": ["bin"], "src_path": "/tmp/multi-target/a.rs"},
                {"name": "beta-bin", "kind": ["bin"], "src_path": "/tmp/multi-target/b.rs"},
                {"name": "unrelated-example", "kind": ["example"], "crate_types": ["bin"], "src_path": "/tmp/multi-target/examples/demo.rs"}
            ],
            "metadata": {"vescpkg": {}}
        }]
    });

    let error = select_package(&metadata, "multi-target").expect_err("ambiguous targets");
    let text = error.to_string();
    assert!(text.contains("alpha-bin"), "{text}");
    assert!(text.contains("/tmp/multi-target/a.rs"), "{text}");
    assert!(text.contains("beta-bin"), "{text}");
    assert!(text.contains("/tmp/multi-target/b.rs"), "{text}");
    assert!(!text.contains("unrelated-example"), "{text}");

    let selected = select_payload(
        Path::new("/tmp"),
        &fixture_metadata(metadata.clone()),
        Some("multi-target"),
        None,
        &TargetSelection::Bin("beta-bin".to_owned()),
    )
    .expect("explicit bin selection");
    assert_eq!(selected.target_name, "beta-bin");
    assert_eq!(
        selected.target_src_path,
        Path::new("/tmp/multi-target/b.rs")
    );

    let missing = select_payload(
        Path::new("/tmp"),
        &fixture_metadata(metadata.clone()),
        Some("multi-target"),
        None,
        &TargetSelection::Bin("nope".to_owned()),
    )
    .expect_err("missing bin");
    assert!(missing.to_string().contains("alpha-bin"), "{missing}");
    assert!(missing.to_string().contains("beta-bin"), "{missing}");
}

#[test]
fn example_only_package_is_rejected_without_selecting_example() {
    let metadata = json!({
        "packages": [{
            "name": "example-only",
            "id": "path+file:///tmp/example-only#0.1.0",
            "version": "0.1.0",
            "targets": [
                {"name": "demo", "kind": ["example"], "crate_types": ["bin"], "src_path": "/tmp/example-only/examples/demo.rs"},
                {"name": "plugin", "kind": ["example"], "crate_types": ["cdylib"], "src_path": "/tmp/example-only/examples/plugin.rs"}
            ],
            "metadata": {"vescpkg": {}}
        }]
    });

    let error = select_package(&metadata, "example-only").expect_err("example must not be chosen");
    let text = error.to_string();
    assert!(
        text.contains("no binary, staticlib, or cdylib target"),
        "{text}"
    );
    assert!(!text.contains("demo"), "{text}");
}

#[test]
fn auto_selects_the_only_buildable_payload_alongside_a_cdylib() {
    let metadata = fixture_metadata(json!({
        "packages": [{
            "name": "mixed",
            "id": "path+file:///tmp/mixed#0.1.0",
            "targets": [
                {"name": "plugin", "kind": ["cdylib"], "crate_types": ["cdylib"]},
                {"name": "firmware", "kind": ["bin"]}
            ],
            "metadata": {"vescpkg": {}}
        }]
    }));
    let resolve = |selection| {
        select_payload(
            Path::new("/tmp"),
            &metadata,
            Some("mixed"),
            None,
            &selection,
        )
    };

    let package = resolve(TargetSelection::Auto).expect("host release selects the binary");
    assert_eq!(package.target_name, "firmware");
    assert_eq!(super::package_artifact_name(&package), "mixed-0.1.0");
    let bin = resolve(TargetSelection::Bin("firmware".into())).expect("explicit binary");
    assert_eq!(super::package_artifact_name(&bin), "mixed-0.1.0");
    let lib = resolve(TargetSelection::Lib).expect("explicit library discovery");
    assert_eq!(lib.payload_kind, PayloadKind::Cdylib);
    assert_eq!(lib.capabilities, ["test"]);
}

#[test]
fn cdylib_target_is_discovered_without_build_capabilities_and_rejected_for_packaging() {
    let metadata = json!({
        "packages": [{
            "name": "cdylib-pkg",
            "id": "path+file:///tmp/cdylib-pkg#0.1.0",
            "version": "0.1.0",
            "targets": [{
                "name": "cdylib_pkg",
                "kind": ["cdylib"],
                "crate_types": ["cdylib"],
                "src_path": "/tmp/cdylib-pkg/lib.rs"
            }],
            "metadata": {"vescpkg": {"capabilities": ["sim"]}}
        }]
    });

    let package = select_package(&metadata, "cdylib-pkg").expect("discover cdylib");
    assert_eq!(package.payload_kind, PayloadKind::Cdylib);
    assert_eq!(package.capabilities, ["test"]);
    let build_err = cargo_build_command(
        Path::new("/tmp/cdylib-pkg"),
        &BuildOptions {
            package: Some("cdylib-pkg".to_owned()),
            manifest_path: None,
            target: VESC_TARGET.to_owned(),
            profile: "release".to_owned(),
            features: None,
            compression: PackageCompression::Fast,
            target_selection: TargetSelection::Auto,
        },
        &package,
    )
    .expect_err("cdylib packaging must fail clearly");
    assert!(build_err.to_string().contains("cdylib"), "{build_err}");
}

#[test]
fn duplicate_package_names_error_names_every_candidate() {
    let metadata = json!({
        "packages": [
            {
                "name": "dup",
                "id": "path+file:///tmp/a#0.1.0",
                "version": "0.1.0",
                "manifest_path": "/tmp/a/Cargo.toml",
                "targets": [{"name": "dup", "kind": ["bin"]}],
                "metadata": {"vescpkg": {}}
            },
            {
                "name": "dup",
                "id": "path+file:///tmp/b#0.2.0",
                "version": "0.2.0",
                "manifest_path": "/tmp/b/Cargo.toml",
                "targets": [{"name": "dup", "kind": ["bin"]}],
                "metadata": {"vescpkg": {}}
            }
        ]
    });

    let error = select_package(&metadata, "dup").expect_err("duplicate package name");
    let text = error.to_string();
    assert!(text.contains("/tmp/a/Cargo.toml"), "{text}");
    assert!(text.contains("/tmp/b/Cargo.toml"), "{text}");
}
