use super::*;

fn package(target_name: &str, multiple_payloads: bool) -> PackageMetadata {
    PackageMetadata {
        id: "path+file:///fixture#sample@1.2.3".to_owned(),
        name: "sample".to_owned(),
        manifest_path: Default::default(),
        target_name: target_name.to_owned(),
        target_src_path: Default::default(),
        version: "1.2.3".to_owned(),
        display_name: "Sample App".to_owned(),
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
        multiple_payloads,
    }
}

fn options(profile: &str) -> BuildOptions {
    BuildOptions {
        package: Some("sample".to_owned()),
        manifest_path: None,
        target: VESC_TARGET.to_owned(),
        profile: profile.to_owned(),
        features: Some("alpha,beta".to_owned()),
        compression: PackageCompression::default(),
        target_selection: TargetSelection::Auto,
    }
}

#[test]
fn multi_payload_artifact_names_include_the_selected_target() {
    let first = package("drive", true);
    let second = package("configure", true);
    let single = package("drive", false);

    assert_eq!(package_artifact_name(&first), "Sample-App-1.2.3-bin-drive");
    assert_eq!(
        package_artifact_name(&second),
        "Sample-App-1.2.3-bin-configure"
    );
    assert_eq!(package_artifact_name(&single), "Sample-App-1.2.3");
}

#[test]
fn last_built_snapshot_resolves_nested_elf_and_rejects_stale_or_missing_outputs() {
    let temp = tempfile::tempdir().expect("create fixture directory");
    let output_dir = temp.path().join("Sample-App-1.2.3-bin-drive");
    let flat = output_dir.join("src/package_lib.bin");
    let archive = output_dir.join("Sample-App-1.2.3-bin-drive.vescpkg");
    let elf = temp
        .path()
        .join("nested-target/thumbv7em-none-eabihf/release/drive");
    fs::create_dir_all(flat.parent().expect("flat parent")).expect("create staged source dir");
    fs::create_dir_all(elf.parent().expect("ELF parent")).expect("create nested release dir");
    fs::write(&flat, b"flat ELF").expect("write flat ELF");
    fs::write(&archive, b"package archive").expect("write archive");
    fs::write(&elf, b"selected nested release ELF").expect("write nested ELF");
    let build_options = options("release");
    write_build_stamp(
        &output_dir,
        "Sample-App-1.2.3-bin-drive",
        "sample",
        "drive",
        &build_options,
        &elf,
    )
    .unwrap();

    let resolved = stamped_artifact_paths(&output_dir, "sample", "drive", &build_options)
        .expect("resolve selected snapshot");
    assert_eq!(resolved.0, elf);
    assert_eq!(resolved.1, flat);
    assert_eq!(resolved.2, archive);
    assert!(stamped_artifact_paths(&output_dir, "sample", "drive", &options("dev")).is_none());

    fs::write(&resolved.2, b"changed QML archive").unwrap();
    assert!(stamped_artifact_paths(&output_dir, "sample", "drive", &build_options).is_none());
    fs::remove_file(&resolved.2).expect("remove stale archive");
    assert!(stamped_artifact_paths(&output_dir, "sample", "drive", &build_options).is_none());
}
