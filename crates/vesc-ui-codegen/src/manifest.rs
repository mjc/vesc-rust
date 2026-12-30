use crate::{GeneratedFile, UiPackage};
use serde::Serialize;

#[derive(Serialize)]
struct Manifest<'a> {
    schema_version: u32,
    component_library_version: u32,
    package_id: &'a str,
    version: &'a str,
    fullscreen: bool,
    files: Vec<Entry<'a>>,
}
#[derive(Serialize)]
struct Entry<'a> {
    path: &'a str,
    bytes: usize,
    sha256: &'a str,
}

pub(super) fn render(
    package: &UiPackage,
    files: &[GeneratedFile],
) -> Result<String, serde_json::Error> {
    let meta = &package.metadata;
    let manifest = Manifest {
        schema_version: package.schema_version,
        component_library_version: qml_components::COMPONENT_LIBRARY_VERSION,
        package_id: &meta.package_id,
        version: &meta.version,
        fullscreen: meta.fullscreen,
        files: files
            .iter()
            .map(|file| Entry {
                path: &file.relative_path,
                bytes: file.contents.len(),
                sha256: &file.sha256,
            })
            .collect(),
    };
    Ok(serde_json::to_string_pretty(&manifest)? + "\n")
}
