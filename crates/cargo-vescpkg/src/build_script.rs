//! Shared package input resolution for package builds and file watching.

use std::collections::{BTreeSet, HashMap, HashSet};
use std::path::PathBuf;

use cargo_metadata::{DependencyKind, Metadata};

/// Inputs tracked for package builds and file watching. The watcher also
/// keeps missing paths so creating an asset directory triggers a rebuild.
pub(crate) fn package_inputs(metadata: &Metadata, root_id: &str) -> BTreeSet<PathBuf> {
    let reachable = reachable_package_ids(metadata, root_id);
    let mut inputs: BTreeSet<_> = [
        "Cargo.toml",
        "Cargo.lock",
        ".cargo/config.toml",
        ".cargo/config",
        "lispBM/c_libs/vesc_c_if.h",
    ]
    .into_iter()
    .map(|path| metadata.workspace_root.as_std_path().join(path))
    .collect();
    for package in &metadata.packages {
        if package.source.is_some() || !reachable.contains(&package.id.repr) {
            continue;
        }
        let manifest = package.manifest_path.as_std_path();
        inputs.insert(manifest.to_owned());
        if let Some(dir) = manifest.parent() {
            inputs.extend(
                ["build.rs", "vescpkg-link.ld", "src", "vendor", "package"]
                    .into_iter()
                    .map(|path| dir.join(path)),
            );
        }
        inputs.extend(
            package
                .targets
                .iter()
                .filter(|t| !t.is_test() && !t.is_example() && !t.is_bench())
                .map(|t| t.src_path.as_std_path().to_owned()),
        );
    }
    inputs
}

fn reachable_package_ids(metadata: &Metadata, root_id: &str) -> HashSet<String> {
    let nodes: HashMap<_, _> = metadata
        .resolve
        .iter()
        .flat_map(|resolve| &resolve.nodes)
        .map(|node| (node.id.repr.as_str(), node))
        .collect();
    let mut visited = HashSet::new();
    let mut pending = vec![root_id];
    while let Some(id) = pending.pop() {
        if !visited.insert(id.to_owned()) {
            continue;
        }
        if let Some(node) = nodes.get(id) {
            pending.extend(
                node.deps
                    .iter()
                    .filter(|dep| {
                        dep.dep_kinds.is_empty()
                            || dep
                                .dep_kinds
                                .iter()
                                .any(|edge| edge.kind != DependencyKind::Development)
                    })
                    .map(|dep| dep.pkg.repr.as_str()),
            );
        }
    }
    visited
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn dependency_reachability_uses_refreshed_graph_and_ignores_dev_only_edges() {
        let initial = json!({
            "resolve": { "nodes": [
                { "id": "root", "deps": [
                    { "pkg": "runtime", "dep_kinds": [{ "kind": null }] },
                    { "pkg": "tests", "dep_kinds": [{ "kind": "dev" }] }
                ] },
                { "id": "runtime", "deps": [] },
                { "id": "tests", "deps": [] }
            ] }
        });
        assert_eq!(
            reachable_package_ids(&crate::build::fixture_metadata(initial), "root"),
            HashSet::from(["root".to_owned(), "runtime".to_owned()])
        );

        let refreshed = json!({
            "resolve": { "nodes": [
                { "id": "root", "deps": [
                    { "pkg": "runtime", "dep_kinds": [{ "kind": null }] },
                    { "pkg": "tests", "dep_kinds": [{ "kind": "dev" }] },
                    { "pkg": "external", "dep_kinds": [{ "kind": "build" }] }
                ] },
                { "id": "runtime", "deps": [] },
                { "id": "tests", "deps": [] },
                { "id": "external", "deps": [] }
            ] }
        });
        assert_eq!(
            reachable_package_ids(&crate::build::fixture_metadata(refreshed), "root"),
            HashSet::from([
                "root".to_owned(),
                "runtime".to_owned(),
                "external".to_owned()
            ])
        );
    }
}
