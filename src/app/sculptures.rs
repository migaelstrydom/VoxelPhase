//! The sculpture catalogue: every look made as a sculpture, by name, from
//! the spawnables' and the creatures' catalogues (each file lists its own
//! looks in its `sculptures()`).
//!
//! Its tests hold every sculpture to what a sculpture owes: each of its
//! shapes honest about its levels (no farther from its finest than it
//! says, never apart or worn through, each level cheaper), and the whole no
//! farther from its finest at each level than it says. They also hold the
//! door: no file under `app/` or `creature/` builds a mesh by hand but
//! those few, named in `CUTTERS`, that cut what was sculpted into pieces.
//! Meshes rebuilt as they move (rigs, drapes, the water, the terrain) are
//! not looks, and are built by hand elsewhere.

use crate::sculpture::Sculpture;

/// Every look made as a sculpture, named.
pub(crate) fn all() -> Vec<(&'static str, Sculpture)> {
    let mut all = super::spawnables::catalogue::sculptures();
    all.extend(super::creatures::catalogue::sculptures());
    all
}

/// What only a file that builds a mesh by hand says: a model or a look
/// with no levels (the shared box and hull builders make those), a mesh
/// from raw vertices, clay skinned by hand, the old mesh generators, and
/// the old way of sculpting.
#[cfg(test)]
const HAND_BUILT: &[&str] = &[
    "single_level(",
    "Mesh::new(",
    "Mesh {",
    "MeshPrimitive::new(",
    "MeshPrimitive {",
    "Vertex {",
    ".skin(",
    ".skin_at(",
    "app::sculpt::",
    "SculptedPart",
    "painted_model",
    "painted_meshes",
    "from_recipe(",
    "hull_mesh(",
    "append_tube(",
    "cuboid_model(",
    "cuboid_look(",
    "convex_solid_model(",
    "generate_sphere",
    "generate_magic_sphere",
    "generate_cube",
    "generate_capsule",
    "generate_cylinder",
    "generate_dome",
    "generate_tube",
    "generate_heart",
    "generate_icosphere",
    "generate_geodesic",
    "generate_ellipsoid_rings",
    "generate_fissured_shell",
];

/// Where a pattern of `HAND_BUILT` is said but nothing is built: a
/// function that returns a mesh, an error about one.
#[cfg(test)]
const ALLOWED: &[&str] = &["-> Mesh {", "EngineError::Mesh {"];

/// The files that cut meshes already sculpted into pieces, and build no
/// look: each says why. Add one only for a cut no sculpture can make.
#[cfg(test)]
const CUTTERS: &[(&str, &str)] = &[(
    "src/creature/shell.rs",
    "breaks each level of a sculpted shell into shards as it is struck",
)];

#[cfg(test)]
mod tests {
    use std::path::Path;

    use super::*;

    /// Whether `source` says `pattern` where a word starts (`Mesh {`, but
    /// not `ProceduralMesh {`), other than inside a phrase `ALLOWED`.
    fn says(source: &str, pattern: &str) -> bool {
        let starts_a_word = pattern.starts_with(|c: char| c.is_alphanumeric() || c == '_');
        let allowed: Vec<(usize, usize)> = ALLOWED
            .iter()
            .flat_map(|phrase| {
                source
                    .match_indices(phrase)
                    .map(|(at, _)| (at, at + phrase.len()))
            })
            .collect();
        source.match_indices(pattern).any(|(at, _)| {
            let word = !starts_a_word
                || source[..at]
                    .chars()
                    .next_back()
                    .is_none_or(|c| !(c.is_alphanumeric() || c == '_'));
            let end = at + pattern.len();
            word && !allowed.iter().any(|&(from, to)| from <= at && end <= to)
        })
    }

    #[test]
    fn a_pattern_is_said_only_where_a_word_starts() {
        assert!(says("let m = Mesh { vertices };", "Mesh {"));
        assert!(!says("ProceduralMesh { primitives }", "Mesh {"));
        assert!(says("model.skin(", ".skin("));
        assert!(!says("fn finest(&self) -> Mesh {", "Mesh {"));
        assert!(!says("EngineError::Mesh { path }", "Mesh {"));
    }

    #[test]
    fn every_look_has_its_own_name() {
        let mut names: Vec<&str> = all().iter().map(|(name, _)| *name).collect();
        names.sort_unstable();
        let count = names.len();
        names.dedup();
        assert_eq!(names.len(), count, "two looks share a name");
    }

    /// The door: a file under `app/` or `creature/` makes its looks as
    /// sculptures, unless it only cuts what was sculpted (`CUTTERS`).
    #[test]
    fn no_look_is_built_by_hand_but_what_is_not_yet_ported() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR"));
        let mut offenders = Vec::new();
        let mut pending = vec![root.join("src/app"), root.join("src/creature")];
        while let Some(dir) = pending.pop() {
            for entry in std::fs::read_dir(&dir).unwrap() {
                let path = entry.unwrap().path();
                if path.is_dir() {
                    pending.push(path);
                    continue;
                }
                let relative = path
                    .strip_prefix(root)
                    .unwrap()
                    .to_string_lossy()
                    .replace('\\', "/");
                if !relative.ends_with(".rs")
                    || relative == "src/app/sculptures.rs"
                    || CUTTERS.iter().any(|(file, _)| *file == relative)
                {
                    continue;
                }
                let source = std::fs::read_to_string(&path).unwrap();
                let said: Vec<&str> = HAND_BUILT
                    .iter()
                    .copied()
                    .filter(|p| says(&source, p))
                    .collect();
                if !said.is_empty() {
                    offenders.push(format!("{relative}: {}", said.join(" ")));
                }
            }
        }
        assert!(
            offenders.is_empty(),
            "built by hand; make it a sculpture (src/app/spawnables/README.md):\n{}",
            offenders.join("\n")
        );
    }
}

/// Every look sculpted and measured: seconds a look, so a suite of its own.
#[cfg(all(test, feature = "sculpture_scenarios"))]
mod scenarios {
    use rayon::prelude::*;

    use super::*;
    use crate::model::Mesh;
    use crate::shape::measure::{assert_honest, deviation_between};

    #[test]
    fn every_shape_of_every_look_is_honest_about_its_levels() {
        let all = all();
        let shapes: Vec<(&str, usize, &dyn crate::shape::Shape)> = all
            .iter()
            .flat_map(|(name, sculpture)| {
                sculpture
                    .shapes()
                    .map(move |(part, shape)| (*name, part, shape))
            })
            .collect();
        shapes.par_iter().for_each(|(name, part, shape)| {
            let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                assert_honest(*shape);
            }));
            if let Err(cause) = result {
                let why = cause.downcast_ref::<String>().cloned().unwrap_or_default();
                panic!("{name}, a shape of part {part}: {why}");
            }
        });
    }

    #[test]
    fn every_look_is_cheaper_at_each_level_and_strays_no_farther_than_it_says() {
        all().par_iter().for_each(|(name, sculpture)| {
            let sculpted = sculpture.sculpt();
            let by_part = |level: usize| -> Vec<Mesh> {
                let mut parts: Vec<Mesh> = Vec::new();
                for (part, slot, mesh) in sculpted.meshes_at(level) {
                    assert!(!mesh.indices.is_empty(), "{name}: {slot:?} of part {part} is empty at level {level}");
                    if parts.len() <= part {
                        parts.resize_with(part + 1, Mesh::default);
                    }
                    parts[part].append(mesh.clone());
                }
                parts
            };
            let finest = by_part(0);
            let triangles = |parts: &[Mesh]| parts.iter().map(|m| m.indices.len()).sum::<usize>();
            let mut last = triangles(&finest);
            for level in 1..sculpted.levels() {
                let parts = by_part(level);
                assert!(triangles(&parts) < last, "{name}: level {level} is no cheaper");
                last = triangles(&parts);
                let declared = sculpted.deviation(level);
                for (index, (part, fine)) in parts.iter().zip(&finest).enumerate() {
                    let measured = deviation_between(part, fine, declared * 2.0 + 1e-3);
                    assert!(
                        measured <= declared * 1.001 + 1e-6,
                        "{name}: part {index} at level {level} strays {measured} m, declared {declared} m"
                    );
                }
            }
        });
    }
}
