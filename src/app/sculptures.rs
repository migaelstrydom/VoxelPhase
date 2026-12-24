//! The sculpture catalogue: every look made as a sculpture, by name, from
//! the spawnables' and the creatures' catalogues (each file lists its own
//! looks in its `sculptures()`).
//!
//! Its tests hold every sculpture to what a sculpture owes: each level
//! cheaper than the one before and no farther from its finest than it
//! says. They also hold the door: no file under `app/` or `creature/`
//! builds a mesh by hand but those few, named in `CUTTERS`, that cut what
//! was sculpted into pieces.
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
/// with no levels, a mesh from raw vertices, clay skinned by hand, a
/// shape's own mesh taken outside it, and the old mesh generators. The
/// old builders that are gone need no pattern: the compiler refuses them.
#[cfg(test)]
const HAND_BUILT: &[&str] = &[
    "single_level(",
    "Mesh::new(",
    "Mesh {",
    "MeshPrimitive::new(",
    "MeshPrimitive {",
    "Vertex {",
    ".skin(",
    "hull_mesh(",
    "append_tube(",
    "generate_sphere",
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
    use std::collections::HashMap;

    use rayon::prelude::*;

    use super::*;
    use crate::model::Mesh;
    use crate::sculpture::closed;
    use crate::shape::measure::deviation_between;

    /// How long the edges of `meshes`, taken together and their hairlines
    /// closed, are that have no triangle on their other side, m.
    fn open_length(meshes: &[&Mesh]) -> f32 {
        let vertices = meshes.iter().flat_map(|mesh| &mesh.vertices);
        let points = closed(&vertices.map(|v| v.pos).collect::<Vec<_>>());
        let mut sides: HashMap<[[u32; 3]; 2], (i32, f32)> = HashMap::new();
        let mut first = 0;
        for mesh in meshes {
            for t in mesh.indices.chunks_exact(3) {
                for (i, j) in [(0, 1), (1, 2), (2, 0)] {
                    let [a, b] = [t[i], t[j]].map(|v| points[first + v as usize]);
                    // Zero and minus zero are one place.
                    let [p, q] = [a, b].map(|v| [v.x, v.y, v.z].map(|c| (c + 0.0).to_bits()));
                    let (edge, side) = if p < q { ([p, q], 1) } else { ([q, p], -1) };
                    sides.entry(edge).or_insert((0, (b - a).norm())).0 += side;
                }
            }
            first += mesh.vertices.len();
        }
        sides
            .values()
            .filter(|(sides, _)| *sides != 0)
            .map(|(_, length)| length)
            .sum()
    }

    /// Looks with lines drawn on them, which are open sheets, and are made
    /// afresh at each level.
    const LINED: &str = "scroll_";

    /// Where a look is closed it stays closed: a gap shows what is behind.
    #[test]
    fn no_level_of_a_look_opens_it() {
        let mut opened: Vec<String> = all()
            .par_iter()
            .filter(|(name, _)| !name.starts_with(LINED))
            .flat_map_iter(|(name, sculpture)| {
                let sculpted = sculpture.sculpt();
                let open: Vec<f32> = (0..sculpted.levels())
                    .map(|level| {
                        let of_part = |part| {
                            let meshes = sculpted.meshes_at(level).filter(|(p, _, _)| *p == part);
                            open_length(&meshes.map(|(_, _, mesh)| mesh).collect::<Vec<_>>())
                        };
                        (0..sculpted.parts()).map(of_part).sum()
                    })
                    .collect();
                (1..open.len())
                    .filter(|&level| open[level] > open[0] * 1.02 + 1e-4)
                    .map(|level| {
                        format!(
                            "{name} level {level}: {:.3} m open, {:.3} at its finest",
                            open[level], open[0]
                        )
                    })
                    .collect::<Vec<_>>()
            })
            .collect();
        opened.sort();
        assert!(opened.is_empty(), "{}", opened.join("\n"));
    }

    #[test]
    fn every_look_is_cheaper_at_each_level_and_strays_no_farther_than_it_says() {
        all().par_iter().for_each(|(name, sculpture)| {
            let sculpted = sculpture.sculpt();
            let triangles = |level: usize| -> usize {
                sculpted.meshes_at(level).map(|(_, _, mesh)| mesh.indices.len()).sum()
            };
            for (part, slot, mesh) in sculpted.meshes_at(0) {
                assert!(!mesh.indices.is_empty(), "{name}: {slot:?} of part {part} is empty");
            }
            for level in 1..sculpted.levels() {
                assert!(triangles(level) < triangles(level - 1), "{name}: level {level} is no cheaper");
                let declared = sculpted.deviation(level);
                for ((part, slot, mesh), (_, _, fine)) in sculpted.meshes_at(level).zip(sculpted.meshes_at(0)) {
                    assert!(!mesh.indices.is_empty(), "{name}: {slot:?} of part {part} is empty at level {level}");
                    let measured = deviation_between(mesh, fine, declared * 2.0 + 1e-3);
                    assert!(
                        measured <= declared * 1.001 + 1e-6,
                        "{name}: {slot:?} of part {part} at level {level} strays {measured} m, declared {declared} m"
                    );
                }
            }
        });
    }
}
