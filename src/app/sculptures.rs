//! The sculpture catalogue: every look made as a sculpture, by name, from
//! the spawnables' and the creatures' catalogues (each file lists its own
//! looks in its `sculptures()`).
//!
//! Its tests hold every sculpture to what a sculpture owes: each of its
//! shapes honest about its levels (no farther from its finest than it
//! says, never apart or worn through, each level cheaper), and the whole no
//! farther from its finest at each level than it says. They also hold the
//! door: no file that makes a look (under `app/` or `creature/`) builds a
//! mesh by hand, but the files not yet ported, listed in `UNPORTED` and
//! never added to. Meshes rebuilt as they move (rigs, drapes, the water,
//! the terrain) are not looks, and are built by hand elsewhere.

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

/// The files that built meshes by hand when sculptures came,
/// and may until each is ported. Frozen: never add to it. An entry for a
/// file that no longer builds by hand is harmless, and the list is emptied
/// at once when the last is ported.
#[cfg(test)]
const UNPORTED: &[&str] = &[
    "src/app/creatures/anatomy.rs",
    "src/app/creatures/bell_carrier.rs",
    "src/app/creatures/bird_anatomy.rs",
    "src/app/creatures/egg_walker.rs",
    "src/app/creatures/ferry_fish/def.rs",
    "src/app/creatures/ferry_fish/mouth.rs",
    "src/app/creatures/ferry_fish/sculpt.rs",
    "src/app/creatures/fish.rs",
    "src/app/creatures/fish_anatomy.rs",
    "src/app/creatures/fish_walker.rs",
    "src/app/creatures/flying_fish.rs",
    "src/app/creatures/mussel.rs",
    "src/app/creatures/peeper.rs",
    "src/app/creatures/piper/bag.rs",
    "src/app/creatures/piper/def.rs",
    "src/app/creatures/piper/head.rs",
    "src/app/creatures/piper/pipes.rs",
    "src/app/creatures/piper/shaping.rs",
    "src/app/creatures/roller.rs",
    "src/app/creatures/stalker.rs",
    "src/app/creatures/turtle.rs",
    "src/app/game_world.rs",
    "src/app/spawnables/banana.rs",
    "src/app/spawnables/barrel/def.rs",
    "src/app/spawnables/barrel/mesh.rs",
    "src/app/spawnables/beach_ball.rs",
    "src/app/spawnables/box_object.rs",
    "src/app/spawnables/capsule.rs",
    "src/app/spawnables/dodecahedron.rs",
    "src/app/spawnables/dolos.rs",
    "src/app/spawnables/domino.rs",
    "src/app/spawnables/fence_post.rs",
    "src/app/spawnables/fountain/tower.rs",
    "src/app/spawnables/framed_window.rs",
    "src/app/spawnables/fruit.rs",
    "src/app/spawnables/glass_sheet.rs",
    "src/app/spawnables/glazed_orb.rs",
    "src/app/spawnables/glowing_orb.rs",
    "src/app/spawnables/hex_prism.rs",
    "src/app/spawnables/house.rs",
    "src/app/spawnables/hover_sled/def.rs",
    "src/app/spawnables/hover_sled/shape.rs",
    "src/app/spawnables/ice/block.rs",
    "src/app/spawnables/ice/igloo.rs",
    "src/app/spawnables/icosahedron.rs",
    "src/app/spawnables/jack.rs",
    "src/app/spawnables/jenga.rs",
    "src/app/spawnables/metal_cube/cube.rs",
    "src/app/spawnables/moving_platform.rs",
    "src/app/spawnables/octahedron.rs",
    "src/app/spawnables/pendulum.rs",
    "src/app/spawnables/plank_bridge.rs",
    "src/app/spawnables/platonic_solid.rs",
    "src/app/spawnables/play_wheel.rs",
    "src/app/spawnables/pump.rs",
    "src/app/spawnables/pyramid.rs",
    "src/app/spawnables/scroll/def.rs",
    "src/app/spawnables/scroll/mesh.rs",
    "src/app/spawnables/seesaw.rs",
    "src/app/spawnables/shared/juicy.rs",
    "src/app/spawnables/shared/models.rs",
    "src/app/spawnables/stone/block.rs",
    "src/app/spawnables/stone/mesh.rs",
    "src/app/spawnables/table.rs",
    "src/app/spawnables/temple.rs",
    "src/app/spawnables/tetrahedron.rs",
    "src/app/spawnables/tower.rs",
    "src/app/spawnables/trampoline.rs",
    "src/app/spawnables/trilithon.rs",
    "src/app/spawnables/voussoir_arch.rs",
    "src/app/spawnables/wall.rs",
    "src/creature/lobber/body.rs",
    "src/creature/shell.rs",
    "src/creature/snap_trap.rs",
];

#[cfg(test)]
mod tests {
    use std::path::Path;

    use super::*;

    /// Whether `source` says `pattern` where a word starts: `Mesh {`, but
    /// not `ProceduralMesh {`.
    fn says(source: &str, pattern: &str) -> bool {
        let starts_a_word = pattern.starts_with(|c: char| c.is_alphanumeric() || c == '_');
        source.match_indices(pattern).any(|(at, _)| {
            !starts_a_word
                || source[..at]
                    .chars()
                    .next_back()
                    .is_none_or(|c| !(c.is_alphanumeric() || c == '_'))
        })
    }

    #[test]
    fn a_pattern_is_said_only_where_a_word_starts() {
        assert!(says("let m = Mesh { vertices };", "Mesh {"));
        assert!(!says("ProceduralMesh { primitives }", "Mesh {"));
        assert!(says("model.skin(", ".skin("));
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
    /// sculptures, unless it is one of those not yet ported. `app/sculpt/`
    /// is the old way itself, kept for those.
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
                    || relative.starts_with("src/app/sculpt/")
                    || relative == "src/app/sculptures.rs"
                    || UNPORTED.contains(&relative.as_str())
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
