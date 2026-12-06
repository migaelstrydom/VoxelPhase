//! Leaf skins at each of their levels of detail, side by side and up close:
//! a shrub, then a cypress's crown, each column a level, labelled with its
//! triangles and how far it strays from the finest.
//!
//! The skins are the game's own (`SkinSpec::grow_levels`); seen this close,
//! every level is drawn nearer than the game would ever draw it.

use nalgebra::{Point3, Vector3};

use crate::app::spawnables::leaf_material;
use crate::core::error::EngineResult;
use crate::foliage::{ShrubSpec, Skin, SkinLevels, SkinSpec};
use crate::plants::CypressSpec;
use crate::rendering::visual_bench::scene::{
    SceneCamera, SceneContext, SceneEnvironment, SceneMesh, SceneShot, VisualScene,
};
use crate::rendering::visual_bench::scenes::flat_ground::ground;

/// The seed every skin grows from.
const SEED: u32 = 5;

pub struct Leaves;

impl VisualScene for Leaves {
    fn name(&self) -> &str {
        "leaves"
    }

    fn description(&self) -> &str {
        "A shrub's and a cypress crown's leaves at each level of detail, up close."
    }

    fn shots(&self, _ctx: &SceneContext) -> EngineResult<Vec<SceneShot>> {
        let spec = SkinSpec::default();
        let shrub = ShrubSpec::with_radius(0.8).grow(SEED);
        let shrub = spec.grow_levels(&shrub, SEED);
        let cypress = CypressSpec::default().grow(SEED);
        let crown = &cypress.masses[0];
        let crown = spec.grow_levels(&crown.shape, SEED).moved(&crown.pose);
        let mut shots = Vec::new();
        for (name, levels) in [("shrub", &shrub), ("cypress", &crown)] {
            shots.extend(level_shots(name, levels));
        }
        Ok(shots)
    }
}

/// A shot of each of `levels`, all framed alike round the finest.
fn level_shots(name: &str, levels: &SkinLevels) -> Vec<SceneShot> {
    let (low, high) = bounds(&levels.finest);
    let centre = Point3::from((low + high) * 0.5);
    let size = (high - low).max();
    let eye = centre + Vector3::new(0.7, 0.25, 0.7).normalize() * size * 1.5;
    let surface = leaf_material().surface_params();
    let environment = SceneEnvironment::default().with_sun(Vector3::new(-0.5, 0.7, 0.5));
    let finest = (&levels.finest, 0.0);
    let coarser = levels
        .coarser
        .iter()
        .map(|(skin, deviation)| (skin, *deviation));
    std::iter::once(finest)
        .chain(coarser)
        .enumerate()
        .map(|(level, (skin, deviation))| {
            let label = format!(
                "{name} {level}: {:.1}k tris, {:.1} cm",
                skin.indices.len() as f32 / 3000.0,
                deviation * 100.0
            );
            let leaves =
                SceneMesh::new(skin.vertices.clone(), skin.indices.clone()).with_surface(surface);
            SceneShot::new(label, SceneCamera::looking_at(eye, centre).with_fov(45.0))
                .with_environment(environment.clone())
                .with_meshes([leaves, ground()])
        })
        .collect()
}

/// The corners of the box round `skin`.
fn bounds(skin: &Skin) -> (Vector3<f32>, Vector3<f32>) {
    skin.vertices.iter().fold(
        (Vector3::repeat(f32::MAX), Vector3::repeat(f32::MIN)),
        |(low, high), v| (low.inf(&v.pos), high.sup(&v.pos)),
    )
}
