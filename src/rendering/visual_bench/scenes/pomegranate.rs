//! The pomegranate as the game draws it: whole, cracked open on its seeds,
//! and the pieces it bursts into drawn a little apart, its seeds before them.

use nalgebra::{Isometry3, Point3, Vector3};

use crate::app::spawnables::PomegranateDef;
use crate::core::error::EngineResult;
use crate::model::Model;
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;
use crate::rendering::visual_bench::scene::{
    SceneCamera, SceneContext, SceneEnvironment, SceneMesh, SceneShot, VisualScene,
};
use crate::rendering::visual_bench::scenes::flat_ground::ground;
use crate::rendering::visual_bench::scenes::placed_model::placed_model;

/// How far apart the pieces are drawn, against where they fit together.
const APART: f32 = 0.6;

pub struct Pomegranate;

impl VisualScene for Pomegranate {
    fn name(&self) -> &str {
        "pomegranate"
    }

    fn description(&self) -> &str {
        "The giant pomegranate: whole, cracked open, and in pieces drawn apart with its seeds."
    }

    fn shots(&self, ctx: &SceneContext) -> EngineResult<Vec<SceneShot>> {
        let radius = PomegranateDef::default_radius();
        let materials = PomegranateDef::materials(ctx.textures)?;
        let ids: Vec<MaterialId> = (0..materials.len() as u32).map(MaterialId).collect();
        let at = |x: f32, y: f32, z: f32| Isometry3::translation(x, y, z).to_homogeneous();
        let shot = |label: &str, eye: Point3<f32>, target: Point3<f32>, scene: Vec<SceneMesh>| {
            SceneShot::new(label, SceneCamera::looking_at(eye, target).with_fov(40.0))
                .with_environment(
                    SceneEnvironment::default()
                        .with_sun(Vector3::new(0.5, 0.5, 0.7))
                        .with_sun_colour(Colour::new(1.0, 0.82, 0.6, 1.0)),
                )
                .with_meshes(scene)
                .with_meshes([ground()])
        };
        let standing = |model: &Model| placed_model(model, &materials, |_| at(0.0, radius, 0.0));
        let whole = standing(&PomegranateDef::model(radius, &ids));
        let cracked = PomegranateDef::cracked_model(radius, &ids);
        let mut broken = placed_model(
            &PomegranateDef::broken_model(radius, &ids),
            &materials,
            |piece| {
                let out = Vector3::y() * 1.6 * radius + piece * APART;
                at(out.x, out.y, out.z)
            },
        );
        for (i, seed) in PomegranateDef::seeds(radius, &ids)
            .iter()
            .take(9)
            .enumerate()
        {
            let x = (i as f32 - 4.0) * 0.17;
            broken.extend(placed_model(seed, &materials, |_| at(x, 0.05, 0.95)));
        }
        let middle = Point3::new(0.0, 1.1 * radius, 0.0);
        Ok(vec![
            shot("whole", Point3::new(0.7, 1.2, 2.2), middle, whole),
            shot(
                "cracked",
                Point3::new(0.5, 1.6, 2.1),
                middle,
                standing(&cracked),
            ),
            shot(
                "gash",
                Point3::new(0.15, 1.35, 1.15),
                Point3::new(0.0, 1.4 * radius, 0.1),
                standing(&cracked),
            ),
            shot(
                "pieces",
                Point3::new(0.8, 1.8, 3.6),
                Point3::new(0.0, 1.4 * radius, 0.0),
                broken,
            ),
        ])
    }
}
