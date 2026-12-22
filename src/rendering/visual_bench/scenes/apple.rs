//! The apples as the game draws them: every kind whole, and one snapped into
//! its wedges, drawn a little apart and lying cut face up.

use nalgebra::{Isometry3, Point3, Translation3, Unit, UnitQuaternion, Vector3};

use crate::app::spawnables::{AppleDef, AppleKind};
use crate::core::error::EngineResult;
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;
use crate::rendering::visual_bench::scene::{
    SceneCamera, SceneContext, SceneEnvironment, SceneMesh, SceneShot, VisualScene,
};
use crate::rendering::visual_bench::scenes::flat_ground::ground;
use crate::rendering::visual_bench::scenes::placed_model::placed_model;

/// How far apart the wedges are drawn, against where they fit together.
const APART: f32 = 1.1;

/// How far apart the kinds stand, m.
const SPACING: f32 = 1.3;

pub struct Apple;

impl VisualScene for Apple {
    fn name(&self) -> &str {
        "apple"
    }

    fn description(&self) -> &str {
        "The giant apples: red, green and golden, and a red one snapped into wedges."
    }

    fn shots(&self, ctx: &SceneContext) -> EngineResult<Vec<SceneShot>> {
        let radius = AppleDef::default_radius();
        let row = || -> EngineResult<Vec<SceneMesh>> {
            let mut whole = Vec::new();
            for (index, kind) in AppleKind::ALL.into_iter().enumerate() {
                let materials = AppleDef::materials(kind, ctx.textures)?;
                let ids: Vec<MaterialId> = (0..materials.len() as u32).map(MaterialId).collect();
                let x = (index as f32 - 1.0) * SPACING;
                let at = Isometry3::translation(x, radius, 0.0).to_homogeneous();
                let model = AppleDef::model(kind, radius, &ids);
                whole.extend(placed_model(&model, &materials, |_| at));
            }
            Ok(whole)
        };
        let materials = AppleDef::materials(AppleKind::Red, ctx.textures)?;
        let ids: Vec<MaterialId> = (0..materials.len() as u32).map(MaterialId).collect();
        let broken = AppleDef::broken_model(AppleKind::Red, radius, &ids);
        let apart = placed_model(&broken, &materials, |piece| {
            let out = Vector3::y() * radius + Vector3::new(piece.x, 0.0, piece.z) * APART;
            Isometry3::translation(out.x, out.y, out.z).to_homogeneous()
        });
        // Each tipped back off the middle, to lie on its skin.
        let lying = placed_model(&broken, &materials, |piece| {
            let away = Vector3::new(piece.x, 0.0, piece.z).normalize();
            let back = UnitQuaternion::from_axis_angle(
                &Unit::new_normalize(Vector3::y().cross(&away)),
                1.25,
            );
            let at = away * 0.75 + Vector3::y() * radius * 0.95;
            Isometry3::from_parts(Translation3::from(at), back).to_homogeneous()
        });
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
        let middle = Point3::new(0.0, radius, 0.0);
        Ok(vec![
            shot("kinds", Point3::new(0.5, 1.3, 3.2), middle, row()?),
            shot(
                "red",
                Point3::new(-0.8, 1.3, 1.9),
                Point3::new(-SPACING, radius, 0.0),
                row()?,
            ),
            shot("wedges", Point3::new(0.8, 1.7, 2.8), middle, apart),
            shot("lying", Point3::new(0.6, 2.6, 2.8), middle, lying),
        ])
    }
}
