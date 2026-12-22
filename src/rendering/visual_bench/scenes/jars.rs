//! The jars as the game draws them, a kind to a column: upright, lying as
//! they come to rest, and in sherds drawn a little apart to show how they
//! fit.

use nalgebra::{Isometry3, Matrix4, Point3, Translation3, Vector3};

use crate::app::spawnables::{JarDef, JarKind};
use crate::core::error::EngineResult;
use crate::model::Model;
use crate::rendering::colour::Colour;
use crate::rendering::material::{Material, MaterialId};
use crate::rendering::visual_bench::scene::{
    SceneCamera, SceneContext, SceneEnvironment, SceneMesh, SceneShot, VisualScene,
};
use crate::rendering::visual_bench::scenes::flat_ground::ground;

/// How far apart the sherds are drawn, against where they fit together.
const APART: f32 = 0.35;

/// How far apart the kinds stand, m.
const SPACING: f32 = 1.5;

pub struct Jars;

/// `model`'s meshes, drawn in `materials`, each part placed by `place`.
fn meshes(
    model: &Model,
    materials: &[Material],
    place: impl Fn(Vector3<f32>) -> Matrix4<f32>,
) -> Vec<SceneMesh> {
    model
        .parts()
        .iter()
        .flat_map(|part| {
            let corners = part.primitives.iter().flat_map(|p| p.vertices.iter());
            let count = corners.clone().count().max(1) as f32;
            let middle = corners.fold(Vector3::zeros(), |sum, v| sum + v.pos) / count;
            let pose =
                place(middle + part.local_transform.translation) * part.local_transform.to_matrix();
            part.primitives.iter().map(move |primitive| {
                let material = &materials[primitive.material.0 as usize];
                let mesh = SceneMesh::new(primitive.vertices.clone(), primitive.indices.clone())
                    .with_transform(pose)
                    .with_surface(material.surface_params());
                match &material.diffuse_texture {
                    Some(texture) => mesh.with_texture(texture.clone()),
                    None => mesh,
                }
            })
        })
        .collect()
}

impl VisualScene for Jars {
    fn name(&self) -> &str {
        "jars"
    }

    fn description(&self) -> &str {
        "The amphorae and the pithos: upright, lying, and in sherds drawn apart."
    }

    fn shots(&self, ctx: &SceneContext) -> EngineResult<Vec<SceneShot>> {
        let mut whole = vec![ground()];
        let mut lying = vec![ground()];
        let mut broken = vec![ground()];
        for (index, kind) in JarKind::ALL.into_iter().enumerate() {
            let x = (index as f32 - 0.5 * (JarKind::ALL.len() - 1) as f32) * SPACING;
            let materials = JarDef::materials(kind, ctx.textures)?;
            let ids: Vec<MaterialId> = (0..materials.len() as u32).map(MaterialId).collect();
            let jar = JarDef {
                yaw: 60.0,
                ..JarDef::at((0.0, 0.0, 0.0), kind)
            };
            let (model, sherds) = (jar.model(&ids), jar.broken_model(&ids));
            let middle = 0.5 * kind.height();
            let upright = Isometry3::translation(x, middle, 0.0).to_homogeneous();
            let on_side = {
                let turned = jar.rotation();
                // Down until the lowest of it meets the ground.
                let lowest = model
                    .parts()
                    .iter()
                    .flat_map(|part| {
                        let at = part.local_transform.translation;
                        part.primitives
                            .iter()
                            .flat_map(|p| p.vertices.iter())
                            .map(move |v| v.pos + at)
                    })
                    .map(|corner| (turned * corner).y)
                    .fold(f32::MAX, f32::min);
                Isometry3::from_parts(Translation3::new(x, -lowest, 0.0), turned).to_homogeneous()
            };
            let apart = |piece: Vector3<f32>| {
                let at = Vector3::new(x, 1.4 * middle, 0.0) + piece * APART;
                Isometry3::translation(at.x, at.y, at.z).to_homogeneous()
            };
            whole.extend(meshes(&model, &materials, |_| upright));
            lying.extend(meshes(&model, &materials, |_| on_side));
            broken.extend(meshes(&sherds, &materials, apart));
        }
        let shot = |label: &str, scene: Vec<SceneMesh>| {
            let camera =
                SceneCamera::looking_at(Point3::new(0.4, 2.0, 6.4), Point3::new(0.0, 0.8, 0.0));
            SceneShot::new(label, camera.with_fov(42.0))
                .with_environment(
                    SceneEnvironment::default()
                        .with_sun(Vector3::new(0.5, 0.5, 0.7))
                        .with_sun_colour(Colour::new(1.0, 0.82, 0.6, 1.0)),
                )
                .with_meshes(scene)
        };
        Ok(vec![
            shot("upright", whole),
            shot("lying", lying),
            shot("sherds", broken),
        ])
    }
}
