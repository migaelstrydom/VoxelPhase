//! The pomegranate as the game draws it: whole, cracked open on its seeds,
//! and the pieces it bursts into drawn a little apart, its seeds before them.

use nalgebra::{Isometry3, Matrix4, Point3, Vector3};

use crate::app::spawnables::PomegranateDef;
use crate::core::error::EngineResult;
use crate::model::Model;
use crate::rendering::colour::Colour;
use crate::rendering::material::{Material, MaterialId};
use crate::rendering::visual_bench::scene::{
    SceneCamera, SceneContext, SceneEnvironment, SceneMesh, SceneShot, VisualScene,
};
use crate::rendering::visual_bench::scenes::flat_ground::ground;

/// How far apart the pieces are drawn, against where they fit together.
const APART: f32 = 0.6;

pub struct Pomegranate;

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
        let standing = |model: &Model| meshes(model, &materials, |_| at(0.0, radius, 0.0));
        let whole = standing(&PomegranateDef::model(radius, &ids));
        let cracked = PomegranateDef::cracked_model(radius, &ids);
        let mut broken = meshes(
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
            broken.extend(meshes(seed, &materials, |_| at(x, 0.05, 0.95)));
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
