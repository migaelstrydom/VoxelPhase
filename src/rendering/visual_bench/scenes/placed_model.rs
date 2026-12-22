//! A game model as meshes of a scene, each of its parts placed on its own:
//! whole where they all go to one place, or drawn apart.

use nalgebra::{Matrix4, Vector3};

use crate::model::Model;
use crate::rendering::material::Material;
use crate::rendering::visual_bench::scene::SceneMesh;

/// `model`'s meshes, drawn in `materials`, each part placed by `place`, which
/// is given the part's middle in the model's frame.
pub fn placed_model(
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
