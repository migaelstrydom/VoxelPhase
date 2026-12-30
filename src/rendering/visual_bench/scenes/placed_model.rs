//! A game model as meshes of a scene, each of its parts placed on its own:
//! whole where they all go to one place, drawn apart, or posed as a rig holds
//! them.

use nalgebra::{Matrix4, Vector3};

use crate::model::{Model, ModelPart, Transform};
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
            placed_part(part, materials, pose)
        })
        .collect()
}

/// `model`'s meshes, drawn in `materials`, its parts at `poses` and the whole
/// moved `aside`.
pub fn posed_model(
    model: &Model,
    poses: &[Transform],
    materials: &[Material],
    aside: Vector3<f32>,
) -> Vec<SceneMesh> {
    let aside = Matrix4::new_translation(&aside);
    let posed = model.parts().iter().zip(poses);
    posed
        .flat_map(|(part, pose)| {
            let pose = aside * part.local_transform.compose(pose).to_matrix();
            placed_part(part, materials, pose)
        })
        .collect()
}

/// `part`'s meshes, drawn in `materials`, where `pose` puts them.
fn placed_part<'a>(
    part: &'a ModelPart,
    materials: &'a [Material],
    pose: Matrix4<f32>,
) -> impl Iterator<Item = SceneMesh> + 'a {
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
}
