//! What is drawn of a body, as triangles in the body's frame: what a
//! [`Drawn`](super::Drawn) is made of.

use nalgebra::{Isometry3, Point3, Vector3};

use crate::collision::Triangle;
use crate::model::{Look, Mesh, Model};

/// Appends `look`'s triangles at its finest, `at` being the frame of the
/// collider it is the look of.
pub fn look_triangles(look: &Look, at: &Isometry3<f32>, out: &mut Vec<Triangle>) {
    for primitive in look.primitives() {
        placed_triangles(primitive, |p| at * Point3::from(p), out);
    }
}

/// Appends `model`'s triangles at its finest, in the model's frame.
pub fn model_triangles(model: &Model, out: &mut Vec<Triangle>) {
    for part in model.parts() {
        let placing = part.local_transform.to_matrix();
        for primitive in &part.primitives {
            placed_triangles(
                primitive,
                |p| placing.transform_point(&Point3::from(p)),
                out,
            );
        }
    }
}

/// Appends the triangles of `mesh`, one shape's of a look, where it lies.
pub fn mesh_triangles(mesh: &Mesh, out: &mut Vec<Triangle>) {
    placed_triangles(mesh, Point3::from, out);
}

fn placed_triangles(
    mesh: &Mesh,
    place: impl Fn(Vector3<f32>) -> Point3<f32>,
    out: &mut Vec<Triangle>,
) {
    out.extend(mesh.indices.chunks_exact(3).map(|corners| {
        let [v0, v1, v2] = [0, 1, 2].map(|i| place(mesh.vertices[corners[i] as usize].pos));
        Triangle::new(v0, v1, v2)
    }));
}
