//! Proud: another shape stood a hair out from where it is, each vertex
//! moved along its normal: a patch skinned finer and laid over a coarser
//! skin, which must be the one seen where the two overlap.
//!
//! ```text
//!   shape.mesh() ──each vertex + normal × by──▶ the same mesh, proud
//! ```

use std::sync::Arc;

use nalgebra::Vector3;

use super::meshing::Shape;
use crate::model::Mesh;

/// A shape moved out along its normals.
#[derive(Clone)]
pub struct Proud {
    shape: Arc<dyn Shape>,
    /// How far out it is moved, m.
    by: f32,
}

impl Proud {
    /// `shape` with every vertex moved `by` metres out along its normal.
    pub fn new(shape: impl Shape + 'static, by: f32) -> Self {
        Self {
            shape: Arc::new(shape),
            by,
        }
    }
}

impl Shape for Proud {
    fn mesh(&self) -> Mesh {
        let mut mesh = self.shape.mesh();
        for vertex in &mut mesh.vertices {
            vertex.pos += vertex.normal * self.by;
        }
        mesh
    }

    fn distance_outside(&self, point: Vector3<f32>) -> Option<f32> {
        self.shape
            .distance_outside(point)
            .map(|distance| distance - self.by)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rendering::colour::Colour;
    use crate::shape::{Ellipsoid, Ovoid};

    fn ball() -> Ovoid {
        Ovoid::new(Ellipsoid::ball(0.2, Vector3::zeros()), Colour::WHITE)
    }

    #[test]
    fn it_stands_out_from_its_shape_by_as_much_as_it_is_given() {
        let (plain, proud) = (ball().mesh(), Proud::new(ball(), 0.01));
        let proud = proud.mesh();
        for (a, b) in plain.vertices.iter().zip(&proud.vertices) {
            assert!(((b.pos - a.pos).norm() - 0.01).abs() < 1e-6);
            assert!(b.pos.norm() > a.pos.norm());
        }
    }
}
