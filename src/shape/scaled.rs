//! Scaled: another shape stretched or drawn in along its axes about a
//! point: a slice of a robe drawn in so that it lies within the cloth.
//!
//! ```text
//!   shape.mesh() ──▶ each vertex moved to about + scale·(pos − about),
//!                    its normal turned to stay square to the surface
//! ```

use nalgebra::Vector3;

use super::meshing::Shape;
use crate::model::Mesh;

/// A shape scaled along each axis about a point.
#[derive(Clone)]
pub struct Scaled<S> {
    shape: S,
    /// The point that stays where it is, in the shape's frame.
    about: Vector3<f32>,
    /// How much each axis is scaled by: positive.
    scale: Vector3<f32>,
}

impl<S: Shape> Scaled<S> {
    /// `shape` scaled by `scale` along each axis about `about`.
    pub fn new(shape: S, about: Vector3<f32>, scale: Vector3<f32>) -> Self {
        assert!(
            scale.iter().all(|s| *s > 0.0),
            "a shape is scaled by positive amounts"
        );
        Self {
            shape,
            about,
            scale,
        }
    }
}

impl<S: Shape> Shape for Scaled<S> {
    fn mesh(&self) -> Mesh {
        let mut mesh = self.shape.mesh();
        for vertex in &mut mesh.vertices {
            vertex.pos = self.about + (vertex.pos - self.about).component_mul(&self.scale);
            vertex.normal = vertex
                .normal
                .component_div(&self.scale)
                .try_normalize(1e-12)
                .unwrap_or(vertex.normal);
        }
        mesh
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rendering::colour::Colour;
    use crate::shape::{Ellipsoid, Ovoid};

    fn squashed() -> Scaled<Ovoid> {
        let ball = Ovoid::new(Ellipsoid::ball(0.3, Vector3::zeros()), Colour::WHITE);
        Scaled::new(
            ball,
            Vector3::new(0.1, 0.0, 0.0),
            Vector3::new(0.5, 1.0, 2.0),
        )
    }

    #[test]
    fn a_scaled_ball_is_an_ellipsoid_with_its_normals_square_to_it() {
        let mesh = squashed().mesh();
        for vertex in &mesh.vertices {
            let local = vertex.pos - Vector3::new(0.1 - 0.05, 0.0, 0.0);
            let radii = Vector3::new(0.15, 0.3, 0.6);
            let unit = local.component_div(&radii);
            assert!((unit.norm() - 1.0).abs() < 0.01, "off the ellipsoid");
            let normal = unit.component_div(&radii).normalize();
            assert!(vertex.normal.dot(&normal) > 0.99, "a normal is askew");
        }
    }
}
