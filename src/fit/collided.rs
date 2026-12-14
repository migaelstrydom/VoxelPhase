//! What the gauge asks of anything that collides.

use nalgebra::{Point3, Vector3};

/// A point of a surface and the way the surface faces there.
#[derive(Debug, Clone, Copy)]
pub struct SurfacePoint {
    pub at: Point3<f32>,
    /// Unit length, out of the solid.
    pub normal: Vector3<f32>,
}

/// Anything that collides, as the gauge sees it.
pub trait Collided: Sync {
    /// How far outside it `p` is, m; negative inside.
    fn outside(&self, p: Point3<f32>) -> f32;

    /// Points on its surface, no more than `spacing` apart, with outward
    /// normals.
    fn surface(&self, spacing: f32) -> Vec<SurfacePoint>;
}
