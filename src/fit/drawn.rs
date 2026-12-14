//! What is drawn of a thing: the surface its colliders are held to.

use nalgebra::Point3;

use super::collided::{Collided, SurfacePoint};
use super::triangles::Triangles;
use crate::collision::Triangle;

/// What is drawn of one thing or one piece of it: a closed triangle mesh.
pub struct Drawn {
    solid: Triangles,
}

impl Drawn {
    /// What `triangles` draw, wound anticlockwise seen from outside.
    pub fn new(triangles: Vec<Triangle>) -> Self {
        Self {
            solid: Triangles::new(triangles),
        }
    }

    /// How far outside the drawn solid `p` is, m; negative inside.
    pub fn outside(&self, p: Point3<f32>) -> f32 {
        self.solid.outside(p)
    }

    /// Points on it, no more than `spacing` apart, with outward normals.
    pub fn surface(&self, spacing: f32) -> Vec<SurfacePoint> {
        self.solid.surface(spacing)
    }

    /// How many of its edges are open: none, for something drawn closed.
    /// The gauge's `proud` means nothing near a hole.
    pub fn open_edges(&self) -> usize {
        self.solid.open_edges()
    }

    /// Its triangles.
    pub fn triangles(&self) -> &[Triangle] {
        self.solid.triangles()
    }

    /// The point of the drawn surface nearest `p`; `None` if nothing is
    /// drawn.
    pub fn nearest(&self, p: Point3<f32>) -> Option<Point3<f32>> {
        self.solid.nearest(p)
    }

    /// [`Self::outside`], exact only where it is more than `enough`.
    pub(super) fn outside_past(&self, p: Point3<f32>, enough: f32) -> f32 {
        self.solid.outside_past(p, enough)
    }
}
