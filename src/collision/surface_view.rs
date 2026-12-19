//! SurfaceView: world-space snapshot of a triangle surface.

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, Vector3};

use super::obb::Obb;
use super::{MeshPatch, Triangle, TriangleSurface, AABB};

/// A triangle surface where it stands in the world: not convex, so it has no
/// support point and no manifold of its own, and is met triangle by triangle,
/// as terrain is.
#[derive(Clone, Copy)]
pub struct SurfaceView<'a> {
    /// Where the surface's own frame stands.
    pub pose: Isometry3<f32>,
    pub triangles: &'a Arc<TriangleSurface>,
}

impl<'a> SurfaceView<'a> {
    /// The world-space AABB of the surface, expanded by `margin`.
    pub fn query_aabb(&self, margin: f32) -> AABB {
        let bounds = self.triangles.bounds();
        let rotation = self.pose.rotation;
        let centre = self.pose.translation.vector + rotation * bounds.center().coords;
        let obb = Obb::new(Point3::from(centre), rotation, bounds.half_extents());
        let (aabb_min, aabb_max) = obb.enclosing_aabb();
        let margin = Vector3::repeat(margin);
        AABB::new(aabb_min - margin, aabb_max + margin)
    }

    /// The triangles near the world-space `region`, in the world.
    pub fn triangles_near(&self, region: &AABB) -> impl Iterator<Item = Triangle> + 'a {
        self.triangles.triangles_near(region, &self.pose)
    }

    /// [`Self::triangles_near`] as a patch, which contacts read.
    pub fn patch(&self, region: &AABB) -> MeshPatch {
        self.triangles.patch(region, &self.pose)
    }
}
