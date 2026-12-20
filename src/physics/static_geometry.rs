//! Trait for static geometry that physics bodies can collide against.
//!
//! This provides a broad-phase interface: the physics engine queries a
//! region and receives a [`MeshPatch`] containing all triangles in that
//! region, along with adjacency information. Narrowphase collision
//! detection (sphere-triangle, OBB-triangle, swept tests) is handled
//! by the physics engine itself.

use nalgebra::Point3;

use crate::collision::{MeshPatch, SurfaceId, Triangle, AABB};

use super::static_surface::StaticSurface;

/// Trait for querying collision geometry from static world structures.
///
/// Implementors perform the broad-phase spatial query and return a
/// [`MeshPatch`] with triangles and adjacency data. All narrowphase
/// collision testing is done by the caller.
///
/// Queries run from several threads at once, one per collider, so an
/// implementor must be `Sync`.
pub trait StaticGeometry: Sync {
    /// Query all triangles intersecting an AABB region.
    ///
    /// Returns a [`MeshPatch`] containing the triangles and their
    /// local adjacency relationships within the queried region.
    fn query_region(&self, aabb: &AABB) -> MeshPatch;

    /// Query triangles intersecting an AABB region, without adjacency.
    ///
    /// Swept tests and raycasts consume triangles individually and never read
    /// neighbour links, but resolving those links costs a hash map built over
    /// the whole patch plus three lookups per triangle. Implementors backed by
    /// a mesh should override this to skip that work; the default derives it
    /// from [`Self::query_region`] so existing implementors stay correct.
    fn query_region_triangles(&self, aabb: &AABB) -> Vec<Triangle> {
        self.query_region(aabb)
            .triangles
            .into_iter()
            .map(|pt| pt.triangle)
            .collect()
    }

    /// Query triangles intersecting an AABB region with what each is made
    /// of, without adjacency, in the order [`Self::query_region`] gives
    /// them: what a sweep reads.
    fn query_region_surfaces(&self, aabb: &AABB) -> Vec<(Triangle, SurfaceId)> {
        self.query_region(aabb)
            .triangles
            .into_iter()
            .map(|pt| (pt.triangle, pt.surface))
            .collect()
    }

    /// What the triangles tagged `id` are made of.
    ///
    /// `None` — the default, and the answer for [`SurfaceId::UNSPECIFIED`] —
    /// is geometry with no material of its own: a contact against it takes
    /// the collider's values unchanged.
    fn surface(&self, _id: SurfaceId) -> Option<StaticSurface> {
        None
    }

    /// Whether `point` is inside the solid the triangles are the surface of.
    /// `false`, the default, for geometry that is nothing but its surface.
    fn is_inside(&self, _point: Point3<f32>) -> bool {
        false
    }

    /// How far the mesh may have rounded off an edge near `point`, in
    /// metres: a voxel mesh cuts any edge lying between its lattice planes
    /// back by up to a voxel. Zero, the default, for geometry meshed exactly.
    fn edge_rounding_at(&self, _point: Point3<f32>) -> f32 {
        0.0
    }
}
