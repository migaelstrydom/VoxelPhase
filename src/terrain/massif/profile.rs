//! `Profile` and `Extrusion`: a solid as an outline in plan and a cross-section
//! carried round it.

use nalgebra::Point3;

use crate::collision::AABB;

use super::super::field::Field;
use super::outline::Outline;

/// A cross-section, carried round an outline: the solid's shape against how
/// far a point is outside the outline and how high it is.
///
/// ```text
///          y
///          │   ╭──────── top
///          │  ╭╯
///   inside │ (   ← the profile's side, out from the outline
///          │  ╲
///          │   ╲___ underside
///          └──────────────── out (0 on the outline, negative inland)
/// ```
pub trait Profile: Send + Sync {
    /// Signed distance, negative inside, at `out` metres outside the outline
    /// (negative inland) and height `y`.
    fn distance(&self, out: f32, y: f32) -> f32;

    /// Lowest and highest heights the solid reaches.
    fn heights(&self) -> (f32, f32);

    /// Farthest the solid reaches outside its outline, m.
    fn reach(&self) -> f32;
}

/// An outline with a profile carried round it: the solid every part of a
/// massif is.
pub struct Extrusion<P> {
    pub outline: Outline,
    pub profile: P,
}

impl<P: Profile> Field for Extrusion<P> {
    fn distance(&self, p: Point3<f32>) -> f32 {
        self.profile.distance(self.outline.distance(p.x, p.z), p.y)
    }

    fn bounds(&self, voxel_size: f32) -> AABB {
        let ((x0, z0), (x1, z1)) = self.outline.bounds();
        let pad = self.profile.reach() + voxel_size;
        let (y0, y1) = self.profile.heights();
        AABB::new(
            Point3::new(x0 - pad, y0 - voxel_size, z0 - pad),
            Point3::new(x1 + pad, y1 + voxel_size, z1 + pad),
        )
    }
}
