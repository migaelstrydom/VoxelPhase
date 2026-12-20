//! A convex shape as the planes of its faces, and what lies inside them.

use nalgebra::{Point3, Vector3};
use smallvec::SmallVec;

use crate::collision::discrete::clipping::{clip_polygon, ClipPolygon};
use crate::collision::obb::Obb;

/// One face of a convex shape, as a plane: inside is `normal · x ≤ offset`.
#[derive(Debug, Clone, Copy)]
pub struct SolidPlane {
    /// Outward unit normal, world space.
    pub normal: Vector3<f32>,
    /// `normal · x` for every point on the face.
    pub offset: f32,
}

impl SolidPlane {
    /// The plane through `point` facing `normal`.
    pub fn through(point: Point3<f32>, normal: Vector3<f32>) -> Self {
        Self {
            normal,
            offset: normal.dot(&point.coords),
        }
    }

    /// The six faces of an OBB.
    pub fn of_obb(obb: &Obb) -> SmallVec<[SolidPlane; 8]> {
        let half = [obb.half_extents.x, obb.half_extents.y, obb.half_extents.z];
        let mut planes = SmallVec::new();
        for (axis, extent) in obb.axes().iter().zip(half) {
            for normal in [*axis, -*axis] {
                planes.push(Self::through(obb.center + normal * extent, normal));
            }
        }
        planes
    }
}

/// The part of segment `a`–`b` inside the shape, grown by `margin`, if any.
pub fn clip_segment(
    planes: &[SolidPlane],
    a: Point3<f32>,
    b: Point3<f32>,
    margin: f32,
) -> Option<[Point3<f32>; 2]> {
    let (mut t0, mut t1) = (0.0f32, 1.0f32);
    for plane in planes {
        // Signed distance outside the grown plane at each end.
        let start = plane.normal.dot(&a.coords) - plane.offset - margin;
        let delta = plane.normal.dot(&(b - a));
        if delta.abs() < 1e-9 {
            if start > 0.0 {
                return None;
            }
            continue;
        }
        let t = -start / delta;
        if delta > 0.0 {
            t1 = t1.min(t);
        } else {
            t0 = t0.max(t);
        }
        if t0 > t1 {
            return None;
        }
    }
    Some([a + (b - a) * t0, a + (b - a) * t1])
}

/// Whether any of the convex `polygon` is inside the shape, or nearer than
/// `margin` to it.
pub fn meets_polygon(planes: &[SolidPlane], polygon: &[Point3<f32>], margin: f32) -> bool {
    let mut inside = ClipPolygon::from_slice(polygon);
    for plane in planes {
        let on_plane = Point3::from(plane.normal * (plane.offset + margin));
        inside = clip_polygon(&inside, on_plane, -plane.normal);
        if inside.is_empty() {
            return false;
        }
    }
    true
}
