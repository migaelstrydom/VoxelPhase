//! How a solid stands in the ground: what of it is under the surface, and
//! so whether the ground holds it.

use nalgebra::{Isometry3, Point2, Point3, Vector3};

use super::support::Outline;
use crate::collision::{ConvexHull, ConvexShape};
use crate::physics::{ColliderHandle, PhysicsWorld, RigidBodyHandle};

/// How far into the ground a solid must reach for the ground to hold it, m.
/// One that reaches further has a footing, or the ground squeezes it out
/// when it comes loose.
pub const BEDDED: f32 = 0.1;

/// How far above its lowest corner a corner still counts as its foot, m.
const FOOT: f32 = 0.1;

/// Where a convex solid stands in the ground.
#[derive(Debug, Clone)]
pub struct Bed {
    /// What of it is in the ground, seen from above.
    pub outline: Outline,
    /// The middle of its foot: the lowest of it.
    pub foot: Point3<f32>,
}

impl Bed {
    /// How `hull`, at `pose` in the world, stands in ground whose height at
    /// `(x, z)` is `ground`; `None` if it nowhere reaches `least` metres
    /// into it.
    pub fn of(
        hull: &ConvexHull,
        pose: &Isometry3<f32>,
        ground: impl Fn(f32, f32) -> Option<f32>,
        least: f32,
    ) -> Option<Self> {
        // Each corner, and how far under the ground it is.
        let corners: Vec<(Point3<f32>, f32)> = hull
            .vertices
            .iter()
            .map(|corner| pose * Point3::from(*corner))
            .map(|at| (at, ground(at.x, at.z).map_or(f32::MIN, |top| top - at.y)))
            .collect();
        if !corners.iter().any(|(_, depth)| *depth > least) {
            return None;
        }

        let under = corners.iter().filter(|(_, depth)| *depth >= 0.0);
        let sides = hull.faces.iter().flat_map(|face| {
            let next = face.vertex_indices.iter().cycle().skip(1);
            face.vertex_indices.iter().zip(next)
        });
        // Where a side comes up out of the ground. A corner with no ground
        // under it is as good as on it already.
        let surfacing = sides.filter_map(|(&a, &b)| {
            let ((a, below), (b, above)) = (corners[a as usize], corners[b as usize]);
            let crosses = below > 0.0 && above < 0.0 && above > f32::MIN;
            crosses.then(|| a + (b - a) * (below / (below - above)))
        });
        let outline = Outline::round(under.map(|(at, _)| *at).chain(surfacing).map(from_above));
        if outline.is_empty() {
            return None;
        }

        let lowest = corners.iter().map(|(at, _)| at.y).fold(f32::MAX, f32::min);
        let sole: Vec<Point3<f32>> = corners
            .iter()
            .map(|(at, _)| *at)
            .filter(|at| at.y < lowest + FOOT)
            .collect();
        let middle = sole.iter().map(|at| at.coords).sum::<Vector3<f32>>() / sole.len() as f32;
        Some(Self {
            outline,
            foot: Point3::new(middle.x, lowest, middle.z),
        })
    }

    /// How `collider`, on `body`, stands in the ground: as its solid does
    /// ([`Self::of`]). `None` for one that is no hull.
    pub fn of_collider(
        world: &PhysicsWorld,
        body: RigidBodyHandle,
        collider: ColliderHandle,
        ground: impl Fn(f32, f32) -> Option<f32>,
        least: f32,
    ) -> Option<Self> {
        let rigid = world.body(body)?;
        let collider = world.collider(collider)?;
        let ConvexShape::Hull { hull } = collider.shape().solid() else {
            return None;
        };
        let pose = collider.world_transform(rigid.position(), rigid.rotation());
        Self::of(hull, &pose, ground, least)
    }
}

/// `at`, seen from above.
pub(super) fn from_above(at: Point3<f32>) -> Point2<f32> {
    Point2::new(at.x, at.z)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::convex_hull::cube_hull;

    /// A box 1 m wide, 2 m high and 1 m deep, its foot at height `foot`.
    fn standing(foot: f32, ground: impl Fn(f32, f32) -> Option<f32>) -> Option<Bed> {
        let hull = cube_hull(Vector3::new(0.5, 1.0, 0.5));
        let pose = Isometry3::translation(3.0, foot + 1.0, 0.0);
        Bed::of(&hull, &pose, ground, BEDDED)
    }

    #[test]
    fn a_box_sunk_in_level_ground_bears_on_its_foot() {
        let bed = standing(-0.35, |_, _| Some(0.0)).expect("it is in the ground");
        assert!((bed.outline.area() - 1.0).abs() < 1.0e-5);
        assert!((bed.foot - Point3::new(3.0, -0.35, 0.0)).norm() < 1.0e-5);
    }

    #[test]
    fn one_that_only_touches_the_ground_has_no_bed() {
        assert!(standing(-0.05, |_, _| Some(0.0)).is_none());
        assert!(standing(-0.35, |_, _| None).is_none());
    }

    /// Ground that only its uphill side is in holds it by that side.
    #[test]
    fn on_a_slope_it_bears_on_what_the_ground_covers() {
        let bed = standing(0.0, |x, _| Some(x - 3.0)).expect("its side is in the ground");
        assert!((bed.outline.area() - 0.5).abs() < 1.0e-4, "{bed:?}");
        assert!(bed.outline.margin(Point2::new(3.25, 0.0)) > 0.0);
        assert!(bed.outline.margin(Point2::new(2.75, 0.0)) < 0.0);
    }
}
