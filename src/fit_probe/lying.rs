//! How a loose piece lies on the ground: whether its colliders rest on it,
//! what is drawn of the piece where they do, and how far what is drawn
//! reaches into the ground.

use nalgebra::{Isometry3, Point3, Vector3};

use crate::collision::triangle_tree::TriangleTree;
use crate::collision::AABB;
use crate::fit::{gauge_where, Collided, Drawn, SurfacePoint};
use crate::physics::StaticGeometry;

/// How far round a piece the ground is read, m.
const REACH: f32 = 1.0;
/// How near the ground a collider's surface is where it rests on it, m: the
/// contact margin and a little.
const TOUCH: f32 = 0.03;

/// A loose piece against the ground it lies on.
#[derive(Debug, Clone, Copy)]
pub struct Lying {
    /// How far its colliders are from the ground at their nearest, m: about
    /// nothing if it rests on the ground, and more if on something else.
    pub colliders_from_ground: f32,
    /// Where its colliders touch the ground, how far they stand outside
    /// what is drawn of it, m: the gap seen under it. Nothing if they do not
    /// touch the ground.
    pub floats: f32,
    /// How deep what is drawn of it reaches into the ground, m.
    pub drawn_in_ground: f32,
}

/// How what is `drawn` of a piece and its `colliders`, both in the frame
/// `to_world` places, lie on `ground`, each sampled `spacing` apart.
/// `in_ground` says whether a world point is under the ground's surface.
/// `None` where there is no ground within [`REACH`].
pub(super) fn lying(
    drawn: &Drawn,
    colliders: &dyn Collided,
    to_world: &Isometry3<f32>,
    ground: &dyn StaticGeometry,
    in_ground: impl Fn(Point3<f32>) -> bool,
    spacing: f32,
) -> Option<Lying> {
    let world_points = |surface: Vec<SurfacePoint>| -> Vec<Point3<f32>> {
        surface
            .into_iter()
            .map(|point| to_world * point.at)
            .collect()
    };
    let collided = world_points(colliders.surface(spacing));
    let seen = world_points(drawn.surface(spacing));
    let bounds = collided
        .iter()
        .chain(&seen)
        .fold(AABB::empty(), |bounds, &point| {
            bounds.merged(&AABB::new(point, point))
        });
    let reach = Vector3::repeat(REACH);
    let near = AABB::new(bounds.min - reach, bounds.max + reach);
    let surface = TriangleTree::new(ground.query_region_triangles(&near));
    if surface.triangles().is_empty() {
        return None;
    }

    let colliders_from_ground = collided
        .iter()
        .map(|&point| surface.distance(point, 0.0))
        .fold(f32::INFINITY, f32::min);
    let floats = gauge_where(drawn, colliders, spacing, |point| {
        surface.distance(to_world * point, 0.0) < TOUCH
    })
    .proud;
    let drawn_in_ground = seen
        .iter()
        .filter(|&&point| in_ground(point))
        .map(|&point| surface.distance(point, 0.0))
        .fold(0.0, f32::max);
    Some(Lying {
        colliders_from_ground,
        floats,
        drawn_in_ground,
    })
}

#[cfg(test)]
mod tests {
    use nalgebra::Translation3;

    use super::*;
    use crate::collision::ConvexShape;
    use crate::fit::{box_triangles, Shapes};
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::ColliderShape;

    const SPACING: f32 = 0.02;

    /// A metre cube collider whose foot is `lift` above flat ground at
    /// height zero, drawn as a box of the same plan from `drawn_foot` up.
    fn cube(lift: f32, drawn_foot: f32) -> Lying {
        let drawn = Drawn::new(box_triangles(
            Point3::new(-0.5, drawn_foot - 0.5, -0.5),
            Point3::new(0.5, 0.5, 0.5),
        ));
        let shapes = Shapes::new([(
            Isometry3::identity(),
            ColliderShape::Convex(ConvexShape::Box {
                half_extents: Vector3::repeat(0.5),
            }),
        )]);
        let to_world: Isometry3<f32> = Translation3::new(0.0, 0.5 + lift, 0.0).into();
        lying(
            &drawn,
            &shapes,
            &to_world,
            &FlatQuadGeometry::new(50.0),
            |point| point.y < 0.0,
            SPACING,
        )
        .expect("ground under it")
    }

    #[test]
    fn a_piece_drawn_as_it_collides_neither_floats_nor_sinks() {
        let lying = cube(0.0, 0.0);
        assert!(lying.colliders_from_ground < 1e-4, "{lying:?}");
        assert!(lying.floats < 1e-4, "{lying:?}");
        assert!(lying.drawn_in_ground < 1e-4, "{lying:?}");
    }

    #[test]
    fn a_piece_drawn_short_of_its_foot_floats_by_what_is_missing() {
        let lying = cube(0.0, 0.1);
        assert!((lying.floats - 0.1).abs() < 1e-3, "{lying:?}");
        assert!(lying.drawn_in_ground < 1e-4, "{lying:?}");
    }

    #[test]
    fn a_piece_drawn_past_its_foot_is_seen_in_the_ground() {
        let lying = cube(0.0, -0.1);
        assert!((lying.drawn_in_ground - 0.1).abs() < 1e-3, "{lying:?}");
        assert!(lying.floats < 1e-4, "{lying:?}");
    }

    #[test]
    fn a_piece_held_off_the_ground_is_not_judged_to_float() {
        let lying = cube(0.5, 0.1);
        assert!(
            (lying.colliders_from_ground - 0.5).abs() < 1e-3,
            "{lying:?}"
        );
        assert_eq!(lying.floats, 0.0);
    }
}
