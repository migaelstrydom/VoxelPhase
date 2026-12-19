//! The engine floor: how far from the triangles it lies on the engine
//! brings a small body to rest, and where it stops a cast, with no object's
//! fit in either. No collider fits better than this (`docs/COLLIDER_FIT.md`).

use std::collections::VecDeque;
use std::sync::Arc;

use nalgebra::{Isometry3, Point3, UnitQuaternion, Vector3};

use crate::collision::convex_hull::cube_hull;
use crate::collision::triangle_tree::TriangleTree;
use crate::collision::AABB;
use crate::debug::DebugLines;
use crate::fit::{Collided, Shapes};
use crate::level_check::is_at_rest;
use crate::physics::bench_harness::geometry::{
    BowlGeometry, FlatGridGeometry, FlatQuadGeometry, RampGeometry, StepGeometry,
};
use crate::physics::{
    CastObstacles, ColliderDesc, CollisionFilter, Layers, PhysicsConfig, PhysicsWorld,
    RigidBodyDesc, RigidBodyHandle, SequentialStepper, SphereCast, StaticGeometry, Stepper,
};

/// A frame of the game, s.
const FRAME: f32 = 1.0 / 60.0;
/// The physics step, s, and the most of them a frame takes, as in the game.
const STEP: f32 = 1.0 / 240.0;
const MOST_STEPS: u32 = 12;
/// Longest a probe is given to come to rest, s.
const PLAY_SECONDS: f32 = 8.0;
/// How many frames a probe must lie still to be at rest.
const STILL_FRAMES: usize = 30;
/// How near the ground a probe is while it is on it, m: frames further off
/// (in the air, or rolled off the edge) do not count.
const ON_THE_GROUND: f32 = 0.1;
/// How far apart a probe's surface is sampled, m.
const SAMPLE: f32 = 0.004;
/// Half the size of every probe, m: small beside the ground's triangles.
const SIZE: f32 = 0.15;
/// How far over the ground a probe that is set down starts, m, and one that
/// is thrown, with the speed it is thrown down at, m/s.
const SET_DOWN_FROM: f32 = 0.3;
const THROWN_FROM: f32 = 1.0;
const THROWN_AT: f32 = 8.0;

/// One probe brought to one ground.
#[derive(Debug, Clone, Copy)]
pub struct Rested {
    pub ground: &'static str,
    pub probe: &'static str,
    /// How it arrived: set down, thrown, or (the cast) swept.
    pub arrival: &'static str,
    /// How far it stands off the ground where it is nearest, m: negative if
    /// it is in it. The mean over its last frames on the ground; `None` if
    /// it did not stay on it.
    pub gap: Option<f32>,
    /// Whether it came to rest. If not, the gap is of a probe still moving
    /// over the ground.
    pub at_rest: bool,
}

/// Each probe brought to each ground both ways, and a sphere cast down at
/// each.
pub fn floor() -> Vec<Rested> {
    let grounds: [(&'static str, Box<dyn StaticGeometry>, Point3<f32>); 5] = [
        (
            "one face",
            Box::new(FlatQuadGeometry::new(5.0)),
            Point3::new(1.0, 0.0, -2.0),
        ),
        (
            "a grid of faces",
            Box::new(FlatGridGeometry::new(5.0, 0.25)),
            Point3::new(0.1, 0.0, 0.07),
        ),
        (
            "a slope of 1 in 4",
            Box::new(RampGeometry::new(3.0, 4.0, 1.0)),
            Point3::new(0.0, 0.5, 2.0),
        ),
        (
            "a step's brink",
            Box::new(StepGeometry::new(3.0, 0.3)),
            Point3::new(0.1, 0.3, 0.0),
        ),
        (
            "a bowl's bottom",
            Box::new(BowlGeometry::new(1.0, 0.4)),
            Point3::new(0.0, -0.4, 0.0),
        ),
    ];
    let lying = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), std::f32::consts::FRAC_PI_2);
    let probes: [(&'static str, ColliderDesc, UnitQuaternion<f32>); 4] = [
        (
            "ball",
            ColliderDesc::sphere(SIZE),
            UnitQuaternion::identity(),
        ),
        ("capsule", ColliderDesc::capsule(2.0 * SIZE, 0.1), lying),
        (
            "box",
            ColliderDesc::box_shape(Vector3::repeat(SIZE)),
            UnitQuaternion::identity(),
        ),
        (
            "hull",
            ColliderDesc::convex_hull(Arc::new(cube_hull(Vector3::repeat(SIZE)))),
            UnitQuaternion::identity(),
        ),
    ];

    let mut rows = Vec::new();
    for (ground, geometry, spot) in &grounds {
        let surface = surface_of(geometry.as_ref());
        for (probe, collider, turn) in &probes {
            for thrown in [false, true] {
                let (gap, at_rest) =
                    rest(geometry.as_ref(), &surface, collider, *turn, *spot, thrown);
                rows.push(Rested {
                    ground,
                    probe,
                    arrival: if thrown { "thrown" } else { "set down" },
                    gap,
                    at_rest,
                });
            }
        }
        if let Some(gap) = cast_stop(geometry.as_ref(), &surface, *spot) {
            rows.push(Rested {
                ground,
                probe: "ball",
                arrival: "cast",
                gap: Some(gap),
                at_rest: true,
            });
        }
    }
    for (probe, collider, turn) in &probes {
        for thrown in [false, true] {
            let (gap, at_rest) = rest_on_a_body(collider, *turn, thrown);
            rows.push(Rested {
                ground: "a block at rest",
                probe,
                arrival: if thrown { "thrown" } else { "set down" },
                gap,
                at_rest,
            });
        }
    }
    rows
}

/// Every triangle of `geometry`, to measure against.
fn surface_of(geometry: &dyn StaticGeometry) -> TriangleTree {
    let everywhere = AABB::new(
        Point3::from(Vector3::repeat(-100.0)),
        Point3::from(Vector3::repeat(100.0)),
    );
    TriangleTree::new(geometry.query_region_triangles(&everywhere))
}

/// `body`'s colliders, placed in the world, each by its solid: the floor
/// stands nothing on a triangle surface.
fn placed(world: &PhysicsWorld, body: RigidBodyHandle) -> Shapes {
    let Some(placed) = world.body(body) else {
        return Shapes::new([]);
    };
    let to_world = Isometry3::from_parts(placed.position().coords.into(), placed.rotation());
    Shapes::new(placed.colliders().iter().filter_map(|&handle| {
        let collider = world.collider(handle)?;
        Some((
            to_world * collider.offset(),
            collider.shape().solid().clone(),
        ))
    }))
}

/// How far `body`'s colliders stand off what `outside` measures from,
/// where they are nearest, m; negative if they are in it.
fn stand_off(
    world: &PhysicsWorld,
    body: RigidBodyHandle,
    outside: impl Fn(Point3<f32>) -> f32,
) -> f32 {
    placed(world, body)
        .surface(SAMPLE)
        .iter()
        .map(|point| outside(point.at))
        .fold(f32::INFINITY, f32::min)
}

/// Brings a probe to `spot` on `geometry` and plays it until it lies still:
/// its stand-off from `drawn`, and whether it came to rest.
fn rest(
    geometry: &dyn StaticGeometry,
    drawn: &TriangleTree,
    collider: &ColliderDesc,
    turn: UnitQuaternion<f32>,
    spot: Point3<f32>,
    thrown: bool,
) -> (Option<f32>, bool) {
    let mut world = PhysicsWorld::new(PhysicsConfig::default());
    bring(
        &mut world,
        geometry,
        collider,
        turn,
        spot,
        thrown,
        |point| drawn.height(point),
    )
}

/// A probe brought to rest on top of a block that is itself a body at rest
/// on flat ground: its stand-off from the block, and whether it came to
/// rest.
fn rest_on_a_body(
    collider: &ColliderDesc,
    turn: UnitQuaternion<f32>,
    thrown: bool,
) -> (Option<f32>, bool) {
    let ground = FlatQuadGeometry::new(5.0);
    let mut world = PhysicsWorld::new(PhysicsConfig::default());
    let half = Vector3::new(0.6, 0.25, 0.6);
    let block = world.create_body(RigidBodyDesc::dynamic().position(Point3::new(0.0, half.y, 0.0)));
    world.attach_collider(block, ColliderDesc::box_shape(half));
    world.wake_body(block);
    let mut stepper = SequentialStepper::new(STEP, MOST_STEPS);
    let mut lines = DebugLines::default();
    for _ in 0..(2.0 / FRAME) as usize {
        stepper.step(&mut world, FRAME, &ground, &[], &[], &mut lines);
        lines.clear();
    }
    let block_shape = placed(&world, block);
    let top = world.body(block).map_or(Point3::origin(), |body| {
        body.position() + Vector3::y() * half.y
    });
    bring(&mut world, &ground, collider, turn, top, thrown, |point| {
        block_shape.outside(point)
    })
}

/// Brings a probe to `spot` in `world`, on `geometry`, and plays it until
/// it lies still: its stand-off by `outside`, and whether it came to rest.
#[allow(clippy::too_many_arguments)]
fn bring(
    world: &mut PhysicsWorld,
    geometry: &dyn StaticGeometry,
    collider: &ColliderDesc,
    turn: UnitQuaternion<f32>,
    spot: Point3<f32>,
    thrown: bool,
    outside: impl Fn(Point3<f32>) -> f32,
) -> (Option<f32>, bool) {
    let (from, speed) = if thrown {
        (THROWN_FROM, THROWN_AT)
    } else {
        (SET_DOWN_FROM, 0.0)
    };
    let body = world.create_body(
        RigidBodyDesc::dynamic()
            .position(spot + Vector3::y() * from)
            .rotation(turn)
            .linear_velocity(-Vector3::y() * speed),
    );
    world.attach_collider(body, collider.clone());
    world.wake_body(body);

    let mut stepper = SequentialStepper::new(STEP, MOST_STEPS);
    let mut lines = DebugLines::default();
    let mut on_the_ground = VecDeque::with_capacity(STILL_FRAMES);
    let (mut elapsed, mut still_frames) = (0.0, 0);
    while elapsed < PLAY_SECONDS && still_frames < STILL_FRAMES {
        stepper.step(world, FRAME, geometry, &[], &[], &mut lines);
        lines.clear();
        elapsed += FRAME;
        let gap = stand_off(world, body, &outside);
        if gap.abs() < ON_THE_GROUND {
            if on_the_ground.len() == STILL_FRAMES {
                on_the_ground.pop_front();
            }
            on_the_ground.push_back(gap);
        }
        still_frames = if is_at_rest(world, body) {
            still_frames + 1
        } else {
            0
        };
    }
    let mean = (!on_the_ground.is_empty())
        .then(|| on_the_ground.iter().sum::<f32>() / on_the_ground.len() as f32);
    (mean, still_frames >= STILL_FRAMES)
}

/// How far off `drawn` a ball of the probes' size stops when cast down at
/// `spot` on `geometry`, m.
fn cast_stop(
    geometry: &dyn StaticGeometry,
    drawn: &TriangleTree,
    spot: Point3<f32>,
) -> Option<f32> {
    let world = PhysicsWorld::new(PhysicsConfig::default());
    let cast = SphereCast {
        origin: spot + Vector3::y() * THROWN_FROM,
        direction: -Vector3::y(),
        length: 2.0 * THROWN_FROM,
        radius: SIZE,
        exclude: &[],
        solid_bodies: false,
        obstacles: CastObstacles::Everything,
        filter: CollisionFilter::seeing(Layers::ALL),
    };
    let hit = world.cast_sphere(geometry, &cast)?;
    Some(drawn.height(cast.centre_at(hit.distance)) - SIZE)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::Triangle;

    /// A ball set down on flat ground, measured against ground drawn
    /// `drawn_below` under what it collides with.
    fn ball_over(drawn_below: f32) -> f32 {
        let ground = FlatQuadGeometry::new(5.0);
        let lowered: Vec<Triangle> = surface_of(&ground)
            .triangles()
            .iter()
            .map(|t| {
                let down = Vector3::y() * drawn_below;
                Triangle::new(t.v0 - down, t.v1 - down, t.v2 - down)
            })
            .collect();
        let (gap, at_rest) = rest(
            &ground,
            &TriangleTree::new(lowered),
            &ColliderDesc::sphere(SIZE),
            UnitQuaternion::identity(),
            Point3::new(1.0, 0.0, -2.0),
            false,
        );
        assert!(at_rest);
        gap.expect("a ball set down on flat ground stays on it")
    }

    #[test]
    fn ground_that_collides_above_what_is_drawn_is_read_as_that_gap() {
        let (true_ground, stood_off) = (ball_over(0.0), ball_over(0.03));
        assert!((stood_off - true_ground - 0.03).abs() < 1e-3, "{stood_off}");
        assert!(stood_off > 0.025, "{stood_off}");
    }
}
