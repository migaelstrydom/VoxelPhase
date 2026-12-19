//! Bodies on a held solid whose tiles each collide as their own surface:
//! sent along over its seams as over the whole, and on the wall a tile that left bares.

use std::sync::Arc;

use nalgebra::{Point3, UnitQuaternion, Vector3};

use super::{Division, TileId};
use crate::collision::convex_hull::cube_hull;
use crate::collision::hull_split::Plane;
use crate::collision::{SurfaceId, Triangle, TriangleSurface};
use crate::debug::DebugLines;
use crate::fit::{ReducedSurface, SurfaceReducer, Tolerance};
use crate::physics::bench_harness::geometry::EmptyGeometry;
use crate::physics::{
    CastObstacles, ColliderDesc, CollisionFilter, PhysicsConfig, PhysicsWorld, RigidBodyDesc,
    RigidBodyHandle, SequentialStepper, SphereCast, Stepper,
};

const FRAME: f32 = 1.0 / 60.0;

/// A bar 8 m long in x and 4 m wide, its top at 0 along both sides and
/// `valley` deep down the middle.
fn bar(valley: f32) -> ReducedSurface {
    let outline = [
        (-0.5, -2.0),
        (-0.5, 2.0),
        (0.0, 2.0),
        (-valley, 0.0),
        (0.0, -2.0),
    ];
    let at = |x: f32, k: usize| Point3::new(x, outline[k % 5].0, outline[k % 5].1);
    let mut triangles = Vec::new();
    for k in 0..5 {
        let (a, b) = (at(-4.0, k), at(-4.0, k + 1));
        let (c, d) = (at(4.0, k + 1), at(4.0, k));
        triangles.extend([Triangle::new(a, c, b), Triangle::new(a, d, c)]);
    }
    for k in 1..4 {
        triangles.push(Triangle::new(at(-4.0, 0), at(-4.0, k), at(-4.0, k + 1)));
        triangles.push(Triangle::new(at(4.0, 0), at(4.0, k + 1), at(4.0, k)));
    }
    SurfaceReducer::new(Tolerance::HELD).reduce(&triangles)
}

/// `solid` cut across at each metre of its length, every cut askew.
fn sliced(solid: &ReducedSurface) -> (Division, Vec<TileId>) {
    let mut division = Division::of(solid).expect("a bar is closed");
    let mut tiles = vec![Division::WHOLE];
    for x in -3..=3 {
        let cut = Plane::through(
            Vector3::new(x as f32, 0.0, 0.0),
            Vector3::new(1.0, 0.1, 0.3).normalize(),
        );
        let rest = tiles[tiles.len() - 1];
        tiles.push(
            division
                .cut_off(rest, &cut, |_| true)
                .expect("the cut is closed")
                .expect("the bar runs on past the cut"),
        );
    }
    (division, tiles)
}

/// The surfaces of `tiles` with none of them gone.
fn skins(division: &Division, tiles: &[TileId]) -> Vec<TriangleSurface> {
    let skin = |&tile: &TileId| {
        division.surface(tile, |_| false, Point3::origin(), SurfaceId::UNSPECIFIED)
    };
    tiles.iter().map(skin).collect()
}

/// A world holding one static body that collides as `surfaces`.
struct Held {
    world: PhysicsWorld,
    stepper: SequentialStepper,
}

impl Held {
    fn new(surfaces: Vec<TriangleSurface>) -> Self {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let stone = world.create_body(RigidBodyDesc::static_body());
        for surface in surfaces {
            let solid = Arc::new(cube_hull(Vector3::repeat(0.1)));
            world
                .attach_collider(
                    stone,
                    ColliderDesc::surface(Arc::new(surface), solid, 2500.0).friction(0.05),
                )
                .expect("the stone is there");
        }
        Self {
            world,
            stepper: SequentialStepper::new(1.0 / 240.0, 12),
        }
    }

    fn body(
        &mut self,
        collider: ColliderDesc,
        at: Point3<f32>,
        going: Vector3<f32>,
    ) -> RigidBodyHandle {
        let body = self
            .world
            .create_body(RigidBodyDesc::dynamic().position(at));
        self.world
            .attach_collider(body, collider.friction(0.05).restitution(0.0));
        self.world.wake_body(body);
        self.world.set_body_velocity(body, going, Vector3::zeros());
        body
    }

    fn step(&mut self) {
        let mut lines = DebugLines::default();
        self.stepper
            .step(&mut self.world, FRAME, &EmptyGeometry, &[], &[], &mut lines);
    }
}

/// Where a body is, how it is turned and how fast it goes, each frame.
type Path = Vec<(Point3<f32>, UnitQuaternion<f32>, f32)>;

/// `collider` sent along the bar at `speed`, until it nears the far end.
fn sent_along(surfaces: Vec<TriangleSurface>, collider: ColliderDesc, up: f32, speed: f32) -> Path {
    let mut held = Held::new(surfaces);
    let body = held.body(
        collider,
        Point3::new(-3.6, up, 0.02),
        Vector3::new(speed, 0.0, 0.0),
    );
    (0..(6.0 / speed / FRAME) as usize)
        .map(|_| {
            held.step();
            let body = held.world.body(body).expect("it is there");
            (
                body.position(),
                body.rotation(),
                body.linear_velocity().norm(),
            )
        })
        .collect()
}

/// A box and a ball go over seam after seam, at walking pace and fast, flat
/// and down a valley the seams cut across, as they go over the whole.
#[test]
fn a_seam_neither_lifts_nor_tips_nor_slows_what_crosses_it() {
    let shapes = [
        ("box", ColliderDesc::box_shape(Vector3::new(0.3, 0.2, 0.3))),
        ("ball", ColliderDesc::sphere(0.2)),
    ];
    for valley in [0.0, 0.1] {
        let solid = bar(valley);
        let (division, tiles) = sliced(&solid);
        for (name, shape) in &shapes {
            for speed in [1.5, 8.0] {
                let sent =
                    |surfaces| sent_along(surfaces, shape.clone(), 0.2 - 0.85 * valley, speed);
                let whole = sent(vec![solid.surface(SurfaceId::UNSPECIFIED)]);
                let tiled = sent(skins(&division, &tiles));
                let (mut lift, mut tip, mut slowed) = (0f32, 0f32, 0f32);
                for (whole, tiled) in whole.iter().zip(&tiled) {
                    lift = lift.max((whole.0.y - tiled.0.y).abs());
                    if *name == "box" {
                        let [up, also] = [whole, tiled].map(|at| at.1 * Vector3::y());
                        tip = tip.max(up.angle(&also).to_degrees());
                    }
                    slowed = slowed.max((whole.2 - tiled.2).abs());
                }
                let case = format!("{name} at {speed} m/s, valley {valley}");
                let end = whole.last().expect("it went somewhere").0;
                assert!(end.x > -1.8, "{case}: it crossed seams, to {end}");
                assert!(lift < 0.002, "{case}: {lift} m apart in height");
                assert!(tip < 0.3, "{case}: {tip} degrees apart");
                assert!(slowed < 0.02, "{case}: {slowed} m/s apart");
            }
        }
    }
}

/// A block in two, one on the other. With the upper gone a ball comes to
/// rest on the wall between them, over a hole while the lower still takes
/// the upper to be there.
#[test]
fn a_ball_rests_on_the_wall_a_tile_that_left_bares() {
    let solid = bar(0.0);
    let mut division = Division::of(&solid).expect("a bar is closed");
    let level = Plane::through(Vector3::new(0.0, -0.2, 0.0), Vector3::y());
    let upper = division
        .cut_off(Division::WHOLE, &level, |_| true)
        .expect("the cut is closed")
        .expect("there is stone above");
    for (gone, rests) in [(true, true), (false, false)] {
        let lower = division.surface(
            Division::WHOLE,
            |tile| gone && tile == upper,
            Point3::origin(),
            SurfaceId::UNSPECIFIED,
        );
        let mut held = Held::new(vec![lower]);
        let ball = held.body(
            ColliderDesc::sphere(0.1),
            Point3::new(0.3, 0.2, 0.2),
            Vector3::zeros(),
        );
        for _ in 0..120 {
            held.step();
        }
        let y = held.world.body(ball).expect("the ball").position().y;
        assert_eq!((y + 0.1).abs() < 0.02, rests, "upper gone: {gone}, at {y}");
    }
}

/// One tile by itself, the next one's triangles known to it: over those a
/// ball falls through and a cast and a ray meet nothing.
#[test]
fn what_borders_a_tile_holds_nothing_up_and_stops_nothing() {
    let (division, tiles) = sliced(&bar(0.0));
    let tile = skins(&division, &tiles[3..4]).remove(0);
    let seam = |x: f32| Point3::new(x, 0.5, 0.0);
    assert!(
        tile.bordering().iter().any(|t| t.aabb().max.x > 0.5),
        "it knows of the next"
    );
    let mut held = Held::new(vec![tile]);
    for (from, met) in [(seam(-0.5), true), (seam(0.3), false)] {
        let ray = held.world.raycast_excluding(from, -Vector3::y(), 2.0, &[]);
        assert_eq!(ray.is_some(), met, "a ray from {from}");
        let cast = SphereCast {
            origin: from,
            direction: -Vector3::y(),
            length: 0.6,
            radius: 0.05,
            exclude: &[],
            solid_bodies: false,
            obstacles: CastObstacles::Everything,
            filter: CollisionFilter::default(),
        };
        let hit = held.world.cast_sphere(&EmptyGeometry, &cast);
        assert_eq!(hit.is_some(), met, "a cast from {from}");
        let ball = held.body(ColliderDesc::sphere(0.05), from, Vector3::zeros());
        for _ in 0..60 {
            held.step();
        }
        let y = held.world.body(ball).expect("the ball").position().y;
        assert_eq!(y > 0.0, met, "a ball from {from} is at {y}");
    }
}

/// A wall with a strip 8 µm wide up the middle of it, as a cut a hair from a
/// corner leaves, in two courses that meet behind what is pushed against it: what is pushed against the strip is stopped by a wall, and
/// not lifted as by a floor.
#[test]
fn what_is_pushed_against_a_sliver_is_neither_lifted_nor_thrown() {
    let strips = [-1.0, 0.0, 8e-6, 1.0];
    let corners: Vec<Point3<f32>> = strips
        .iter()
        .flat_map(|&z| [-0.5, -0.05, 0.5].map(|y| Point3::new(0.0, y, z)))
        .collect();
    let faces: Vec<[u32; 3]> = (0..3)
        .flat_map(|strip| [3 * strip, 3 * strip + 1])
        .flat_map(|low| {
            let [high, next_low, next_high] = [1, 3, 4].map(|on| low + on);
            [[low, high, next_high], [low, next_high, next_low]]
        })
        .collect();
    let wall = || TriangleSurface::new(&corners, &faces, SurfaceId::UNSPECIFIED);
    assert_eq!(wall().len(), 12);
    let shapes = [
        ("ball", ColliderDesc::sphere(0.1)),
        ("box", ColliderDesc::box_shape(Vector3::repeat(0.1))),
    ];
    for (name, shape) in shapes {
        let mut held = Held::new(vec![wall()]);
        let start = Point3::new(0.102, 0.0, 0.0);
        let body = held.body(shape, start, Vector3::new(-1.5, 0.0, 0.0));
        for _ in 0..10 {
            held.step();
            let body = held.world.body(body).expect("it is there");
            let (at, speed) = (body.position(), body.linear_velocity().norm());
            assert!(at.y < start.y + 1e-3, "{name} lifted to {at}");
            assert!(at.x > 0.09, "{name} went through, to {at}");
            assert!(speed < 2.0, "{name} thrown at {speed} m/s");
        }
    }
}
