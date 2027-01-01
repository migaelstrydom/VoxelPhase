//! A body at rest that loses one of its colliders (`PhysicsWorld::detach_collider`),
//! as a felled tree loses the crown it lies on: it falls if that held it up,
//! and so does what stood on that.

use nalgebra::{Point3, Vector3};

use crate::debug::DebugLines;
use crate::physics::bench_harness::geometry::FlatQuadGeometry;
use crate::physics::{
    ColliderDesc, ColliderHandle, PhysicsConfig, PhysicsWorld, RigidBodyDesc, RigidBodyHandle,
    SequentialStepper, Stepper,
};

const FRAME_DT: f32 = 1.0 / 60.0;
/// Half the side of the block whose colliders come off, m.
const HALF: f32 = 0.5;
/// Half the side of the box that stands on one of them, m.
const CARGO: f32 = 0.2;
/// How far off what it fell to the engine may leave a body, m: both their
/// contact margins.
const FELL_TO: f32 = 0.04;

fn steps(world: &mut PhysicsWorld, frames: usize) {
    let ground = FlatQuadGeometry::new(20.0);
    let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
    for _ in 0..frames {
        stepper.step(
            world,
            FRAME_DT,
            &ground,
            &[],
            &[],
            &mut DebugLines::default(),
        );
    }
}

fn height(world: &PhysicsWorld, body: RigidBodyHandle) -> f32 {
    world.body(body).unwrap().position().y
}

/// A body of one cube on the ground and another on top of it: the lower, then
/// the upper.
fn tower(world: &mut PhysicsWorld) -> (RigidBodyHandle, [ColliderHandle; 2]) {
    let at = Point3::new(0.0, 2.0 * HALF, 0.0);
    let body = world.create_body(RigidBodyDesc::dynamic().position(at));
    let cubes = [-HALF, HALF].map(|y| {
        let cube = ColliderDesc::box_shape(Vector3::repeat(HALF))
            .offset_translation(Vector3::new(0.0, y, 0.0));
        world.attach_collider(body, cube).unwrap()
    });
    (body, cubes)
}

#[test]
fn a_sleeping_body_that_loses_what_it_stands_on_falls() {
    let mut world = PhysicsWorld::new(PhysicsConfig::default());
    let (body, [lower, _]) = tower(&mut world);
    world.wake_body(body);
    steps(&mut world, 240);
    assert!(world.is_sleeping(body), "it comes to rest");

    world.detach_collider(body, lower);
    world.recenter_on_colliders(body);
    steps(&mut world, 120);
    let left_at = height(&world, body);
    assert!((left_at - HALF).abs() < FELL_TO, "it hangs at {left_at} m");
}

/// The body itself stays where it is, and has to wake all the same: nothing
/// else tells the box that there is nothing under it.
#[test]
fn what_sleeps_on_a_collider_that_goes_falls() {
    let mut world = PhysicsWorld::new(PhysicsConfig::default());
    let (body, [_, upper]) = tower(&mut world);
    let at = Point3::new(0.0, 4.0 * HALF + CARGO + 0.01, 0.0);
    let cargo = world.create_body(RigidBodyDesc::dynamic().position(at));
    world.attach_collider(cargo, ColliderDesc::box_shape(Vector3::repeat(CARGO)));
    world.wake_body(body);
    world.wake_body(cargo);
    steps(&mut world, 360);
    assert!(world.is_sleeping(body) && world.is_sleeping(cargo));

    world.detach_collider(body, upper);
    world.recenter_on_colliders(body);
    steps(&mut world, 120);
    let gap = height(&world, cargo) - height(&world, body) - HALF - CARGO;
    assert!(gap.abs() < FELL_TO, "it hangs {gap} m over what is left");
}
