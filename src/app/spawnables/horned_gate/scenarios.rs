//! A gate on level ground: standing, struck at the crown, and blasted at a
//! plinth.

use nalgebra::{Point3, Vector3};
use specs::{Join, World, WorldExt};

use super::super::Spawnable;
use super::def::HornedGateDef;
use crate::app::breakage;
use crate::components::RigidBodyComponent;
use crate::debug::DebugLines;
use crate::explosion::Explosion;
use crate::hanging::Hanging;
use crate::physics::bench_harness::geometry::FlatQuadGeometry;
use crate::physics::stepping::{SequentialStepper, Stepper};
use crate::physics::{
    PhysicsConfig, PhysicsImpulse, PhysicsImpulseQueue, PhysicsWorld, RigidBodyHandle,
};
use crate::rendering::material::MaterialId;
use crate::systems::PhysicsResource;
use crate::time::Time;

const FRAME_DT: f32 = 1.0 / 60.0;
/// The pieces of a gate, whole: seven to a leg, the crown and the crescent.
const PIECES: usize = 16;

/// A gate of `size` that never sleeps, so that nothing but its own weight
/// can hold it up.
fn gate(size: f32) -> World {
    gate_that(size, false)
}

/// A gate of `size` whose pieces sleep, or never do.
fn gate_that(size: f32, sleeps: bool) -> World {
    let mut world = World::new();
    breakage::register(&mut world);
    world.insert(Time::fixed(FRAME_DT));
    let mut config = PhysicsConfig::default();
    config.sleep.enabled = sleeps;
    world.insert(PhysicsResource::new(
        PhysicsWorld::new(config),
        Box::new(SequentialStepper::new(FRAME_DT, 4)),
    ));
    let def = HornedGateDef {
        pos: (0.0, 0.0, 0.0),
        yaw: 30.0,
        size,
    };
    def.spawn(&mut world, &[MaterialId(0), MaterialId(1)]);
    world
}

fn run(world: &mut World, seconds: f32) {
    let ground = FlatQuadGeometry::new(100.0);
    let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
    for _ in 0..(seconds / FRAME_DT).round() as usize {
        {
            let mut physics = world.write_resource::<PhysicsResource>();
            let mut queue = world.write_resource::<PhysicsImpulseQueue>();
            let shoves: Vec<PhysicsImpulse> = queue.drain().collect();
            stepper.step(
                &mut physics.world,
                FRAME_DT,
                &ground,
                &shoves,
                &[],
                &mut DebugLines::default(),
            );
        }
        breakage::run(world);
    }
}

fn grenade(world: &World, at: Point3<f32>) {
    world
        .write_resource::<PhysicsImpulseQueue>()
        .push(Explosion::new(at).physics_impulse());
}

/// Where each body's middle is.
fn middles(world: &World) -> Vec<Point3<f32>> {
    let physics = world.read_resource::<PhysicsResource>();
    let bodies = world.read_storage::<RigidBodyComponent>();
    (&bodies)
        .join()
        .filter_map(|body| {
            physics
                .world
                .body(body.0)
                .map(|b| Point3::new(b.position().x, b.position().y, b.position().z))
        })
        .collect()
}

fn highest(world: &World) -> f32 {
    middles(world).iter().map(|at| at.y).fold(0.0, f32::max)
}

/// A gate of any size stands on its weight alone, hardly settling.
#[test]
fn a_gate_stands_by_its_weight() {
    for size in [0.5, 1.0] {
        let mut world = gate(size);
        let before = middles(&world);
        run(&mut world, 10.0);
        let after = middles(&world);
        assert_eq!(after.len(), PIECES, "a gate of size {size} came apart");
        let moved = before.iter().zip(&after).map(|(a, b)| (a - b).norm());
        let furthest = moved.fold(0.0, f32::max);
        assert!(furthest < 0.05, "a stone of size {size} moved {furthest} m");
    }
}

/// A plinth's cap knocked out from under its horn brings the arch down: no
/// part of it is left hanging.
#[test]
fn a_gate_falls_when_a_plinth_goes() {
    let mut world = gate(1.0);
    run(&mut world, 0.5);
    let cap = {
        let physics = world.read_resource::<PhysicsResource>();
        let bodies = world.read_storage::<RigidBodyComponent>();
        let low = |y: f32| (1.2..2.5).contains(&y);
        let found = (&world.entities(), &bodies).join().find(|(_, body)| {
            physics
                .world
                .body(body.0)
                .is_some_and(|b| low(b.position().y))
        });
        found.map(|(entity, body)| (entity, body.0)).expect("a cap")
    };
    world
        .write_resource::<PhysicsResource>()
        .world
        .remove_body(cap.1);
    world.delete_entity(cap.0).unwrap();
    run(&mut world, 8.0);
    assert!(highest(&world) < 10.0, "{} m up still", highest(&world));
    let still_hung = world.read_storage::<Hanging>().join().count();
    assert_eq!(still_hung, 0, "the crescent hangs from nothing");
}

/// A grenade by the crown knocks something off it.
#[test]
fn a_blast_breaks_the_crown() {
    let mut world = gate(1.0);
    grenade(&world, Point3::from(Vector3::new(0.0, 13.6, 1.6)));
    run(&mut world, 0.5);
    assert!(middles(&world).len() > PIECES, "the crown is whole");
}

/// How far the crescent hangs out of plumb, in radians, and how fast it goes
/// round.
fn swing(world: &World) -> (f32, f32) {
    let physics = world.read_resource::<PhysicsResource>();
    let body = physics.world.body(crescent(world)).expect("the crescent");
    let up = body.rotation() * Vector3::y();
    (up.angle(&Vector3::y()), body.angular_velocity().norm())
}

/// Whether every piece of a whole gate sleeps.
fn asleep(world: &World) -> bool {
    let physics = world.read_resource::<PhysicsResource>();
    physics.world.sleeping_bodies().len() == PIECES
}

fn crescent(world: &World) -> RigidBodyHandle {
    let (bodies, hanging) = (
        world.read_storage::<RigidBodyComponent>(),
        world.read_storage::<Hanging>(),
    );
    let mut hung = (&bodies, &hanging).join().map(|(body, _)| body.0);
    hung.next().expect("the crescent hangs")
}

/// A blast in the way through sets the crescent swinging and leaves the arch
/// standing; it swings on for a while, and at last hangs still, plumb and
/// asleep, with all the rest.
#[test]
fn a_blast_swings_the_crescent_until_it_comes_to_rest() {
    let mut world = gate_that(1.0, true);
    grenade(&world, Point3::new(0.0, 7.0, 3.0));
    let furthest = |world: &mut World, seconds: usize| {
        (0..seconds * 10).fold(0.0_f32, |most, _| {
            run(world, 0.1);
            most.max(swing(world).0)
        })
    };
    let first = furthest(&mut world, 5);
    let later = furthest(&mut world, 5);
    let mut seconds = 10;
    while !asleep(&world) && seconds < 600 {
        run(&mut world, 5.0);
        seconds += 5;
    }
    assert_eq!(middles(&world).len(), PIECES);
    assert!(first > 0.1 && later > 0.5 * first, "{first}, then {later}");
    assert!(seconds < 600, "it never came to rest");
    assert!(swing(&world).0 < 0.02, "it stopped at {:?}", swing(&world));
}
