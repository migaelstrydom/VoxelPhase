//! Piles that sleep and wake a part at a time: what stirs one end leaves the
//! other asleep, and yet nothing hangs in the air or stands in the way of a
//! push for being asleep.

use nalgebra::{Point3, Vector3};

use crate::debug::DebugLines;
use crate::physics::bench_harness::geometry::FlatQuadGeometry;
use crate::physics::{
    ColliderDesc, PhysicsConfig, PhysicsWorld, RigidBodyDesc, RigidBodyHandle, SequentialStepper,
    Stepper,
};

const FRAME_DT: f32 = 1.0 / 60.0;
const DENSITY: f32 = 500.0;
const FRICTION: f32 = 0.6;

/// Metre cubes on flat ground.
struct Yard {
    world: PhysicsWorld,
    ground: FlatQuadGeometry,
    stepper: SequentialStepper,
    debug: DebugLines,
}

impl Yard {
    fn new() -> Self {
        let mut config = PhysicsConfig::default();
        config.sleep.enabled = true;
        Self {
            world: PhysicsWorld::new(config),
            ground: FlatQuadGeometry::new(40.0),
            stepper: SequentialStepper::new(1.0 / 240.0, 12),
            debug: DebugLines::default(),
        }
    }

    /// Cubes centred at `places`, left until they sleep.
    fn settled(places: impl Iterator<Item = Point3<f32>>) -> (Self, Vec<RigidBodyHandle>) {
        let mut yard = Self::new();
        let cubes: Vec<_> = places.map(|at| yard.cube(at)).collect();
        yard.run(3.0, |_| ());
        assert_eq!(yard.asleep(&cubes), cubes.len(), "they never fell asleep");
        (yard, cubes)
    }

    /// A row of twelve, touching.
    fn row() -> (Self, Vec<RigidBodyHandle>) {
        Self::settled((0..12).map(|k| Point3::new(k as f32, 0.5, 0.0)))
    }

    fn cube(&mut self, at: Point3<f32>) -> RigidBodyHandle {
        let body = self
            .world
            .create_body(RigidBodyDesc::dynamic().position(at));
        let half = Vector3::repeat(0.5);
        self.world.attach_collider(
            body,
            ColliderDesc::box_shape(half)
                .density(DENSITY)
                .friction(FRICTION)
                .restitution(0.0),
        );
        self.world.wake_body(body);
        body
    }

    fn run(&mut self, seconds: f32, mut each: impl FnMut(&mut PhysicsWorld)) {
        for _ in 0..(seconds / FRAME_DT).round() as usize {
            each(&mut self.world);
            self.stepper.step(
                &mut self.world,
                FRAME_DT,
                &self.ground,
                &[],
                &[],
                &mut self.debug,
            );
        }
    }

    fn at(&self, body: RigidBodyHandle) -> Point3<f32> {
        self.world.body(body).unwrap().position()
    }

    fn asleep(&self, bodies: &[RigidBodyHandle]) -> usize {
        bodies
            .iter()
            .filter(|body| self.world.is_sleeping(**body))
            .count()
    }
}

/// One end of a row kept stirring wakes its neighbours and no more.
#[test]
fn stirring_one_end_of_a_row_leaves_the_other_asleep() {
    let (mut yard, row) = Yard::row();
    let nudge = Vector3::new(0.0, 0.0, 0.2 * DENSITY);
    for frame in 0..60 {
        let way = if frame % 2 == 0 { 1.0 } else { -1.0 };
        yard.run(FRAME_DT, |world| {
            world.apply_impulse(row[0], nudge * way);
        });
        assert_eq!(yard.asleep(&row[4..]), 8, "frame {frame}");
        if frame == 0 {
            assert_eq!(yard.asleep(&row[..3]), 0, "its neighbours slept on");
        }
    }
}

/// A sleeper is ground to whoever leans on it, but a row shoved harder than
/// all of it holds still goes, sleepers and all.
#[test]
fn a_sleeping_row_shoved_from_one_end_moves_whole() {
    let (mut yard, row) = Yard::row();
    let was = yard.at(row[11]).x;
    let holds = FRICTION * 9.81 * DENSITY * row.len() as f32;
    let shove = Vector3::new(1.5 * holds * FRAME_DT, 0.0, 0.0);
    yard.run(2.0, |world| {
        world.apply_impulse(row[0], shove);
    });
    let went = yard.at(row[11]).x - was;
    assert!(went > 4.0, "the far end went {went} m");
}

/// Shoved by less than it holds, it stays.
#[test]
fn a_sleeping_row_shoved_too_gently_stays() {
    let (mut yard, row) = Yard::row();
    let was = yard.at(row[11]).x;
    let holds = FRICTION * 9.81 * DENSITY * row.len() as f32;
    let shove = Vector3::new(0.5 * holds * FRAME_DT, 0.0, 0.0);
    yard.run(2.0, |world| {
        world.apply_impulse(row[0], shove);
    });
    let went = yard.at(row[11]).x - was;
    assert!(went.abs() < 0.01, "the far end went {went} m");
}

/// A sleeping tower whose foot is taken away comes down: what rested on a
/// body that is removed wakes.
#[test]
fn a_sleeping_tower_that_loses_its_foot_comes_down() {
    let (mut yard, tower) = Yard::settled((0..4).map(|k| Point3::new(0.0, 0.5 + k as f32, 0.0)));
    yard.world.remove_body(tower[0]);
    yard.run(1.5, |_| ());
    for (k, &cube) in tower[1..].iter().enumerate() {
        let height = yard.at(cube).y;
        assert!(
            (height - (0.5 + k as f32)).abs() < 0.05,
            "cube {k} is at {height}"
        );
    }
}
