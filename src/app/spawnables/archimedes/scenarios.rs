//! The theorem weighed: a balance on level ground, and what is put in it.

use nalgebra::{Point3, Vector3};
use specs::{Entity, Join, World, WorldExt};

use super::super::Spawnable;
use super::balance::BalanceDef;
use super::quarry::MATERIAL_COUNT;
use super::scales;
use super::turned::{TurnedSolid, TurnedStoneDef};
use crate::app::breakage;
use crate::components::RigidBodyComponent;
use crate::debug::DebugLines;
use crate::explosion::Explosion;
use crate::hanging::Hanging;
use crate::physics::bench_harness::geometry::FlatQuadGeometry;
use crate::physics::stepping::{SequentialStepper, Stepper};
use crate::physics::{PhysicsConfig, PhysicsImpulse, PhysicsImpulseQueue, PhysicsWorld};
use crate::rendering::material::MaterialId;
use crate::systems::PhysicsResource;
use crate::time::Time;

const FRAME_DT: f32 = 1.0 / 60.0;
const MATERIALS: [MaterialId; MATERIAL_COUNT] = [MaterialId(0), MaterialId(1), MaterialId(2)];
/// The stones' usual radius, m.
const RADIUS: f32 = 0.28;
/// Between a stone and the pan it is put down in, m.
const DROP: f32 = 0.02;
/// Long enough for the beam to come to rest, s.
const SETTLED: f32 = 40.0;
/// Further over than this, in degrees, a pan is on the ground: 10 flat, and 8
/// for one hanging askew, which comes down on its edge.
const GROUNDED: f32 = 7.0;

/// A balance, and what has been put in it.
struct Scales {
    world: World,
    /// Two columns, the lintel, the beam and the two pans.
    pieces: Vec<Entity>,
}

impl Scales {
    fn new(lean: f32) -> Self {
        let mut world = World::new();
        breakage::register(&mut world);
        world.insert(Time::fixed(FRAME_DT));
        world.insert(PhysicsResource::new(
            PhysicsWorld::new(PhysicsConfig::default()),
            Box::new(SequentialStepper::new(FRAME_DT, 4)),
        ));
        let balance = BalanceDef {
            pos: (0.0, 0.0, 0.0),
            yaw: 0.0,
            lean,
        };
        let pieces = balance.spawn(&mut world, &MATERIALS);
        Self { world, pieces }
    }

    /// With the cylinder in its -x pan, waiting for the rest.
    fn with_the_cylinder() -> Self {
        let mut scales = Self::new(-1.0);
        scales.load(-1.0, TurnedSolid::Cylinder, 0.0, RADIUS);
        scales
    }

    /// Puts a stone in the pan on `side`, `off` along x from its middle.
    fn load(&mut self, side: f32, solid: TurnedSolid, off: f32, radius: f32) {
        let arm = scales::hanger(1.0).x;
        let floor = scales::floor() - side * arm * self.tilt().to_radians().sin();
        let stone = TurnedStoneDef {
            pos: (side * arm + off, floor + DROP, 0.0),
            solid,
            radius,
        };
        stone.spawn(&mut self.world, &MATERIALS);
    }

    fn beam(&self) -> Entity {
        self.pieces[3]
    }

    /// The beam's height, and how far over it is, degrees: positive with the
    /// +x pan down.
    fn beam_at(&self) -> (f32, f32) {
        let physics = self.world.read_resource::<PhysicsResource>();
        let bodies = self.world.read_storage::<RigidBodyComponent>();
        let handle = bodies.get(self.beam()).expect("the beam has a body").0;
        let beam = physics.world.body(handle).expect("the beam is there");
        let along: Vector3<f32> = beam.rotation() * Vector3::x();
        (beam.position().y, -along.y.asin().to_degrees())
    }

    fn tilt(&self) -> f32 {
        self.beam_at().1
    }

    fn run(&mut self, seconds: f32) {
        let ground = FlatQuadGeometry::new(100.0);
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        for _ in 0..(seconds / FRAME_DT).round() as usize {
            {
                let mut physics = self.world.write_resource::<PhysicsResource>();
                let mut queue = self.world.write_resource::<PhysicsImpulseQueue>();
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
            breakage::run(&mut self.world);
        }
    }

    fn grenade(&self, at: Point3<f32>) {
        self.world
            .write_resource::<PhysicsImpulseQueue>()
            .push(Explosion::new(at).physics_impulse());
    }
}

#[test]
fn an_empty_balance_is_level() {
    let mut scales = Scales::new(0.0);
    scales.run(10.0);
    assert!(scales.tilt().abs() < 0.1, "it leans {}", scales.tilt());
}

/// Archimedes: a sphere and a cone weigh what the cylinder round them does.
#[test]
fn the_sphere_and_the_cone_weigh_what_the_cylinder_does() {
    let mut scales = Scales::with_the_cylinder();
    scales.load(1.0, TurnedSolid::Sphere, 0.3, RADIUS);
    scales.load(1.0, TurnedSolid::Cone, -0.3, RADIUS);
    scales.run(SETTLED);
    assert!(scales.tilt().abs() < 0.3, "it leans {}", scales.tilt());
}

/// Any other load leaves a pan on the ground.
#[test]
fn nothing_else_does() {
    use TurnedSolid::{Cone, Sphere};
    let loads: [(&[TurnedSolid], f32); 5] = [
        (&[], -1.0),
        (&[Sphere], -1.0),
        (&[Cone], -1.0),
        (&[Cone, Cone], -1.0),
        (&[Sphere, Sphere], 1.0),
    ];
    for (load, down) in loads {
        let mut scales = Scales::with_the_cylinder();
        for (solid, off) in load.iter().zip([0.3, -0.3]) {
            scales.load(1.0, *solid, off, RADIUS);
        }
        scales.run(15.0);
        let tilt = scales.tilt();
        assert!(tilt * down > GROUNDED, "with {load:?} it leans {tilt}");
    }
}

/// A cone 2% narrower than the sphere, 4 kg light, shows.
#[test]
fn it_tells_a_cone_that_is_a_little_small() {
    let mut scales = Scales::with_the_cylinder();
    scales.load(1.0, TurnedSolid::Sphere, 0.3, RADIUS);
    scales.load(1.0, TurnedSolid::Cone, -0.3, 0.98 * RADIUS);
    scales.run(SETTLED);
    assert!(scales.tilt() < -1.5, "it leans only {}", scales.tilt());
}

/// How many bodies a `solid` is once it has fallen `height` metres to the
/// ground and, with `blast`, had a grenade go off beside it.
fn pieces_of(solid: TurnedSolid, height: f32, blast: bool) -> usize {
    let mut scales = Scales::new(0.0);
    let bodies = |scales: &Scales| {
        scales
            .world
            .read_storage::<RigidBodyComponent>()
            .join()
            .count()
    };
    let before = bodies(&scales);
    let stone = TurnedStoneDef {
        pos: (6.0, height, 0.0),
        solid,
        radius: RADIUS,
    };
    stone.spawn(&mut scales.world, &MATERIALS);
    scales.run(2.0);
    if blast {
        scales.grenade(Point3::new(7.0, 0.3, 0.0));
        scales.run(1.0);
    }
    bodies(&scales) - before
}

/// A stone fumbled at the top of the garden's bank is whole at the foot of
/// it; one a grenade reaches is not.
#[test]
fn a_stone_outlasts_a_drop_and_not_a_grenade() {
    const FROM_THE_BANK: f32 = 1.45;
    for solid in [TurnedSolid::Cylinder, TurnedSolid::Cone] {
        assert_eq!(
            pieces_of(solid, FROM_THE_BANK, false),
            1,
            "{solid:?} dropped"
        );
        assert_eq!(pieces_of(solid, 0.0, true), 2, "{solid:?} blasted");
    }
}

/// The beam comes down with its frame: off its axle, until its pans are on the
/// ground. A pan stands there on its broad floor and props up its end of the
/// beam, so how much lower it comes to lie is up to which pans are knocked
/// over.
#[test]
fn it_falls_when_a_column_goes() {
    /// More than the axle gives before it lets go, and less than the pans have
    /// to fall, one of which may land on a stone.
    const FALLEN: f32 = 0.5 * scales::CLEARANCE;
    let mut scales = Scales::with_the_cylinder();
    scales.run(1.0);
    let (hung_at, _) = scales.beam_at();
    for _ in 0..3 {
        scales.grenade(Point3::new(0.6, 1.0, 1.6));
        scales.run(1.0);
    }
    scales.run(5.0);
    let (up, _) = scales.beam_at();
    let hung = scales
        .world
        .read_storage::<Hanging>()
        .contains(scales.beam());
    assert!(
        !hung && hung_at - up > FALLEN,
        "the beam is {up} m up, from {hung_at}, hung: {hung}"
    );
}
