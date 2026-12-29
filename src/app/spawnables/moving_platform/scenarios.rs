//! A deck knocked and turned about, under the systems that drive it in play.

use nalgebra::{Point3, UnitQuaternion, Vector3};
use specs::{RunNow, World, WorldExt};

use super::MovingPlatformDef;
use crate::app::spawnables::Spawnable;
use crate::app::world_builder::WorldBuilder;
use crate::components::RigidBodyComponent;
use crate::explosion::Explosion;
use crate::level::loader::parse_level;
use crate::level_check::build_terrain;
use crate::physics::{ColliderDesc, RigidBodyDesc, RigidBodyHandle};
use crate::platform::MovingPlatformSystem;
use crate::rendering::material::MaterialId;
use crate::systems::{PhysicsResource, PhysicsSyncSystem};
use crate::terrain::TerrainWorld;
use crate::time::Time;

const DT: f32 = 1.0 / 60.0;

/// A deck patrolling through open air, and what
/// drives it in play.
struct Patrol {
    world: World,
    physics: PhysicsSyncSystem,
    deck: RigidBodyHandle,
    /// How far its sides are from its centre, m.
    half: f32,
}

/// Physics steps only over some terrain; this is out of the deck's way.
fn ground_far_below() -> TerrainWorld {
    let level = parse_level(
        r#"Level(
            name: "far below",
            segments: [(
                name: "main",
                terrain: Terrain(
                    voxel_size: 1.0,
                    bounds: (min: (-8.0, -8.0, -8.0), max: (8.0, 8.0, 8.0)),
                    base_height: -4.0,
                    features: [],
                ),
            )],
            placements: [Root(segment: "main")],
            player_spawn: (0.0, 0.0, 0.0),
        )"#,
    )
    .expect("the level parses");
    build_terrain(&level)
}

impl Patrol {
    /// A square deck reaching `half` out from its centre, bound for +Z at
    /// 3 m/s, for a stop 40 m on.
    fn new(half: f32) -> Self {
        let def: MovingPlatformDef = ron::from_str(&format!(
            "(waypoints: [(0.0, 10.0, 0.0), (0.0, 10.0, 40.0)], \
              half_extents: ({half:?}, 0.15, {half:?}), speed: 3.0, density: 300.0)",
        ))
        .expect("the platform should parse");
        let mut world = WorldBuilder::new()
            .with_default_resources()
            .build()
            .expect("a world with no device attached builds infallibly");
        world.insert(Time::fixed(DT));
        world.insert(ground_far_below());
        let entity = def.spawn(&mut world, &[MaterialId(0)])[0];
        let deck = world
            .read_storage::<RigidBodyComponent>()
            .get(entity)
            .unwrap()
            .0;
        Self {
            world,
            physics: PhysicsSyncSystem::default(),
            deck,
            half,
        }
    }

    /// A wall across its way, its face `z` along.
    fn wall(self, z: f32) -> Self {
        {
            let mut physics = self.world.write_resource::<PhysicsResource>();
            let wall =
                physics
                    .world
                    .create_body(RigidBodyDesc::static_body().position(Point3::new(
                        0.0,
                        10.0,
                        z + 1.0,
                    )));
            physics.world.attach_collider(
                wall,
                ColliderDesc::box_shape(Vector3::new(6.0, 3.0, 1.0)).friction(0.8),
            );
        }
        self
    }

    fn run(&mut self, seconds: f32) {
        for _ in 0..(seconds / DT).round() as usize {
            MovingPlatformSystem.run_now(&self.world);
            self.physics.run_now(&self.world);
        }
    }

    /// Set it down turned, where it is.
    fn set_turned(&mut self, degrees: f32) {
        let mut physics = self.world.write_resource::<PhysicsResource>();
        let deck = physics.world.body_mut(self.deck).unwrap();
        deck.set_rotation(UnitQuaternion::from_axis_angle(
            &Vector3::y_axis(),
            degrees.to_radians(),
        ));
    }

    /// A point of its rim, `across` and `along` in half its size from its
    /// centre.
    fn rim(&self, across: f32, along: f32) -> Point3<f32> {
        let physics = self.world.read_resource::<PhysicsResource>();
        let deck = physics.world.body(self.deck).unwrap();
        deck.position() + deck.rotation() * Vector3::new(across, 0.0, along) * self.half
    }

    /// The furthest it turns from its heading over the next `seconds`,
    /// degrees.
    fn furthest_off(&mut self, seconds: f32) -> f32 {
        let frames = (seconds / DT).round() as usize;
        (0..frames).fold(0.0, |furthest: f32, _| {
            self.run(DT);
            furthest.max(self.off_heading().abs())
        })
    }

    /// How far it is turned from the heading it was built with, degrees.
    fn off_heading(&self) -> f32 {
        let physics = self.world.read_resource::<PhysicsResource>();
        let nose = physics.world.body(self.deck).unwrap().rotation() * Vector3::z();
        nose.x.atan2(nose.z).to_degrees()
    }

    fn z(&self) -> f32 {
        let physics = self.world.read_resource::<PhysicsResource>();
        physics.world.body(self.deck).unwrap().position().z
    }
}

/// A grenade beside it pushes a deck along and hardly spins it: what turns a
/// deck is a corner that catches on something as it is pushed.
#[test]
fn a_grenade_beside_it_pushes_a_deck_and_does_not_turn_it() {
    let mut patrol = Patrol::new(1.5);
    patrol.run(1.0);
    let beside = patrol.rim(1.0, 0.5) + Vector3::new(0.0, 0.4, 0.0);
    let pushed = {
        let mut physics = patrol.world.write_resource::<PhysicsResource>();
        let blast = Explosion::new(beside).physics_impulse();
        assert!(
            physics.world.apply_blast(patrol.deck, &blast),
            "it is in reach"
        );
        let deck = physics.world.body(patrol.deck).unwrap();
        deck.linear_velocity().x.abs()
    };
    assert!(pushed > 2.0, "it was pushed at {pushed} m/s");
    let furthest = patrol.furthest_off(1.0);
    assert!(furthest < 0.1, "it turned {furthest} degrees");
}

/// A blow at its corner that sets it spinning at 3 rad/s, which nothing in
/// the game does: its motor stops it within a few degrees, and turns it back.
#[test]
fn a_blow_off_its_centre_turns_a_deck_a_few_degrees() {
    const SPIN: f32 = 3.0;
    let mut patrol = Patrol::new(1.5);
    patrol.run(1.0);
    let corner = patrol.rim(1.0, 1.0);
    {
        let mut physics = patrol.world.write_resource::<PhysicsResource>();
        let mass = physics.world.body(patrol.deck).unwrap().mass();
        // Along the deck at a corner, so with a lever of `half`; the inertia
        // about its up axis is that of a square plate.
        let blow = SPIN * mass * 2.0 * patrol.half.powi(2) / 3.0 / patrol.half;
        physics
            .world
            .apply_impulse_at_point(patrol.deck, Vector3::z() * blow, corner);
    }
    let furthest = patrol.furthest_off(1.0);
    assert!(
        (2.0..6.0).contains(&furthest),
        "it turned {furthest} degrees"
    );
    patrol.run(3.0);
    let off = patrol.off_heading();
    assert!(off.abs() < 0.5, "still {off} off");
}

#[test]
fn a_deck_that_lies_turned_comes_round_to_its_heading_as_it_goes() {
    for turned in [45.0, -80.0, 170.0] {
        let mut patrol = Patrol::new(1.5);
        patrol.run(1.0);
        patrol.set_turned(turned);
        patrol.run(0.5);
        let soon = patrol.off_heading();
        assert!(
            soon.abs() > 0.6 * turned.abs(),
            "{turned}: it snaps back, {soon} by 0.5 s"
        );
        patrol.run(8.5);
        let off = patrol.off_heading();
        assert!(off.abs() < 1.0, "{turned}: still {off} off");
    }
}

/// Held against a stop by its motor, a corner of it digs in: it must come
/// square all the same, whatever its size, and stay there. The contact gives a
/// little under the push, which leaves a small deck about a degree off.
#[test]
fn a_deck_that_lies_turned_against_a_stop_comes_to_rest_square_to_it() {
    const WALL: f32 = 8.0;
    for half in [1.0, 1.5, 2.3] {
        for turned in [10.0, 45.0, -45.0, 60.0] {
            let mut patrol = Patrol::new(half).wall(WALL);
            patrol.run(4.0);
            patrol.set_turned(turned);
            patrol.run(6.0);
            let (off, z) = (patrol.off_heading(), patrol.z());
            assert!(off.abs() < 1.5, "{half}, {turned}: still {off} off, at {z}");
            assert!(
                (z - (WALL - half)).abs() < 0.1,
                "{half}, {turned}: it rests at {z}"
            );
        }
    }
}
