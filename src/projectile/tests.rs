//! What comes of a grenade, in a level with a pond: a pit sunk in dry ground,
//! filled to short of its brim round a sheer pillar, and a dry cavern under it.

use std::sync::Arc;

use nalgebra::{Point3, Vector3};
use specs::{Join, RunNow, World, WorldExt};

use super::{
    spawn_grenade, GrenadeConfig, GrenadeVisualSystem, Medium, Outcome, Payload,
    ProjectileDetonationSystem,
};
use crate::app::world_builder::WorldBuilder;
use crate::explosion::{AftermathSystem, ExplosionSystem};
use crate::fizzle::{Fizzle, FizzleSystem};
use crate::level::{resolve_placements, Level};
use crate::level_check::build_terrain;
use crate::model::Model;
use crate::particles::ParticlePool;
use crate::physics::PhysicsImpulseQueue;
use crate::projectile::Grenade;
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::time::Time;
use crate::water::WaterWorld;

const DT: f32 = 1.0 / 60.0;

const LEVEL: &str = r#"
    Level(
        name: "Pond",
        segments: [(
            name: "main",
            terrain: Terrain(
                voxel_size: 0.5,
                bounds: (min: (0.0, -8.0, 0.0), max: (32.0, 16.0, 32.0)),
                base_height: 6.0,
                material_layers: [(depth: 999.0, material: Sand)],
                features: [Plateau(min: (8.0, 8.0), max: (24.0, 24.0), height: 0.0)],
                volumes: [
                    Platform(center: (16.0, 6.0, 20.0), half_extents: (1.35, 1.35), thickness: 7.0, material: Sand),
                    Tunnel(center: (16.0, 12.0), direction: (1.0, 0.0), length: 10.0, radius: 2.0, depth: -3.0),
                ],
            ),
        )],
        placements: [Root(segment: "main")],
        player_spawn: (4.0, 7.0, 4.0),
        water: Some((bodies: [Pool(seed: (16.0, 16.0), surface_level: 4.0)])),
    )
"#;
/// The pond's still level.
const SURFACE: f32 = 4.0;
/// On the pond's bed, and on the dry ground by it, a grenade's radius up.
const ON_THE_BED: Point3<f32> = Point3::new(16.0, 0.2, 16.0);
const ON_THE_GROUND: Point3<f32> = Point3::new(4.0, 6.2, 16.0);

fn pond() -> (TerrainWorld, WaterWorld) {
    let mut level: Level = ron::from_str(LEVEL).expect("the pond level parses");
    level.frames = resolve_placements(&level).expect("its placement resolves");
    let terrain = build_terrain(&level);
    let water = WaterWorld::from_config(level.water.as_ref().unwrap(), &terrain);
    (terrain, water)
}

/// The game's world for the pond, with a grenade carrying `payload` at `at`
/// whose fuse is about to burn down.
fn about_to_go_off(at: Point3<f32>, payload: Payload) -> World {
    let (terrain, water) = pond();
    let mut world = WorldBuilder::new()
        .with_default_resources()
        .build()
        .expect("a world with no device attached builds infallibly");
    world.insert(terrain);
    world.insert(water);
    world.insert(Time::fixed(DT));
    let config = GrenadeConfig {
        payload,
        fuse_time: 0.5 * DT,
        ..GrenadeConfig::default()
    };
    let mut physics = std::mem::take(&mut *world.write_resource::<PhysicsResource>());
    spawn_grenade(
        world.create_entity(),
        &mut physics.world,
        &config,
        Arc::new(Model::single_level(Vec::new())),
        at,
        Vector3::zeros(),
    );
    world.insert(physics);
    world
}

/// What was left of a grenade once it had gone off.
#[derive(Debug, PartialEq)]
struct Left {
    /// Whether the ground just under it was dug away.
    dug: bool,
    /// Shoves given to bodies.
    shoves: usize,
    /// Whether it was seen to fizzle.
    fizzled: bool,
}

const A_BLAST: Left = Left {
    dug: true,
    shoves: 1,
    fizzled: false,
};
const A_FIZZLE: Left = Left {
    dug: false,
    shoves: 0,
    fizzled: true,
};

/// Lets the grenade at `at` go off, and carries out what comes of it.
fn gone_off(at: Point3<f32>, payload: Payload) -> Left {
    let mut world = about_to_go_off(at, payload);
    let under = at - Vector3::y() * 0.5;
    let is_solid = |world: &World| {
        world
            .read_resource::<TerrainWorld>()
            .is_solid_at(under.x, under.y, under.z)
    };
    assert!(is_solid(&world), "no ground under {at:?}");

    ProjectileDetonationSystem.run_now(&world);
    world.maintain();
    assert_eq!(world.read_storage::<Grenade>().join().count(), 0);
    assert_eq!(
        world
            .read_resource::<PhysicsResource>()
            .world
            .bodies()
            .len(),
        0,
        "its body went on without it"
    );

    let fizzles = world.read_storage::<Fizzle>().join().count();
    ExplosionSystem::default().run_now(&world);
    FizzleSystem.run_now(&world);
    world.write_resource::<TerrainWorld>().update();
    AftermathSystem.run_now(&world);
    let bubbles = world.read_resource::<ParticlePool>().count();
    let shoves = world
        .write_resource::<PhysicsImpulseQueue>()
        .drain()
        .count();
    Left {
        dug: !is_solid(&world),
        shoves,
        fizzled: fizzles == 1 && bubbles > 0,
    }
}

#[test]
fn a_grenade_blasts_on_dry_ground_and_fizzles_under_water() {
    assert_eq!(gone_off(ON_THE_GROUND, Payload::default()), A_BLAST);
    assert_eq!(gone_off(ON_THE_BED, Payload::default()), A_FIZZLE);
}

/// A lit fuse bubbles under water whatever the grenade will come to, and on
/// dry ground sheds nothing as it lies.
#[test]
fn a_fuse_burning_under_water_is_seen_by_its_bubbles() {
    let works_under_water = Payload {
        in_water: Outcome::Blast,
        ..Payload::default()
    };
    let bubbles = |at, payload| {
        let mut world = about_to_go_off(at, payload);
        world.insert(Time::fixed(0.5));
        GrenadeVisualSystem::default().run_now(&world);
        let count = world.read_resource::<ParticlePool>().count();
        count
    };
    assert!(bubbles(ON_THE_BED, Payload::default()) > 0);
    assert!(bubbles(ON_THE_BED, works_under_water) > 0);
    assert_eq!(bubbles(ON_THE_GROUND, Payload::default()), 0);
}

/// What comes of it is the payload's to say, and nothing else's.
#[test]
fn a_grenade_that_works_under_water_is_only_another_payload() {
    let depth_charge = Payload {
        in_air: Outcome::Fizzle,
        in_water: Outcome::Blast,
    };
    assert_eq!(gone_off(ON_THE_GROUND, depth_charge), A_FIZZLE);
    assert_eq!(gone_off(ON_THE_BED, depth_charge), A_BLAST);
}

#[test]
fn it_is_under_water_below_the_surface_and_not_above_it() {
    let (_, water) = pond();
    let medium = |height| Medium::at(Point3::new(16.0, height, 16.0), Some(water.query()));
    assert_eq!(medium(0.2), Medium::Water);
    assert_eq!(medium(SURFACE - 0.05), Medium::Water);
    assert_eq!(medium(SURFACE + 0.05), Medium::Air);
    assert_eq!(Medium::at(ON_THE_GROUND, Some(water.query())), Medium::Air);
    assert_eq!(Medium::at(ON_THE_BED, None), Medium::Air);
}

/// Every point in the open of a slice across the level at `z`, between two
/// heights and two sides, 0.1 m apart.
fn in_the_open(
    terrain: &TerrainWorld,
    z: f32,
    x: [f32; 2],
    y: [f32; 2],
) -> impl Iterator<Item = Point3<f32>> + '_ {
    let steps = |[from, to]: [f32; 2]| {
        (0..((to - from) / 0.1) as usize).map(move |step| from + 0.1 * step as f32)
    };
    steps(x)
        .flat_map(move |x| steps(y).map(move |y| Point3::new(x, y, z)))
        .filter(|at| !terrain.is_mesh_solid_at(at.x, at.y, at.z))
}

/// The water's lattice has one bed and one ceiling for each half metre of
/// ground, and so has points against the pond's pillar in the pillar, and
/// some under the cavern's round roof in the pond.
#[test]
fn against_a_bank_or_a_roof_it_is_in_what_is_round_it() {
    let (terrain, water) = pond();
    let medium = |at| Medium::at(at, Some(water.query()));
    let plainly = |at: Point3<f32>| water.query().sample(at).is_some_and(|w| at.y < w.surface);

    let mut misread = [0, 0];
    for at in in_the_open(&terrain, 20.1, [7.0, 26.0], [0.1, SURFACE - 0.1]) {
        assert_eq!(medium(at), Medium::Water, "in the pond at {at:?}");
        misread[0] += usize::from(!plainly(at));
    }
    for z in [10.3, 10.8, 11.3, 12.1, 13.2] {
        for at in in_the_open(&terrain, z, [12.0, 20.0], [-5.0, -0.5]) {
            assert_eq!(medium(at), Medium::Air, "in the cavern at {at:?}");
            misread[1] += usize::from(plainly(at));
        }
    }
    assert!(
        misread.iter().all(|&points| points > 0),
        "no point here is hard to place: {misread:?}"
    );
}
