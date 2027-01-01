//! What comes of a grenade, in a level with a pond: a pit sunk in dry ground,
//! filled to short of its brim, and a puddle beside it, shallower than a grenade
//! is round.

use std::sync::Arc;

use nalgebra::{Point3, Vector3};
use specs::{Join, RunNow, World, WorldExt};

use super::{
    spawn_grenade, GrenadeConfig, GrenadeVisualSystem, LifetimeSystem, Medium, Outcome, Payload,
    ProjectileDetonationSystem,
};
use crate::app::world_builder::WorldBuilder;
use crate::components::ModelInstance;
use crate::explosion::{AftermathSystem, Explosion, ExplosionSystem};
use crate::fizzle::{Fizzle, FizzleSystem};
use crate::level::{resolve_placements, Level};
use crate::level_check::build_terrain;
use crate::model::Model;
use crate::particles::ParticlePool;
use crate::physics::PhysicsImpulseQueue;
use crate::projectile::Grenade;
use crate::systems::{PhysicsResource, PhysicsSyncSystem};
use crate::terrain::TerrainWorld;
use crate::time::Time;
use crate::water::{WaterWorld, GRAVITY};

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
                features: [
                    Plateau(min: (8.0, 8.0), max: (24.0, 24.0), height: 0.0),
                    Plateau(min: (26.0, 12.0), max: (30.0, 20.0), height: 5.5),
                ],
            ),
        )],
        placements: [Root(segment: "main")],
        player_spawn: (4.0, 7.0, 4.0),
        water: Some((bodies: [Pool(seed: (16.0, 16.0), surface_level: 4.0), Pool(seed: (28.0, 16.0), surface_level: 5.65)])),
    )
"#;
/// The pond's still level.
const SURFACE: f32 = 4.0;
/// On the pond's bed, and on the dry ground by it, a grenade's radius up.
const ON_THE_BED: Point3<f32> = Point3::new(16.0, 0.2, 16.0);
const ON_THE_GROUND: Point3<f32> = Point3::new(4.0, 6.2, 16.0);
/// In the air over the puddle.
const OVER_THE_PUDDLE: Point3<f32> = Point3::new(28.1, 6.2, 16.2);

fn pond() -> (TerrainWorld, WaterWorld) {
    let mut level: Level = ron::from_str(LEVEL).expect("the pond level parses");
    level.frames = resolve_placements(&level).expect("its placement resolves");
    let terrain = build_terrain(&level);
    let water = WaterWorld::from_config(level.water.as_ref().unwrap(), &terrain);
    (terrain, water)
}

/// The game's world for the pond, with a grenade of `config` in it, at `at` and
/// moving at `velocity`.
fn world_with(config: &GrenadeConfig, at: Point3<f32>, velocity: Vector3<f32>) -> World {
    let (terrain, water) = pond();
    let mut world = WorldBuilder::new()
        .with_default_resources()
        .build()
        .expect("a world with no device attached builds infallibly");
    world.insert(terrain);
    world.insert(water);
    world.insert(Time::fixed(DT));
    let mut physics = std::mem::take(&mut *world.write_resource::<PhysicsResource>());
    spawn_grenade(
        world.create_entity(),
        &mut physics.world,
        config,
        Arc::new(Model::single_level(Vec::new())),
        at,
        velocity,
    );
    world.insert(physics);
    world
}

/// The world with a grenade carrying `payload` lying at `at`, whose fuse is
/// about to burn down.
fn about_to_go_off(at: Point3<f32>, payload: Payload) -> World {
    let config = GrenadeConfig {
        payload,
        fuse_time: 0.5 * DT,
        ..GrenadeConfig::default()
    };
    world_with(&config, at, Vector3::zeros())
}

/// Throws a grenade straight down from `from`, hard enough to go off as it
/// strikes, and gives where it fizzled and where it blasted, if it did.
fn struck(from: Point3<f32>) -> (Option<Point3<f32>>, Option<Point3<f32>>) {
    let config = GrenadeConfig {
        arm_delay: 0.0,
        ..GrenadeConfig::default()
    };
    let mut world = world_with(
        &config,
        from,
        -Vector3::y() * 2.0 * config.detonation_impact_speed,
    );
    let mut physics = PhysicsSyncSystem::default();
    let frames = (0.5 * config.fuse_time / DT) as usize;
    for _ in 0..frames {
        physics.run_now(&world);
        ProjectileDetonationSystem.run_now(&world);
        world.maintain();
        if world.read_storage::<Grenade>().join().count() == 0 {
            let fizzles = world.read_storage::<Fizzle>();
            let blasts = world.read_storage::<Explosion>();
            let fizzled = fizzles.join().next().map(Fizzle::at);
            let blasted = blasts.join().next().map(|blast| blast.center);
            return (fizzled, blasted);
        }
    }
    panic!("the blow did not set it off");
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

/// A blow is answered by what the grenade's middle is in, and blasts where it
/// struck but fizzles where the grenade was: in a puddle that only wets its underside it still blasts.
#[test]
fn a_blow_is_answered_by_what_the_grenades_middle_is_in() {
    let (fizzled, blasted) = struck(ON_THE_BED + Vector3::y() * 0.3);
    assert_eq!(blasted, None);
    let at = fizzled.expect("a blow under water fizzles");
    assert!(
        (at - ON_THE_BED).norm() < 0.05,
        "it lay on the bed, and fizzled at {at:?}"
    );

    let (_, water) = pond();
    let (fizzled, blasted) = struck(OVER_THE_PUDDLE);
    assert_eq!(fizzled, None);
    let at = blasted.expect("a blow in the puddle blasts");
    assert!(
        water.query().surface_over(at).is_some(),
        "it struck under the puddle's water, and blasted at {at:?}"
    );
}

/// No frame is drawn with neither the grenade in it nor what came of it: it is
/// still there at the end of the frame it is spent in, and gone at the end of
/// the next, which shows the steam.
#[test]
fn a_spent_grenade_is_seen_until_its_fizzle_is() {
    let mut world = about_to_go_off(ON_THE_BED, Payload::default());
    let drawn = |world: &World| {
        let grenades = world.read_storage::<ModelInstance>().join().count();
        (grenades, world.read_resource::<ParticlePool>().count() > 0)
    };
    let frame = |world: &mut World| {
        LifetimeSystem.run_now(world);
        ProjectileDetonationSystem.run_now(world);
        FizzleSystem.run_now(world);
        world.maintain();
        drawn(world)
    };
    assert_eq!(frame(&mut world), (1, false));
    assert_eq!(world.read_storage::<Fizzle>().join().count(), 1);
    assert_eq!(frame(&mut world), (0, true));
    assert_eq!(world.read_storage::<Fizzle>().join().count(), 1);
}

/// In the first frame that shows a fizzle, and for some after, nothing is seen
/// through its steam of a grenade where it lay, from any side.
#[test]
fn steam_hides_where_the_grenade_lay_from_the_first_frame() {
    let radius = GrenadeConfig::default().radius;
    for dt in [1.0 / 144.0, DT, 1.0 / 20.0] {
        let mut fizzle = Fizzle::new(Point3::origin());
        let mut pool = ParticlePool::new(1000);
        let mut rng = rand::thread_rng();
        let mut shown = 0.0;
        while shown < 0.17 {
            fizzle.step(dt, Some(3.0), &mut pool, &mut rng);
            pool.update(dt, GRAVITY);
            shown += dt;
            for view in [Vector3::x(), Vector3::y(), Vector3::z()] {
                for side in [Vector3::x(), Vector3::y(), Vector3::z()] {
                    let edge = side.cross(&view) * radius;
                    let seen = seen_through(&pool, view, edge);
                    assert!(seen < 0.1, "{seen} of it seen at {edge:?}, {shown} s on");
                }
            }
        }
    }
}

/// How much of what is at `point` is seen through `pool` along `view`, by
/// the shader's soft disc (`particle.frag`), its noise left out.
fn seen_through(pool: &ParticlePool, view: Vector3<f32>, point: Vector3<f32>) -> f32 {
    pool.iter()
        .map(|particle| {
            let away = particle.position - point;
            let across = (away - view * away.dot(&view)).norm() / particle.drawn_size();
            let t = ((across - 0.25) / 0.75).clamp(0.0, 1.0);
            1.0 - particle.colour.w * (1.0 - t * t * (3.0 - 2.0 * t))
        })
        .product()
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
