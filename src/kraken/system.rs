//! The kraken in the world: whom it finds, what it does to them, and its arm
//! as drawn.

use nalgebra::Point3;
use specs::{Entities, Join, LendJoin, Read, ReadStorage, System, Write, WriteStorage};

use super::arm::girth_at;
use super::centreline::Knot;
use super::component::{Kraken, Sighting, Splash};
use super::hunt::Phase;
use super::quarry::Quarry;
use super::rig::ArmRig;
use super::sea_edge::SeaEdge;
use crate::character::{CharacterIntent, Dragged, Grounding, Immersion};
use crate::components::{Position, ProceduralMesh, RigidBodyComponent};
use crate::debug::DebugLog;
use crate::particles::ParticleEmitter;
use crate::player::Player;
use crate::systems::{LevelRestart, PhysicsResource};
use crate::time::Time;
use crate::water::coupling::{Disturbance, Disturbances};
use crate::water::WaterWorld;

/// The size and speed of a splash's drops, as a share of a body's splash.
const SPLASH_SCALE: f32 = 0.7;

/// How hard the arm stirs the water where it stands in it, m/s, and how far
/// round it, as a share of its girth.
const STIRS: f32 = 0.25;
const STIRS_WITHIN: f32 = 1.8;

/// Hunts the player who swims out to the edge of the sea, pulls them under,
/// and has the level begin again once they have drowned.
///
/// Runs before the character's control, which then treads water for whoever
/// is held, and before the physics step, which carries them under.
pub struct KrakenSystem;

impl<'a> System<'a> for KrakenSystem {
    type SystemData = (
        Entities<'a>,
        Read<'a, Time>,
        Option<Read<'a, WaterWorld>>,
        Write<'a, PhysicsResource>,
        Write<'a, LevelRestart>,
        Write<'a, DebugLog>,
        ReadStorage<'a, Player>,
        ReadStorage<'a, RigidBodyComponent>,
        ReadStorage<'a, Immersion>,
        ReadStorage<'a, Grounding>,
        WriteStorage<'a, Kraken>,
        WriteStorage<'a, CharacterIntent>,
        WriteStorage<'a, Dragged>,
        WriteStorage<'a, Position>,
        WriteStorage<'a, ParticleEmitter>,
    );

    fn run(
        &mut self,
        (
            entities,
            time,
            water,
            mut physics,
            mut restart,
            mut log,
            players,
            bodies,
            immersions,
            groundings,
            mut krakens,
            mut intents,
            mut dragged,
            mut positions,
            mut emitters,
        ): Self::SystemData,
    ) {
        let Some(water) = water else {
            return;
        };
        let dt = time.delta_seconds();
        let mut splashes: Vec<Splash> = Vec::new();

        for kraken in (&mut krakens).join() {
            if kraken.edge.is_none() {
                kraken.edge = SeaEdge::of(water.field());
            }
            let Some(edge) = kraken.edge else {
                continue;
            };
            let striking = kraken.hunt.phase == Phase::Striking;
            let sighted = (
                &entities,
                &players,
                &bodies,
                &positions,
                &immersions,
                (&groundings).maybe(),
            )
                .join()
                .find_map(|(entity, _, body, position, immersion, grounding)| {
                    // A leap out of the water does not save them from a strike.
                    let leaping = striking && !grounding.is_some_and(|on| on.is_grounded);
                    let quarry = Quarry::in_water(
                        Point3::from(position.0),
                        immersion.water.as_ref()?,
                        leaping,
                        &edge,
                        &kraken.config,
                    )?;
                    Some(Sighting {
                        entity,
                        body: body.0,
                        quarry,
                    })
                });

            splashes.extend(kraken.hunt(dt, sighted.as_ref(), &edge));
            if log.is_recording() {
                log.add("Kraken/Hunt", format!("{:?}", kraken.hunt));
            }
            let held = kraken.hold(dt, sighted.as_ref(), &mut physics.world);
            let Some((victim, splash)) = held else {
                continue;
            };
            splashes.extend(splash);
            // They can do nothing but tread water, upright in its coils.
            if let Some(intent) = intents.get_mut(victim) {
                *intent = CharacterIntent::default();
            }
            let _ = dragged.insert(victim, Dragged { by: kraken.mouth });
            restart.requested |= kraken.has_drowned_them();
        }

        for Splash { at, drops } in splashes {
            let emitter = ParticleEmitter::water_splash()
                .with_burst(drops)
                .with_scale(SPLASH_SCALE);
            entities
                .build_entity()
                .with(Position(at.coords), &mut positions)
                .with(emitter, &mut emitters)
                .build();
        }
    }
}

/// Draws the kraken's arm where its hunt and the last step have it, and stirs
/// the water it stands in.
pub struct KrakenArmSystem;

impl<'a> System<'a> for KrakenArmSystem {
    type SystemData = (
        Entities<'a>,
        Option<Write<'a, WaterWorld>>,
        WriteStorage<'a, Kraken>,
        ReadStorage<'a, ArmRig>,
        WriteStorage<'a, Position>,
        WriteStorage<'a, ProceduralMesh>,
    );

    fn run(
        &mut self,
        (entities, mut water, mut krakens, rigs, mut positions, mut meshes): Self::SystemData,
    ) {
        let mut stirred = Disturbances::default();
        for (entity, kraken, rig, mesh) in (&entities, &mut krakens, &rigs, &mut meshes).join() {
            if kraken.hunt.risen <= 0.0 {
                mesh.primitives.clear();
                continue;
            }
            if let Some(at) = kraken.quarry.and_then(|quarry| positions.get(quarry)) {
                kraken.quarry_at = Point3::from(at.0);
            }
            if let Some(position) = positions.get_mut(entity) {
                position.0 = kraken.mouth.coords;
            }
            let knots = kraken.centreline();
            rig.bend(&knots, kraken.mouth, &mut mesh.primitives);
            stirred.pending.extend(stirring(&knots, kraken.mouth.y));
        }
        if let Some(water) = water.as_mut().filter(|_| !stirred.pending.is_empty()) {
            water.apply(&stirred);
        }
    }
}

/// How an arm along `knots` stirs the water wherever it goes through its
/// surface, at `level`.
fn stirring(
    knots: &[Knot],
    level: f32,
) -> impl Iterator<Item = (Point3<f32>, f32, Disturbance)> + '_ {
    let last = (knots.len() - 1) as f32;
    knots
        .windows(2)
        .enumerate()
        .filter(move |(_, pair)| (pair[0].at.y > level) != (pair[1].at.y > level))
        .map(move |(index, pair)| {
            let at = Point3::new(pair[0].at.x, level, pair[0].at.z);
            let within = STIRS_WITHIN * girth_at(index as f32 / last);
            (at, within, Disturbance::Velocity(-STIRS))
        })
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector3;
    use specs::{Builder, Entity, RunNow, World, WorldExt};

    use super::*;
    use crate::app::world_builder::WorldBuilder;
    use crate::character::ImmersionSystem;
    use crate::debug::DebugLines;
    use crate::kraken::testing::{square_of_sea, HALF_WIDTH};
    use crate::kraken::KrakenConfig;
    use crate::physics::bench_harness::geometry::EmptyGeometry;
    use crate::physics::{ColliderDesc, RigidBodyDesc, SequentialStepper, Stepper};

    const DT: f32 = 1.0 / 60.0;
    /// Seconds in which it has risen, struck and drowned somebody.
    const LONG_ENOUGH: f32 = 8.0;

    /// A sea `depth` m deep, its kraken, and a player swimming by its edge.
    fn sea(depth: f32) -> (World, Entity, Entity) {
        let mut world = WorldBuilder::new()
            .with_default_resources()
            .build()
            .expect("a world with no device attached builds infallibly");
        world.register::<Kraken>();
        world.insert(Time::fixed(DT));
        world.insert(square_of_sea(depth));
        let kraken = world.create_entity().with(Kraken::default()).build();
        let at = Point3::new(HALF_WIDTH - 3.0, -0.1, 0.0);
        let body = {
            let physics = &mut world.write_resource::<PhysicsResource>().world;
            let body = physics.create_body(RigidBodyDesc::dynamic().position(at));
            physics.attach_collider(body, ColliderDesc::capsule(0.5, 0.25).density(985.0));
            body
        };
        let player = world
            .create_entity()
            .with(Player)
            .with(Position(at.coords))
            .with(RigidBodyComponent(body))
            .with(CharacterIntent::default())
            .with(Immersion::default())
            .with(Grounding::default())
            .build();
        (world, kraken, player)
    }

    /// Put the player at `height` over the sea, at rest.
    fn lift(world: &World, player: Entity, height: f32) {
        let body = world
            .read_storage::<RigidBodyComponent>()
            .get(player)
            .unwrap()
            .0;
        let mut physics = world.write_resource::<PhysicsResource>();
        let body = physics.world.body_mut(body).unwrap();
        let at = body.position();
        body.set_position(Point3::new(at.x, height, at.z));
        body.set_linear_velocity(Vector3::zeros());
        let mut positions = world.write_storage::<Position>();
        positions.get_mut(player).unwrap().0.y = height;
    }

    /// A frame, in which the player means to swim on and jump.
    fn frame(world: &mut World, player: Entity) {
        ImmersionSystem.run_now(world);
        if let Some(intent) = world.write_storage::<CharacterIntent>().get_mut(player) {
            intent.direction = Vector3::x();
            intent.jump = true;
        }
        KrakenSystem.run_now(world);
        world.maintain();
        let mut physics = world.write_resource::<PhysicsResource>();
        SequentialStepper::new(1.0 / 240.0, 12).step(
            &mut physics.world,
            DT,
            &EmptyGeometry,
            &[],
            &[],
            &mut DebugLines::default(),
        );
        let bodies = world.read_storage::<RigidBodyComponent>();
        for (position, body) in (&mut world.write_storage::<Position>(), &bodies).join() {
            if let Some(body) = physics.world.body(body.0) {
                position.0 = body.position().coords;
            }
        }
    }

    fn phase(world: &World, kraken: Entity) -> Phase {
        world
            .read_storage::<Kraken>()
            .get(kraken)
            .unwrap()
            .hunt
            .phase
    }

    fn restarts(world: &World) -> bool {
        world.read_resource::<LevelRestart>().requested
    }

    /// Frames with the player kept at `height` until it is about `wanted`.
    fn until(
        world: &mut World,
        (kraken, player): (Entity, Entity),
        height: f32,
        wanted: impl Fn(Phase) -> bool,
    ) {
        for _ in 0..(LONG_ENOUGH / DT) as usize {
            if wanted(phase(world, kraken)) {
                return;
            }
            lift(world, player, height);
            frame(world, player);
        }
        panic!("it never came to it: {:?}", phase(world, kraken));
    }

    fn holds(phase: Phase) -> bool {
        matches!(phase, Phase::Holding(_))
    }

    /// Frames until the level is to begin again; how long that took, s.
    fn until_drowned(world: &mut World, player: Entity) -> f32 {
        for count in 1..(LONG_ENOUGH / DT) as usize {
            frame(world, player);
            if restarts(world) {
                return count as f32 * DT;
            }
        }
        panic!("they never drowned");
    }

    #[test]
    fn a_swimmer_at_the_edge_is_held_pulled_under_and_drowned() {
        let (mut world, kraken, player) = sea(8.0);
        until(&mut world, (kraken, player), -0.1, holds);
        frame(&mut world, player);
        {
            let intents = world.read_storage::<CharacterIntent>();
            let intent = intents.get(player).unwrap();
            assert!(!intent.jump && intent.direction == Vector3::zeros());
        }
        assert!(world.read_storage::<Dragged>().contains(player));
        assert!(!restarts(&world));

        let config = KrakenConfig::default();
        let took = until_drowned(&mut world, player);
        let due = config.squeeze_time + config.plunge_time + config.drown_time;
        assert!((took - due).abs() < 0.1, "drowned in {took} s of {due}");
    }

    /// Taken at the top of a leap out of shallow water, they drown under it.
    #[test]
    fn a_leaper_is_taken_and_drowns_under_the_water() {
        let depth = 3.0;
        let (mut world, kraken, player) = sea(depth);
        until(&mut world, (kraken, player), -0.1, |phase| {
            phase == Phase::Striking
        });
        until(&mut world, (kraken, player), 2.5, holds);
        until_drowned(&mut world, player);
        let height = world.read_storage::<Position>().get(player).unwrap().0.y;
        let bottom = -KrakenConfig::default().plunge_in(depth);
        assert!((height - bottom).abs() < 0.1, "drowned at {height} m");
    }

    #[test]
    fn one_who_lands_on_something_is_let_be() {
        let (mut world, kraken, player) = sea(8.0);
        until(&mut world, (kraken, player), -0.1, |phase| {
            phase == Phase::Striking
        });
        lift(&world, player, 1.5);
        (world.write_storage::<Grounding>().get_mut(player).unwrap()).is_grounded = true;
        frame(&mut world, player);
        assert_eq!(phase(&world, kraken), Phase::Watching);
    }

    #[test]
    fn with_its_victim_gone_it_watches_again() {
        let (mut world, kraken, player) = sea(8.0);
        until(&mut world, (kraken, player), -0.1, holds);
        let body = world
            .read_storage::<RigidBodyComponent>()
            .get(player)
            .unwrap()
            .0;
        (world.write_resource::<PhysicsResource>().world).remove_body(body);
        world.delete_entity(player).unwrap();
        for _ in 0..(LONG_ENOUGH / DT) as usize {
            frame(&mut world, player);
            assert_eq!(phase(&world, kraken), Phase::Watching);
        }
        assert!(!restarts(&world));
    }
}
