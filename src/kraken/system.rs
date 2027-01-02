//! The kraken in the world: whom it is after, what it does to them, and its
//! arm as drawn.

use nalgebra::Point3;
use specs::{
    Component, DenseVecStorage, Entities, Entity, Join, LendJoin, Read, ReadStorage, System, Write,
    WriteStorage,
};

use super::centreline::{Knot, Reach};
use super::config::KrakenConfig;
use super::grip::Grip;
use super::hunt::{Hunt, Phase};
use super::rig::{girth_at, ArmRig};
use super::sea_edge::{Offing, SeaEdge};
use crate::character::{CharacterIntent, Dragged, Grounding, Immersion};
use crate::components::{Position, ProceduralMesh, RigidBodyComponent};
use crate::debug::DebugLog;
use crate::particles::ParticleEmitter;
use crate::player::Player;
use crate::systems::{LevelRestart, PhysicsResource};
use crate::time::Time;
use crate::water::coupling::{Disturbance, Disturbances};
use crate::water::WaterWorld;

/// How far over the sea's level a swimmer's centre may bob and still be in
/// the water, m.
const BOBS: f32 = 0.3;

/// How quickly it follows its quarry along the edge, 1/s.
const FOLLOWS: f32 = 2.0;

/// Splashes as it breaks the surface, as it takes hold and as it pulls them
/// under: how many drops each throws, and their size and speed as a share of
/// a body's splash.
const BREACH_SPLASH: u32 = 90;
const SNATCH_SPLASH: u32 = 50;
const PLUNGE_SPLASH: u32 = 80;
const SPLASH_SCALE: f32 = 0.7;

/// How hard the arm stirs the water where it stands in it, m/s, and how far
/// round it, as a share of its girth.
const STIRS: f32 = 0.25;
const STIRS_WITHIN: f32 = 1.8;

/// The kraken of a level's sea.
#[derive(Component, Debug, Default)]
#[storage(DenseVecStorage)]
pub struct Kraken {
    pub config: KrakenConfig,
    hunt: Hunt,
    /// The edge it keeps, found the first time it looks.
    edge: Option<SeaEdge>,
    /// Whom it is after or holds.
    quarry: Option<Entity>,
    /// Where they last were.
    quarry_at: Point3<f32>,
    grip: Option<Grip>,
    /// Where its arm comes up, at the sea's level.
    mouth: Point3<f32>,
    /// Seconds it has lived, for its sway.
    clock: f32,
}

/// Somebody it could take.
#[derive(Clone, Copy)]
struct Quarry {
    at: Point3<f32>,
    offing: Offing,
    /// How deep the water they are in is, m.
    depth: f32,
}

impl Kraken {
    /// Come up beyond the edge from `quarry`, following them along it while
    /// the arm is up.
    fn come_up_for(&mut self, quarry: &Quarry, level: f32, dt: f32) {
        let beyond = quarry.offing.distance + self.config.stands_off;
        let mut there = quarry.at + quarry.offing.outward * beyond;
        there.y = level;
        let share = if self.hunt.risen > 0.0 {
            1.0 - (-FOLLOWS * dt).exp()
        } else {
            1.0
        };
        self.mouth += (there - self.mouth) * share;
    }

    /// Where its arm lies now.
    fn centreline(&self) -> Vec<Knot> {
        Reach {
            mouth: self.mouth,
            quarry: self.quarry_at,
            risen: self.hunt.risen,
            struck: self.hunt.struck,
            clock: self.clock,
        }
        .centreline()
    }
}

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
        let mut splashes: Vec<(Point3<f32>, u32)> = Vec::new();

        for kraken in (&mut krakens).join() {
            let config = kraken.config;
            if kraken.edge.is_none() {
                kraken.edge = SeaEdge::of(water.field());
            }
            let Some(edge) = kraken.edge else {
                continue;
            };
            let striking = kraken.hunt.phase == Phase::Striking;
            let found = (
                &entities,
                &players,
                &bodies,
                &positions,
                &immersions,
                (&groundings).maybe(),
            )
                .join()
                .find_map(|(entity, _, body, position, immersion, grounding)| {
                    let at = Point3::from(position.0);
                    let water = immersion.water?;
                    // A leap out of the water does not save them from a strike.
                    let leaping = striking && !grounding.is_some_and(|on| on.is_grounded);
                    let takes = water.depth() >= config.least_depth
                        && (water.below_level(at.y) > -BOBS || leaping);
                    let quarry = Quarry {
                        at,
                        offing: edge.offing(at)?,
                        depth: water.depth(),
                    };
                    takes.then_some((entity, body.0, quarry))
                });

            let at_surface = |at: Point3<f32>| Point3::new(at.x, edge.level(), at.z);
            kraken.clock += dt;
            let before = kraken.hunt;
            if before.phase == Phase::Watching {
                if let Some((entity, _, quarry)) = &found {
                    kraken.quarry = Some(*entity);
                    kraken.come_up_for(quarry, edge.level(), dt);
                }
            }
            let offing = found.map(|(_, _, quarry)| quarry.offing.distance);
            kraken.hunt.advance(dt, offing, &config);
            if before.risen == 0.0 && kraken.hunt.risen > 0.0 {
                splashes.push((kraken.mouth, BREACH_SPLASH));
            }

            let Phase::Holding(held) = kraken.hunt.phase else {
                continue;
            };
            if let (None, Some((entity, body, quarry))) = (&kraken.grip, found) {
                let plunge = config.plunge_in(quarry.depth);
                kraken.grip = Grip::take(&mut physics.world, body, plunge);
                kraken.quarry = Some(entity);
                splashes.push((at_surface(quarry.at), SNATCH_SPLASH));
            }
            let carried = kraken
                .grip
                .as_mut()
                .and_then(|grip| grip.carry(dt, held, &config, &mut physics.world));
            let Some((victim, ())) = kraken.quarry.zip(carried) else {
                if let Some(grip) = kraken.grip.take() {
                    grip.release(&mut physics.world);
                }
                kraken.hunt.let_go();
                continue;
            };
            if (held - dt..held).contains(&config.squeeze_time) {
                splashes.push((at_surface(kraken.quarry_at), PLUNGE_SPLASH));
            }
            // They can do nothing but tread water, upright in its coils.
            if let Some(intent) = intents.get_mut(victim) {
                *intent = CharacterIntent::default();
            }
            let _ = dragged.insert(victim, Dragged { by: kraken.mouth });
            restart.requested |= kraken.hunt.has_drowned(&config);
        }

        if log.is_recording() {
            for kraken in krakens.join() {
                log.add("Kraken/Hunt", format!("{:?}", kraken.hunt));
            }
        }
        for (at, drops) in splashes {
            entities
                .build_entity()
                .with(Position(at.coords), &mut positions)
                .with(
                    ParticleEmitter::water_splash()
                        .with_burst(drops)
                        .with_scale(SPLASH_SCALE),
                    &mut emitters,
                )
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
