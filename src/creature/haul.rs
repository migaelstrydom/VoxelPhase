//! A bite that hangs on, and hauls whom it caught to the water.
//!
//! ```text
//!   PunchSystem ─MeleeAttack::landed─▶ bite: a joint from the mouth
//!                                      to its victim's shoulders
//!                                          │
//!            ┌─────────── each frame ──────┴───────────┐
//!            ▼                                         ▼
//!   CharacterIntent of the hauler:            Dragged on the victim: their
//!   to the nearest water it can walk or       feet slide, unless they push;
//!   plunge into, or back from where the       each jump is a tug (`hold`)
//!   victim was going, slower the harder
//!   the joint is pulled, facing them
//! ```
//!
//! What it bears is read from the joint: the harder that is pulled, the
//! slower it goes, until it stands, and past that its teeth slip. So a
//! victim's legs, a wall in the way and a slope are all weighed by the
//! physics alone.
//!
//! It lets go when its victim has tugged enough, when it tires, when it is
//! knocked down or dies, and of a victim who is knocked down. Then it rests
//! before it strikes again.

use std::f32::consts::TAU;

use nalgebra::{Isometry3, Point3, Vector3};
use specs::{
    Component, DenseVecStorage, Entities, Entity, Join, LendJoin, Read, ReadStorage, System, Write,
    WriteStorage,
};

use super::edges::{Ground, KeepsOffEdges, Step};
use super::hold::Hold;
use super::melee::MeleeAttack;
use super::perception::Perception;
use super::steering;
use crate::character::{CharacterIntent, CharacterState, Dragged};
use crate::components::RigidBodyComponent;
use crate::damage::Dead;
use crate::debug::DebugLog;
use crate::physics::bench_harness::geometry::EmptyGeometry;
use crate::physics::{
    CastObstacles, ConstraintKind, PhysicsWorld, RigidBodyHandle, SphereCast, StaticGeometry,
};
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::time::Time;
use crate::utils::math::smoothstep;
use crate::water::{WaterQuery, WaterWorld};

/// How far above its victim's centre it holds them, m: by the shoulders.
const HOLDS_AT: f32 = 0.2;

/// How far from the middle of its victim, m, its teeth are in them.
const TEETH_AT: f32 = 0.17;

/// How far off it looks for water, m, and in how many ways round it.
const LOOKS_FOR_WATER: f32 = 24.0;
const WAYS_ROUND: usize = 24;

/// Water this deep, m, is what it hauls to: over the depth a body can stand
/// in.
const DEEP: f32 = 1.0;

/// How near it comes to where it hauls to, m, before it only goes on the way
/// it was going.
const THERE: f32 = 1.0;

/// What a way to the water must be clear for: a ball this wide, m, carried
/// this high over the ground.
const PASSES: f32 = 0.2;
const CARRIED_AT: f32 = 0.6;

/// Seconds a tug, or the bite itself, halts it for before it pulls in full
/// again.
const FALTERS: f32 = 0.45;

/// How fast it turns with somebody in its teeth, rad/s: they swing round it
/// at a run at most.
const SWINGS: f32 = 3.0;

/// How fast it feels a change in what pulls at it, 1/s: the knocks of a step
/// or a landing are over before it does.
const FEELS: f32 = 10.0;

/// How hard its neck, bent up or down, resists, N for each m/s it goes at,
/// the fastest that is, m/s, and how quickly it comes to that, 1/s: its mouth
/// goes with what it holds over uneven ground, and lifts and presses it
/// little.
const NECK_RESISTS: f32 = 600.0;
const NECK_SPEED: f32 = 2.5;
const NECK_GIVES: f32 = 6.0;

/// How a creature hauls what it bites.
#[derive(Clone, Copy, Debug)]
pub struct HaulConfig {
    /// Where its mouth has them, from its body's centre, m: +z ahead of it.
    pub mouth: Vector3<f32>,
    /// How far up or down its neck reaches from there, m.
    pub neck: f32,
    /// How hard it can pull, N: borne down by as much, it gets no further.
    pub pull: f32,
    /// How hard a pull its teeth slip at, N.
    pub slips_at: f32,
    /// How fast it goes with nothing pulling back, as a share of its walk.
    pub pace: f32,
    /// Seconds it hangs on at most.
    pub tires_after: f32,
    /// How many tugs break its hold: the last one gets away.
    pub tugs_to_free: u32,
    /// Seconds after it lets go before it strikes again.
    pub rest: f32,
}

impl HaulConfig {
    /// How fast it goes with `load` N pulling back, `since_tug` seconds
    /// after the last tug, as a share of its walk.
    fn pace_at(&self, load: f32, since_tug: f32) -> f32 {
        let spare = (1.0 - load / self.pull).max(0.0);
        self.pace * spare * smoothstep(0.0, FALTERS, since_tug)
    }

    /// The height of its mouth over its centre when what it holds is
    /// `height` over it: as near as its neck reaches.
    fn mouth_height(&self, height: f32) -> f32 {
        height.clamp(self.mouth.y - self.neck, self.mouth.y + self.neck)
    }

    /// The joint its mouth holds `victim` by, from the body `hauler`.
    fn joint(
        &self,
        world: &PhysicsWorld,
        hauler: RigidBodyHandle,
        victim: RigidBodyHandle,
    ) -> Option<ConstraintKind> {
        let held = Vector3::y() * HOLDS_AT;
        let height = world.body(victim)?.position().y + held.y - world.body(hauler)?.position().y;
        Some(ConstraintKind::BallJoint {
            body_a: Some(hauler),
            body_b: victim,
            local_anchor_a: Vector3::new(self.mouth.x, self.mouth_height(height), self.mouth.z),
            anchor_velocity: Vector3::zeros(),
            local_anchor_b: held,
            compliance: 0.0,
            max_impulse: f32::INFINITY,
        })
    }
}

/// Where a creature hauls to.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Bound {
    /// To the water here, or under here.
    Water(Point3<f32>),
    /// That way (level, unit length), for want of any or on into it.
    Away(Vector3<f32>),
}

impl Bound {
    /// Where one at `from` hauls somebody who was going along `going`
    /// (level): to the nearest water it can get to over `ground`, whatever
    /// `victim` is in the way, or back from where they were going; or, if
    /// they stood still, along `back`.
    fn of(
        ground: &Ground,
        from: Point3<f32>,
        victim: RigidBodyHandle,
        going: Vector3<f32>,
        back: Vector3<f32>,
    ) -> Self {
        nearest_water(ground, from, victim).map_or_else(
            || Self::Away(-going.try_normalize(1e-3).unwrap_or(-back)),
            Self::Water,
        )
    }

    /// Where it hauls to from `from`, having gone along `way`: once in the
    /// water, on the same way, further in.
    fn from_here(self, from: Point3<f32>, way: Vector3<f32>) -> Self {
        match self {
            Self::Water(at) if (at - from).xz().norm() <= THERE => Self::Away(way),
            bound => bound,
        }
    }
}

/// The nearest water at least `DEEP` deep that can be walked to from `from`,
/// or plunged into, with nothing but `victim` in the way.
fn nearest_water(
    ground: &Ground,
    from: Point3<f32>,
    victim: RigidBodyHandle,
) -> Option<Point3<f32>> {
    let stands = ground.standing(from)?;
    let mut found: Vec<(f32, Vec<Point3<f32>>)> = (0..WAYS_ROUND)
        .filter_map(|way| {
            let (z, x) = (TAU * way as f32 / WAYS_ROUND as f32).sin_cos();
            let path = path_to_water(ground, from, stands, Vector3::new(x, 0.0, z))?;
            Some(((path.last()? - from).xz().norm(), path))
        })
        .collect();
    found.sort_by(|a, b| a.0.total_cmp(&b.0));
    found
        .into_iter()
        .find(|(_, path)| is_clear(ground, from, path, victim))
        .and_then(|(_, path)| path.last().copied())
}

/// The ground along `way` (level, unit length) from `from`, which stands at
/// `stands`, up to the first water `DEEP` deep.
fn path_to_water(
    ground: &Ground,
    from: Point3<f32>,
    stands: f32,
    way: Vector3<f32>,
) -> Option<Vec<Point3<f32>>> {
    let water = ground.water?;
    let mut path = Vec::new();
    for step in ground.steps(from, stands, way, LOOKS_FOR_WATER) {
        match step {
            Step::Firm(here) => {
                path.push(here);
                let depth = water
                    .sample(here + Vector3::y() * PASSES)
                    .map_or(0.0, |water| water.surface - here.y);
                if depth >= DEEP {
                    return Some(path);
                }
            }
            Step::Plunge(surface) => {
                // Out over it, at the height it goes off at.
                let brow = path.last().map_or(stands, |last| last.y);
                path.push(Point3::new(surface.x, brow, surface.z));
                return Some(path);
            }
            Step::Off => return None,
        }
    }
    None
}

/// Whether nothing stands in the way along `path` from `from` but `victim`.
fn is_clear(
    ground: &Ground,
    from: Point3<f32>,
    path: &[Point3<f32>],
    victim: RigidBodyHandle,
) -> bool {
    let over = |point: &Point3<f32>| point + Vector3::y() * CARRIED_AT;
    let mut origin = from;
    path.iter().map(over).all(|next| {
        let along = next - std::mem::replace(&mut origin, next);
        let cast = SphereCast {
            origin: next - along,
            direction: along.try_normalize(1e-4).unwrap_or_else(Vector3::x),
            length: along.norm(),
            radius: PASSES,
            exclude: &[ground.me, victim],
            solid_bodies: true,
            obstacles: CastObstacles::Everything,
            filter: ground.world.filter_of(ground.me),
        };
        ground.world.cast_sphere(ground.scenery, &cast).is_none()
    })
}

/// A creature in the middle of hauling somebody.
#[derive(Clone, Copy, Debug)]
struct Hauling {
    hold: Hold,
    /// Seconds it has hung on.
    lasted: f32,
    bound: Bound,
    /// The way it last went, and the way it faces (level, unit length).
    way: Vector3<f32>,
    facing: Vector3<f32>,
    /// Where its teeth are in its victim.
    at: Point3<f32>,
    /// How hard the joint has pulled along the ground of late, N.
    load: f32,
    /// How fast its neck is bending up, m/s at the mouth.
    bending: f32,
}

/// A creature whose bite hangs on, and what it has hold of.
#[derive(Component, Clone, Debug)]
#[storage(DenseVecStorage)]
pub struct Haul {
    pub config: HaulConfig,
    hauling: Option<Hauling>,
}

/// What a creature that hangs on to somebody is seen doing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Biting {
    /// Where its teeth are in them, in the world.
    pub at: Point3<f32>,
    /// How hard it is pulling, from 0 to 1: all it can.
    pub strain: f32,
}

impl Haul {
    pub fn new(config: HaulConfig) -> Self {
        Self {
            config,
            hauling: None,
        }
    }

    /// Whom it has hold of.
    pub fn victim(&self) -> Option<Entity> {
        self.hauling.map(|hauling| hauling.hold.victim)
    }

    /// What it is seen doing, while it has hold of somebody.
    pub fn biting(&self) -> Option<Biting> {
        self.hauling.map(|hauling| Biting {
            at: hauling.at,
            strain: (hauling.load / self.config.pull).min(1.0),
        })
    }

    /// Let the mouth of `hauler` go up or down with what it holds, and read
    /// how hard the two of them pull. `false` if the joint or a body of it
    /// is gone.
    fn follow(&mut self, dt: f32, world: &mut PhysicsWorld, hauler: RigidBodyHandle) -> bool {
        let Some(hauling) = &mut self.hauling else {
            return false;
        };
        let bodies = world.body(hauler).zip(world.body(hauling.hold.held()));
        let Some((frame, held)) = bodies.map(|(hauler, held)| {
            let held = held.position() + held.rotation() * Vector3::y() * HOLDS_AT;
            let frame = Isometry3::from_parts(hauler.position().coords.into(), hauler.rotation());
            (frame, held)
        }) else {
            return false;
        };
        let pulled = hauling.hold.pulled(world);
        let Some(ConstraintKind::BallJoint {
            local_anchor_a,
            anchor_velocity,
            ..
        }) = world
            .constraint_mut(hauling.hold.joint())
            .map(|joint| &mut joint.kind)
        else {
            return false;
        };
        let give = (-pulled.y / NECK_RESISTS).clamp(-NECK_SPEED, NECK_SPEED);
        hauling.bending += (give - hauling.bending) * (1.0 - (-NECK_GIVES * dt).exp());
        let height = self
            .config
            .mouth_height(local_anchor_a.y + hauling.bending * dt);
        *anchor_velocity = Vector3::y() * ((height - local_anchor_a.y) / dt.max(1e-4));
        local_anchor_a.y = height;
        hauling.at = held + steering::seek(held, frame.translation.vector.into()) * TEETH_AT;
        hauling.load += (pulled.xz().norm() - hauling.load) * (1.0 - (-FEELS * dt).exp());
        true
    }
}

/// Has creatures hang on to whom they bit, and haul them.
///
/// Runs once the blow of the last step is known to have landed and every
/// creature's own intent is written, which it overrules, and before edges
/// are kept off and anybody's intent is acted on.
pub struct HaulSystem;

impl<'a> System<'a> for HaulSystem {
    type SystemData = (
        Entities<'a>,
        Read<'a, Time>,
        Option<Read<'a, TerrainWorld>>,
        Option<Read<'a, WaterWorld>>,
        ReadStorage<'a, RigidBodyComponent>,
        ReadStorage<'a, CharacterState>,
        ReadStorage<'a, Perception>,
        ReadStorage<'a, Dead>,
        WriteStorage<'a, Haul>,
        WriteStorage<'a, MeleeAttack>,
        WriteStorage<'a, KeepsOffEdges>,
        WriteStorage<'a, CharacterIntent>,
        WriteStorage<'a, Dragged>,
        Write<'a, PhysicsResource>,
        Write<'a, DebugLog>,
    );

    fn run(&mut self, data: Self::SystemData) {
        let (
            entities,
            time,
            terrain,
            water,
            bodies,
            states,
            perceptions,
            deads,
            mut hauls,
            mut attacks,
            mut keepers,
            mut intents,
            mut dragged,
            mut physics,
            mut log,
        ) = data;
        let dt = time.delta_seconds();
        let scenery: &dyn StaticGeometry = match terrain.as_deref() {
            Some(terrain) => terrain,
            None => &EmptyGeometry,
        };
        let water: Option<WaterQuery> = water.as_ref().map(|water| water.query());
        let able = |entity: Entity| {
            entities.is_alive(entity)
                && !deads.contains(entity)
                && states
                    .get(entity)
                    .is_some_and(|state| state.locomotion.in_control())
        };
        let mut taken: Vec<Entity> = hauls.join().filter_map(Haul::victim).collect();
        dragged.clear();

        for (entity, haul, attack, perception, body, mut keeper) in (
            &entities,
            &mut hauls,
            &mut attacks,
            &perceptions,
            &bodies,
            (&mut keepers).maybe(),
        )
            .join()
        {
            let world = &mut physics.world;
            if let Some(victim) = caught(attack, perception, &bodies)
                .filter(|&(victim, _)| haul.hauling.is_none() && !taken.contains(&victim))
                .filter(|&(victim, _)| able(entity) && able(victim))
            {
                haul.hauling = bite(
                    &haul.config,
                    world,
                    scenery,
                    water,
                    keeper.as_deref(),
                    body.0,
                    victim,
                );
                taken.extend(haul.victim());
            }

            let holds = haul.follow(dt, world, body.0);
            let config = haul.config;
            let still_on = haul.hauling.as_mut().is_some_and(|hauling| {
                let victim = hauling.hold.victim;
                hauling.lasted += dt;
                holds
                    && able(entity)
                    && able(victim)
                    && hauling.lasted < config.tires_after
                    && hauling.load < config.slips_at
                    && !hauling.hold.struggle(dt, intents.get_mut(victim), world)
            });
            if let Some(keeper) = &mut keeper {
                keeper.plunges = still_on;
            }
            if !still_on {
                if let Some(hauling) = haul.hauling.take() {
                    hauling.hold.release(world);
                    attack.holds_off = attack.holds_off.max(config.rest);
                }
                continue;
            }
            let Some((hauling, me)) = haul.hauling.as_mut().zip(world.body(body.0)) else {
                continue;
            };
            let from = me.position();
            hauling.bound = hauling.bound.from_here(from, hauling.way);
            hauling.way = match hauling.bound {
                Bound::Water(at) => steering::seek(from, at),
                Bound::Away(way) => way,
            };
            // It goes backwards, and brings them round to trail behind before
            // it goes far.
            hauling.facing = steering::turn(hauling.facing, -hauling.way, SWINGS * dt);
            let trailing = hauling.facing.dot(&-hauling.way).max(0.0);
            let since_tug = hauling.hold.since_tug();
            if let Some(intent) = intents.get_mut(entity) {
                *intent = CharacterIntent {
                    direction: hauling.way * (trailing * config.pace_at(hauling.load, since_tug)),
                    face: Some(hauling.facing),
                    ..CharacterIntent::default()
                };
            }
            let _ = dragged.insert(
                hauling.hold.victim,
                Dragged {
                    by: hauling.at,
                    since_tug,
                },
            );
            log.add(
                format!("Creature/{}/Hauling", entity.id()),
                format!(
                    "{:?} for {:.1} s, pulled at with {:.0} N",
                    hauling.bound, hauling.lasted, hauling.load
                ),
            );
        }
    }
}

/// Whom the last step's blow of `attack` landed on, and their body, if they
/// are whom the striker is after.
fn caught(
    attack: &MeleeAttack,
    perception: &Perception,
    bodies: &ReadStorage<RigidBodyComponent>,
) -> Option<(Entity, RigidBodyHandle)> {
    let target = perception.target?.entity;
    let body = bodies.get(target)?.0;
    (attack.landed == Some(body)).then_some((target, body))
}

/// `hauler` shutting its jaws on `victim`, and choosing where to haul them.
fn bite(
    config: &HaulConfig,
    world: &mut PhysicsWorld,
    scenery: &dyn StaticGeometry,
    water: Option<WaterQuery>,
    keeper: Option<&KeepsOffEdges>,
    hauler: RigidBodyHandle,
    victim: (Entity, RigidBodyHandle),
) -> Option<Hauling> {
    let (me, them) = (world.body(hauler)?, world.body(victim.1)?);
    let (from, at) = (me.position(), them.position());
    let velocity = them.linear_velocity();
    let going = Vector3::new(velocity.x, 0.0, velocity.z);
    let back = steering::seek(at, from);
    let bound = keeper.map_or(Bound::Away(back), |keeper| {
        let ground = keeper.ground(world, scenery, hauler, water);
        Bound::of(&ground, from, victim.1, going, back)
    });
    let joint = config.joint(world, hauler, victim.1)?;
    Some(Hauling {
        hold: Hold::take(world, hauler, victim, joint, config.tugs_to_free),
        lasted: 0.0,
        bound,
        way: back,
        facing: -back,
        at,
        load: 0.0,
        bending: 0.0,
    })
}

#[cfg(test)]
mod tests {
    use specs::{Builder, RunNow, World, WorldExt};

    use super::*;
    use crate::character::locomotion::Down;
    use crate::character::LocomotionState;
    use crate::creature::{PerceivedTarget, Punch, Rush, RushAim};
    use crate::physics::{ColliderDesc, RigidBodyDesc};

    const DT: f32 = 0.05;

    const CONFIG: HaulConfig = HaulConfig {
        mouth: Vector3::new(0.0, 0.0, 0.4),
        neck: 0.3,
        pull: 1000.0,
        slips_at: 2000.0,
        pace: 0.5,
        tires_after: 3.0,
        tugs_to_free: 3,
        rest: 4.0,
    };

    /// A world with nothing in it but time.
    fn empty() -> World {
        let mut world = World::new();
        world.register::<RigidBodyComponent>();
        world.register::<CharacterState>();
        world.register::<Perception>();
        world.register::<Dead>();
        world.register::<Haul>();
        world.register::<MeleeAttack>();
        world.register::<KeepsOffEdges>();
        world.register::<CharacterIntent>();
        world.register::<Dragged>();
        world.insert(Time::fixed(DT));
        world.insert(PhysicsResource::default());
        world.insert(DebugLog::default());
        world
    }

    fn body_at(world: &World, at: Point3<f32>) -> RigidBodyComponent {
        let mut physics = world.write_resource::<PhysicsResource>();
        let body = physics
            .world
            .create_body(RigidBodyDesc::dynamic().position(at));
        physics
            .world
            .attach_collider(body, ColliderDesc::capsule(0.5, 0.25).density(500.0));
        RigidBodyComponent(body)
    }

    /// Somebody standing at the origin.
    fn somebody(world: &mut World) -> Entity {
        let body = body_at(world, Point3::origin());
        world
            .create_entity()
            .with(body)
            .with(CharacterState::default())
            .with(CharacterIntent::default())
            .build()
    }

    /// A creature at `at` whose blow has just landed on `victim`.
    fn biter(world: &mut World, at: Point3<f32>, victim: Entity) -> Entity {
        let body = body_at(world, at);
        let struck = body_of(world, victim);
        let rush = Rush {
            speed: 4.0,
            grip: 20.0,
            carry: 0.8,
            radius: 0.3,
            half_height: 0.3,
            aim: RushAim::Facing,
        };
        let mut attack = MeleeAttack::new(0.0, 1.0, rush, Punch { speed: 0.0 });
        attack.landed = Some(struck);
        world
            .create_entity()
            .with(body)
            .with(CharacterState::default())
            .with(CharacterIntent::default())
            .with(attack)
            .with(Haul::new(CONFIG))
            .with(Perception {
                target: Some(PerceivedTarget {
                    entity: victim,
                    position: Point3::origin(),
                    distance: at.coords.norm(),
                    visible: true,
                    since_seen: 0.0,
                }),
                ..Perception::ground_creature(8.0)
            })
            .build()
    }

    /// Somebody, and a creature a little way along +x with its teeth in them.
    fn caught_somebody() -> (World, Entity, Entity) {
        let mut world = empty();
        let victim = somebody(&mut world);
        let hauler = biter(&mut world, Point3::new(0.55, 0.0, 0.0), victim);
        frame(&world, hauler);
        assert_eq!(victim_of(&world, hauler), Some(victim));
        (world, hauler, victim)
    }

    fn body_of(world: &World, entity: Entity) -> RigidBodyHandle {
        let bodies = world.read_storage::<RigidBodyComponent>();
        bodies.get(entity).unwrap().0
    }

    fn victim_of(world: &World, hauler: Entity) -> Option<Entity> {
        world.read_storage::<Haul>().get(hauler).unwrap().victim()
    }

    /// One frame, in which `hauler` lands no further blow.
    fn frame(world: &World, hauler: Entity) {
        HaulSystem.run_now(world);
        let mut attacks = world.write_storage::<MeleeAttack>();
        attacks.get_mut(hauler).unwrap().landed = None;
    }

    fn jump(world: &World, who: Entity) {
        let mut intents = world.write_storage::<CharacterIntent>();
        intents.get_mut(who).unwrap().jump = true;
    }

    fn knock_down(world: &World, who: Entity) {
        let mut states = world.write_storage::<CharacterState>();
        states.get_mut(who).unwrap().locomotion =
            LocomotionState::Down(Down::knocked(&LocomotionState::default(), 1.0));
    }

    /// Asserts that `hauler` has let `victim` go and rests.
    fn assert_let_go(world: &World, hauler: Entity, victim: Entity, why: &str) {
        assert_eq!(victim_of(world, hauler), None, "{why}");
        assert!(!world.read_storage::<Dragged>().contains(victim), "{why}");
        let attacks = world.read_storage::<MeleeAttack>();
        assert_eq!(attacks.get(hauler).unwrap().holds_off, CONFIG.rest, "{why}");
    }

    #[test]
    fn a_bite_that_lands_hangs_on_and_backs_away_with_them() {
        let (world, hauler, victim) = caught_somebody();
        let backs_away = |world: &World| {
            let intents = world.read_storage::<CharacterIntent>();
            let intent = intents.get(hauler).unwrap();
            (intent.direction, intent.face)
        };
        assert!(backs_away(&world).0.norm() < 0.1, "it falters");
        for _ in 0..12 {
            frame(&world, hauler);
        }
        // Dry land, and they stood still: it goes back where it came from,
        // its face to them.
        let (direction, face) = backs_away(&world);
        assert!((direction - Vector3::x() * CONFIG.pace).norm() < 1e-3);
        assert!((face.unwrap() + Vector3::x()).norm() < 1e-3);
        let dragged = world.read_storage::<Dragged>();
        let by = dragged.get(victim).unwrap().by;
        assert!(by.x > 0.0 && by.coords.norm() < 0.4, "held at {by:?}");
    }

    #[test]
    fn enough_tugs_free_them() {
        let (world, hauler, victim) = caught_somebody();
        for _ in 1..CONFIG.tugs_to_free {
            jump(&world, victim);
            frame(&world, hauler);
            assert_eq!(victim_of(&world, hauler), Some(victim));
        }
        jump(&world, victim);
        frame(&world, hauler);
        assert_let_go(&world, hauler, victim, "tugged free");
        // The jump that freed them is theirs.
        let intents = world.read_storage::<CharacterIntent>();
        assert!(intents.get(victim).unwrap().jump);
    }

    #[test]
    fn it_tires() {
        let (world, hauler, victim) = caught_somebody();
        let frames = (1..200)
            .find(|_| {
                frame(&world, hauler);
                victim_of(&world, hauler).is_none()
            })
            .expect("it never tired");
        assert!((frames as f32 * DT - CONFIG.tires_after).abs() < 2.0 * DT);
        assert_let_go(&world, hauler, victim, "tired");
    }

    #[test]
    fn a_knockdown_a_death_or_a_pull_past_its_teeth_parts_them() {
        let (world, hauler, victim) = caught_somebody();
        knock_down(&world, hauler);
        frame(&world, hauler);
        assert_let_go(&world, hauler, victim, "knocked down");

        let (world, hauler, victim) = caught_somebody();
        knock_down(&world, victim);
        frame(&world, hauler);
        assert_let_go(&world, hauler, victim, "its victim down");

        let (world, hauler, victim) = caught_somebody();
        let _ = world
            .write_storage::<Dead>()
            .insert(hauler, Dead::default());
        frame(&world, hauler);
        assert_let_go(&world, hauler, victim, "dead");

        let (world, hauler, victim) = caught_somebody();
        {
            let mut hauls = world.write_storage::<Haul>();
            let hauling = hauls.get_mut(hauler).unwrap().hauling.as_mut();
            hauling.unwrap().load = 2.0 * CONFIG.slips_at;
        }
        frame(&world, hauler);
        assert_let_go(&world, hauler, victim, "slipped");
    }

    /// Two whose bites land at once: one has them, and the other does not.
    #[test]
    fn nobody_is_hauled_by_two() {
        let mut world = empty();
        let victim = somebody(&mut world);
        let ahead = biter(&mut world, Point3::new(0.55, 0.0, 0.0), victim);
        let behind = biter(&mut world, Point3::new(-0.55, 0.0, 0.0), victim);
        HaulSystem.run_now(&world);
        let holds = [ahead, behind].map(|biter| victim_of(&world, biter).is_some());
        assert_eq!(holds.iter().filter(|holds| **holds).count(), 1);
    }

    #[test]
    fn it_goes_slower_the_harder_it_is_pulled_and_halts_at_a_tug() {
        let after = 2.0 * FALTERS;
        assert_eq!(CONFIG.pace_at(0.0, after), CONFIG.pace);
        let half = CONFIG.pace_at(0.5 * CONFIG.pull, after);
        assert!((half - 0.5 * CONFIG.pace).abs() < 1e-6);
        assert_eq!(CONFIG.pace_at(2.0 * CONFIG.pull, after), 0.0);
        assert_eq!(CONFIG.pace_at(0.0, 0.0), 0.0);
    }

    #[test]
    fn with_no_water_it_hauls_them_back_from_where_they_were_going() {
        let world = empty();
        let (me, them) = (
            body_at(&world, Point3::new(0.55, 0.0, 0.0)).0,
            body_at(&world, Point3::origin()).0,
        );
        let physics = world.read_resource::<PhysicsResource>();
        let ground = KeepsOffEdges::new(0.3, 5.0).ground(&physics.world, &EmptyGeometry, me, None);
        let bound = |going| Bound::of(&ground, Point3::origin(), them, going, Vector3::x());
        assert_eq!(bound(Vector3::z() * 4.0), Bound::Away(-Vector3::z()));
        assert_eq!(bound(Vector3::zeros()), Bound::Away(Vector3::x()));
    }

    #[test]
    fn come_to_the_water_it_goes_on_further_in() {
        let (water, way) = (Bound::Water(Point3::new(5.0, -1.0, 0.0)), Vector3::x());
        assert_eq!(water.from_here(Point3::origin(), way), water);
        let there = Point3::new(4.5, 0.0, 0.0);
        assert_eq!(water.from_here(there, way), Bound::Away(way));
    }
}

#[cfg(all(test, feature = "water_scenarios"))]
mod by_the_water {
    use std::path::Path;

    use super::*;
    use crate::level::load_level;
    use crate::level_check::build_terrain;
    use crate::physics::{ColliderDesc, RigidBodyDesc};

    /// On the fish-walker's own lawn, the nearest water is its pond, whichever
    /// side of it one is caught on; and a pillar in the way sends it round.
    #[test]
    fn the_nearest_water_is_the_pond() {
        let level = load_level(Path::new("levels/bestiary/fish_walker.level.ron")).unwrap();
        let terrain = build_terrain(&level);
        let water = WaterWorld::from_config(level.water.as_ref().unwrap(), &terrain);
        let mut world = PhysicsWorld::default();
        let mut stand = |x: f32, z: f32| {
            let body = world.create_body(RigidBodyDesc::dynamic().position(Point3::new(x, 0.8, z)));
            world.attach_collider(body, ColliderDesc::sphere(0.3).density(500.0));
            body
        };
        let (me, them) = (stand(0.0, 6.0), stand(0.0, 5.5));
        let keeper = KeepsOffEdges::new(0.3, 5.0);
        let found = |world: &PhysicsWorld, from| {
            let ground = keeper.ground(world, &terrain, me, Some(water.query()));
            nearest_water(&ground, from, them).expect("no water found")
        };
        let from = Point3::new(0.0, 0.8, 6.0);
        let west = found(&world, from);
        assert!(
            (5.0..14.0).contains(&west.x) && (west.z - 4.0).abs() < 7.0,
            "{west:?}"
        );
        let far = Point3::new(24.0, 0.8, 4.0);
        assert!(found(&world, far).x > 12.0);
        // From anywhere within reach of it, however steep its bank there.
        for part in 0..32 {
            let round = TAU * part as f32 / 32.0;
            let from = Point3::new(12.0 + 12.0 * round.cos(), 1.0, 4.0 + 12.0 * round.sin());
            let at = found(&world, from);
            assert!((at.xz() - from.xz()).norm() < 13.0, "{at:?} from {from:?}");
        }

        // A pillar in that way.
        let pillar =
            world.create_body(RigidBodyDesc::static_body().position(from + (west - from) * 0.3));
        world.attach_collider(pillar, ColliderDesc::box_shape(Vector3::new(0.3, 3.0, 0.3)));
        let round = found(&world, from);
        assert!(
            (round - west).norm() > 0.5,
            "through the pillar to {round:?}"
        );
    }

    /// On the Cavalcade's quay the nearest water is over the brow, a few
    /// metres under it.
    #[test]
    fn it_is_over_the_brow_of_a_quay() {
        let level = load_level(Path::new("levels/cavalcade.level.ron")).unwrap();
        let terrain = build_terrain(&level);
        let water = WaterWorld::from_config(level.water.as_ref().unwrap(), &terrain);
        let mut world = PhysicsWorld::default();
        let mut stand = |x: f32| {
            let body =
                world.create_body(RigidBodyDesc::dynamic().position(Point3::new(x, 4.8, 0.0)));
            world.attach_collider(body, ColliderDesc::sphere(0.3).density(500.0));
            body
        };
        let (me, them) = (stand(-26.0), stand(-26.6));
        let from = world.body(me).unwrap().position();
        let ground = KeepsOffEdges::new(0.3, 5.0).ground(&world, &terrain, me, Some(water.query()));
        let at = nearest_water(&ground, from, them).expect("no water found");
        assert!((-21.0..-18.0).contains(&at.x), "{at:?}");
        assert!(at.y > 3.0, "it goes off at {at:?}");
    }
}
