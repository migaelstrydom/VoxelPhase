//! A bite that hangs on, and hauls whom it caught to the water.
//!
//! ```text
//!   PunchSystem ─MeleeAttack::landed─▶ bite: a joint to its victim's
//!                                      shoulders from where they are, which
//!                                      then brings them round to its mouth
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

use nalgebra::{Point3, Vector3};
use specs::{
    Component, DenseVecStorage, Entities, Entity, Join, LendJoin, Read, ReadStorage, System, Write,
    WriteStorage,
};

use super::commitment::Commitment;
use super::edges::KeepsOffEdges;
use super::ground::{Ground, DROP};
use super::hold::Hold;
use super::melee::MeleeAttack;
use super::perception::Perception;
use super::snap_trap::SnapTrap;
use super::steering;
use super::to_water::nearest_water;
use crate::character::{CharacterIntent, CharacterState, Dragged};
use crate::components::RigidBodyComponent;
use crate::damage::Dead;
use crate::debug::DebugLog;
use crate::physics::bench_harness::geometry::EmptyGeometry;
use crate::physics::{ConstraintKind, PhysicsWorld, RigidBodyHandle, StaticGeometry};
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::time::Time;
use crate::utils::math::smoothstep;
use crate::water::{WaterQuery, WaterWorld};

/// How far above its victim's centre it holds them, m: by the shoulders.
const HOLDS_AT: f32 = 0.2;

/// How near it comes to where it hauls to, m, before it only goes on the way
/// it was going.
const THERE: f32 = 1.0;

/// Seconds a tug, or the bite itself, halts it for before it pulls in full
/// again.
const FALTERS: f32 = 0.45;

/// How fast it turns with somebody in its teeth, rad/s: they swing round it
/// at a run at most.
const SWINGS: f32 = 3.0;

/// How fast it brings whom it bit to its mouth from where it bit them, m/s,
/// each of round it, out from it and up.
const GATHERS: f32 = 3.0;

/// The slowest, m/s, somebody counts as going somewhere.
const GOING: f32 = 0.3;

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
    /// How far down and up its hold reaches from there, m.
    pub reach: (f32, f32),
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
    /// `height` over it: as near as its hold reaches.
    fn mouth_height(&self, height: f32) -> f32 {
        height.clamp(self.mouth.y - self.reach.0, self.mouth.y + self.reach.1)
    }

    /// Where it has what it held `at`, in its body's frame, once that is
    /// brought nearer to its mouth, there at `height`: round its body, not
    /// across it. It goes up to `most` m each of round, out and up, so up to
    /// √3 times that in all.
    fn gathered(&self, at: Vector3<f32>, height: f32, most: f32) -> Vector3<f32> {
        let level = |v: Vector3<f32>| Vector3::new(v.x, 0.0, v.z);
        let nearer = |from: f32, to: f32| from + (to - from).clamp(-most, most);
        let (off, far) = (level(at).norm(), level(self.mouth).norm());
        let ahead = level(self.mouth) / far;
        let way = level(at)
            .try_normalize(1e-4)
            .map_or(ahead, |way| steering::turn(way, ahead, most / far));
        way * nearer(off, far) + Vector3::y() * nearer(at.y, height)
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
    /// Where `ground.me` hauls `victim`: to the nearest water it can get to,
    /// whatever of theirs is in the way; or back from where they were going;
    /// or, if they stood still, the way it came from. `None` if either body is
    /// gone.
    fn of(ground: &Ground, victim: RigidBodyHandle) -> Option<Self> {
        let from = ground.world.body(ground.me)?.position();
        let them = ground.world.body(victim)?;
        let velocity = them.linear_velocity();
        let going = Vector3::new(velocity.x, 0.0, velocity.z).try_normalize(GOING);
        Some(match nearest_water(ground, from, victim) {
            Some(water) => Self::Water(water),
            None => Self::Away(
                going.map_or_else(|| steering::seek(them.position(), from), |going| -going),
            ),
        })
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
    /// Where its mouth has carried them to by the end of this frame, in its
    /// body's frame.
    mouth: Vector3<f32>,
    /// How hard the joint has pulled along the ground of late, N.
    load: f32,
    /// How fast its neck is bending up, m/s at the mouth.
    bending: f32,
}

impl Hauling {
    /// The body `hauler` shutting its jaws on `victim`, wherever they are, to
    /// haul them where it is `bound`. `None` if either body is gone.
    fn begin(
        config: &HaulConfig,
        world: &mut PhysicsWorld,
        hauler: RigidBodyHandle,
        victim: (Entity, RigidBodyHandle),
        bound: Bound,
    ) -> Option<Self> {
        let (me, them) = (world.body(hauler)?, world.body(victim.1)?);
        let held = Vector3::y() * HOLDS_AT;
        let at = them.position() + them.rotation() * held;
        let mouth = me.rotation().inverse() * (at - me.position());
        let back = steering::seek(them.position(), me.position());
        let joint = ConstraintKind::BallJoint {
            body_a: Some(hauler),
            body_b: victim.1,
            local_anchor_a: mouth,
            anchor_velocity: Vector3::zeros(),
            local_anchor_b: held,
            compliance: 0.0,
            max_impulse: f32::INFINITY,
        };
        Some(Self {
            hold: Hold::take(world, hauler, victim, joint, config.tugs_to_free),
            lasted: 0.0,
            bound,
            way: back,
            facing: -back,
            mouth,
            load: 0.0,
            bending: 0.0,
        })
    }

    /// `dt` more of hanging on, with its victim doing as `intent` says.
    /// Returns whether it still does.
    fn hangs_on(
        &mut self,
        dt: f32,
        config: &HaulConfig,
        world: &mut PhysicsWorld,
        hauler: RigidBodyHandle,
        intent: Option<&mut CharacterIntent>,
    ) -> bool {
        self.lasted += dt;
        self.carry(dt, config, world, hauler).is_some()
            && self.lasted < config.tires_after
            && self.load < config.slips_at
            && !self.hold.struggle(dt, intent, world)
    }

    /// Bring them to its mouth, let that go up or down with them, and read
    /// how hard the two of them pull. `None` if the joint is gone, as it is
    /// with either body.
    ///
    /// The joint's end stands where they were carried to by the last frame,
    /// and is given the speed that carries them on, as a ledge's `Grip` is.
    fn carry(
        &mut self,
        dt: f32,
        config: &HaulConfig,
        world: &mut PhysicsWorld,
        hauler: RigidBodyHandle,
    ) -> Option<()> {
        let pulled = world.ball_joint_force(self.hold.joint())?;
        let turned = world.body(hauler)?.rotation();
        let give = (-pulled.y / NECK_RESISTS).clamp(-NECK_SPEED, NECK_SPEED);
        self.bending += (give - self.bending) * (1.0 - (-NECK_GIVES * dt).exp());
        self.load += (pulled.xz().norm() - self.load) * (1.0 - (-FEELS * dt).exp());

        let height = config.mouth_height(self.mouth.y + self.bending * dt);
        let carried = config.gathered(self.mouth, height, GATHERS * dt) - self.mouth;
        if let ConstraintKind::BallJoint {
            local_anchor_a,
            anchor_velocity,
            ..
        } = &mut world.constraint_mut(self.hold.joint())?.kind
        {
            *local_anchor_a = self.mouth;
            *anchor_velocity = turned * carried / dt.max(1e-4);
        }
        self.mouth += carried;
        Some(())
    }

    /// Where it goes in the next `dt`, from `from`: backwards, once it has
    /// brought them round to trail behind.
    fn steer(&mut self, dt: f32, config: &HaulConfig, from: Point3<f32>) -> CharacterIntent {
        self.bound = self.bound.from_here(from, self.way);
        self.way = match self.bound {
            Bound::Water(at) => steering::seek(from, at),
            Bound::Away(way) => way,
        };
        self.facing = steering::turn(self.facing, -self.way, SWINGS * dt);
        let trailing = self.facing.dot(&-self.way).max(0.0);
        let pace = config.pace_at(self.load, self.hold.since_tug());
        CharacterIntent {
            direction: self.way * (trailing * pace),
            face: Some(self.facing),
            ..CharacterIntent::default()
        }
    }
}

/// A creature whose bite hangs on, and what it has hold of.
#[derive(Component, Clone, Debug)]
#[storage(DenseVecStorage)]
pub struct Haul {
    pub config: HaulConfig,
    hauling: Option<Hauling>,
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

    /// Let go of whoever it holds. Returns whether it held anybody.
    fn let_go(&mut self, world: &mut PhysicsWorld) -> bool {
        let hauling = self.hauling.take();
        if let Some(hauling) = hauling {
            hauling.hold.release(world);
        }
        hauling.is_some()
    }
}

/// Has creatures hang on to whom they bit, and haul them: whom nothing else
/// has hold of.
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
        ReadStorage<'a, SnapTrap>,
        WriteStorage<'a, Haul>,
        ReadStorage<'a, MeleeAttack>,
        WriteStorage<'a, Commitment>,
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
            traps,
            mut hauls,
            attacks,
            mut commitments,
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
        let world = &mut physics.world;
        let able = |entity: Entity| {
            entities.is_alive(entity)
                && !deads.contains(entity)
                && states
                    .get(entity)
                    .is_some_and(|state| state.locomotion.in_control())
        };
        let trapped = traps.join().filter_map(SnapTrap::victim);
        let mut held: Vec<Entity> = hauls.join().filter_map(Haul::victim).collect();
        held.extend(trapped);
        dragged.clear();

        for (entity, haul, attack, commitment, perception, body, mut keeper) in (
            &entities,
            &mut hauls,
            &attacks,
            &mut commitments,
            &perceptions,
            &bodies,
            (&mut keepers).maybe(),
        )
            .join()
        {
            let config = haul.config;
            let bitten = caught(attack, perception, &bodies)
                .filter(|(victim, _)| haul.hauling.is_none() && !held.contains(victim))
                .filter(|&(victim, _)| able(entity) && able(victim));
            if let Some(victim) = bitten {
                let ground = Ground {
                    world: &*world,
                    scenery,
                    me: body.0,
                    drop: keeper.as_ref().map_or(DROP, |keeper| keeper.drop),
                    water,
                };
                haul.hauling = Bound::of(&ground, victim.1)
                    .and_then(|bound| Hauling::begin(&config, world, body.0, victim, bound));
                held.extend(haul.victim());
            }

            let still_on = able(entity)
                && haul.hauling.as_mut().is_some_and(|hauling| {
                    let victim = hauling.hold.victim;
                    able(victim)
                        && hauling.hangs_on(dt, &config, world, body.0, intents.get_mut(victim))
                });
            if let Some(keeper) = &mut keeper {
                keeper.plunges = still_on;
            }
            if !still_on {
                if haul.let_go(world) {
                    commitment.wait(config.rest);
                }
                continue;
            }

            let Some((hauling, me)) = haul.hauling.as_mut().zip(world.body(body.0)) else {
                continue;
            };
            let from = me.position();
            if let Some(intent) = intents.get_mut(entity) {
                *intent = hauling.steer(dt, &config, from);
            }
            let _ = dragged.insert(hauling.hold.victim, Dragged { by: from });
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

#[cfg(test)]
mod tests {
    use specs::{Builder, RunNow, World, WorldExt};

    use super::*;
    use crate::character::locomotion::Down;
    use crate::character::LocomotionState;
    use crate::creature::{PerceivedTarget, Punch, Rush, RushAim};
    use crate::debug::DebugLines;
    use crate::physics::{ColliderDesc, RigidBodyDesc, SequentialStepper, Stepper};

    const DT: f32 = 0.05;

    const CONFIG: HaulConfig = HaulConfig {
        mouth: Vector3::new(0.0, 0.0, 0.55),
        reach: (0.3, 0.2),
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
        world.register::<Commitment>();
        world.register::<KeepsOffEdges>();
        world.register::<CharacterIntent>();
        world.register::<Dragged>();
        world.register::<SnapTrap>();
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
            .with(Commitment::default())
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
        let mut rests = Commitment::default();
        rests.wait(CONFIG.rest);
        let commitments = world.read_storage::<Commitment>();
        assert_eq!(commitments.get(hauler), Some(&rests), "{why}");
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
        assert!(world.read_storage::<Dragged>().contains(victim));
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
    fn its_hold_follows_them_as_far_as_it_reaches() {
        let rest = CONFIG.mouth.y;
        assert_eq!(CONFIG.mouth_height(rest - 0.1), rest - 0.1);
        assert_eq!(CONFIG.mouth_height(rest - 1.0), rest - 0.3);
        assert_eq!(CONFIG.mouth_height(rest + 1.0), rest + 0.2);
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
        let bound = |going: Vector3<f32>| {
            let world = empty();
            let me = body_at(&world, Point3::new(0.55, 0.0, 0.0)).0;
            let them = body_at(&world, Point3::origin()).0;
            let mut physics = world.write_resource::<PhysicsResource>();
            let body = physics.world.body_mut(them).unwrap();
            body.set_linear_velocity(going);
            let ground =
                KeepsOffEdges::new(0.3, 5.0).ground(&physics.world, &EmptyGeometry, me, None);
            Bound::of(&ground, them)
        };
        assert_eq!(bound(Vector3::z() * 4.0), Some(Bound::Away(-Vector3::z())));
        assert_eq!(bound(Vector3::zeros()), Some(Bound::Away(Vector3::x())));
    }

    /// Bitten well off the way it faces, they are brought round to its mouth,
    /// and not snapped there.
    #[test]
    fn whom_it_bit_off_its_line_is_brought_to_its_mouth_smoothly() {
        let mut world = empty();
        let victim = somebody(&mut world);
        let hauler = biter(&mut world, Point3::new(0.5, 0.0, -0.25), victim);
        let bodies = [hauler, victim].map(|entity| body_of(&world, entity));
        // Kept from turning, as characters keep themselves.
        for body in bodies {
            let mut physics = world.write_resource::<PhysicsResource>();
            let body = physics.world.body_mut(body).unwrap();
            body.scale_local_inertia(Vector3::repeat(1e4));
        }
        // Where it has them, in its own frame.
        let had_at = || {
            let physics = world.read_resource::<PhysicsResource>();
            let [me, them] = bodies.map(|body| physics.world.body(body).unwrap());
            let held = them.position() + them.rotation() * Vector3::y() * HOLDS_AT;
            me.rotation().inverse() * (held - me.position())
        };
        let off_its_mouth = |at: Vector3<f32>| (at - CONFIG.mouth).xz().norm();
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let mut last = had_at();
        assert!(off_its_mouth(last) > 0.5, "{last:?}");
        for _ in 0..12 {
            frame(&world, hauler);
            stepper.step(
                &mut world.write_resource::<PhysicsResource>().world,
                DT,
                &EmptyGeometry,
                &[],
                &[],
                &mut DebugLines::default(),
            );
            let at = had_at();
            let went = (at - last).norm();
            assert!(went < 1.3 * GATHERS * DT, "went {went} m in a frame");
            last = at;
        }
        assert!(off_its_mouth(last) < 0.05, "still at {last:?}");
    }

    #[test]
    fn come_to_the_water_it_goes_on_further_in() {
        let (water, way) = (Bound::Water(Point3::new(5.0, -1.0, 0.0)), Vector3::x());
        assert_eq!(water.from_here(Point3::origin(), way), water);
        let there = Point3::new(4.5, 0.0, 0.0);
        assert_eq!(water.from_here(there, way), Bound::Away(way));
    }
}
