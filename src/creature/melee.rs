//! Hitting something at close range, with the whole body.
//!
//! ```text
//!   Brain (Attacking) ─► MeleeAttackSystem ─► StrikePhase ─► whatever draws the creature
//!                              │
//!                              ├─► CharacterIntent: planted through the wind-up
//!                              │     where its rush would meet its target, turning
//!                              │     to where that is, or following it if it is
//!                              │     getting away; then a rush along its facing, or
//!                              │     down at its target, as fast as it can drive
//!                              │     (`sprint`), or a leap to where it will be
//!                              │     (`leap`); planted after a lunge or a leap; left
//!                              │     to the brain otherwise
//!                              └─► DamageQueue: hit points off a target with
//!                                    health that its rush would meet
//! ```
//!
//! It aims ahead: at where its target will be once the wind-up is over and
//! the rush has crossed to it, if it goes on as it is going. It follows a
//! target that changes its mind through the wind-up, and no further: thrown,
//! the blow holds its line, and turning aside is what beats it.
//!
//! The brain decides *that* a creature is fighting; this decides when it
//! throws its blow. The blow itself is not this system's: it is the
//! striker's body meeting whatever is in front of it ([`Rush`]), a hit
//! like any other, which harm judges, and which its [`Punch`] makes up to
//! what the creature's blow is meant to give. It lands on whatever is in
//! the way. Keeping the timing apart is what lets the
//! same swing sit under a peck, a headbutt or a bite: only the rig that
//! reads [`MeleeAttack::thrust`] knows which it is.
//!
//! Strikers at one target take turns: none begins a blow while another is
//! in the middle of one at it, so two rushing at one body do not meet each
//! other there. A target that is down, or that another creature is dragging
//! (`Haul`), is left to find its feet first.

use nalgebra::{Point3, Vector3};
use specs::{
    Component, DenseVecStorage, Entities, Entity, Join, Read, ReadStorage, System, Write,
    WriteStorage,
};

use super::brain::{Behaviour, Brain};
use super::edges::KeepsOffEdges;
use super::perception::Perception;
use super::punch::Punch;
use super::rush::{Meeting, Rush, RushAim};
use crate::character::{
    facing_from_rotation, CharacterIntent, CharacterState, Dragged, LocomotionState,
};
use crate::components::{RigidBodyComponent, Rotation};
use crate::damage::{DamageKind, DamageQueue, Dead};
use crate::debug::DebugLog;
use crate::physics::bench_harness::geometry::EmptyGeometry;
use crate::physics::{RigidBodyHandle, StaticGeometry};
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::time::Time;

/// How nearly a striker faces where its rush would meet its target before it
/// winds up, as the cosine of the angle it is off it: within 45°. It turns
/// the rest of the way as it winds up.
const CAN_SQUARE_UP: f32 = std::f32::consts::FRAC_1_SQRT_2;

/// Seconds after its target gets up, or free of what dragged it, before a
/// creature begins a blow at it: long enough for it to find its feet and get
/// clear.
const FINDS_ITS_FEET: f32 = 1.2;

/// The least speed over the ground, m/s, at which a leaping creature is on
/// its way rather than stopped by what it met.
const LEAST_LEAP: f32 = 1.0;

/// How far into its rush, as a share of it, the striking part is thrown
/// fully out: as its body arrives, before it drives on.
const THROWN_OUT_BY: f32 = 0.75;

/// Where a strike is in its swing.
///
/// The wind-up is the whole point: a blow that lands the instant a
/// creature is in range is unreadable, and a player who cannot see it
/// coming cannot do anything but take it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum StrikePhase {
    /// Free to commit the moment something comes into reach.
    Ready,
    /// Committed, and cannot be called off. `elapsed` counts up.
    Winding { elapsed: f32 },
    /// The blow thrown: it drives its body along `along` (unit length),
    /// its rush's line as it threw it, for `seconds`. `elapsed` counts up.
    Rushing {
        elapsed: f32,
        seconds: f32,
        along: Vector3<f32>,
    },
    /// The blow over. `remaining` counts down. `stuck` if it was a leap that
    /// landed on nothing: its beak is in the ground.
    Recovering { remaining: f32, stuck: bool },
}

/// How much longer than from a blow that lands a creature takes to recover
/// from a leap that did not, as a multiple.
const STUCK_FOR: f32 = 1.6;

/// Seconds a creature takes to pull itself out of the ground, the last of
/// the time it is stuck.
const PULLING_OUT: f32 = 0.35;

/// A creature's close-range attack.
#[derive(Component, Debug, Clone, Copy)]
#[storage(DenseVecStorage)]
pub struct MeleeAttack {
    /// Hit points it takes off a target with health that its rush meets.
    pub damage: f32,
    /// What it strikes with: its body, rushed along its facing.
    pub rush: Rush,
    /// What its blow gives what it lands on.
    pub punch: Punch,
    /// Whether its blow is thrown and has yet to land: it lands once
    /// (`PunchSystem`).
    pub armed: bool,
    /// The body its blow landed on in the last step, if it did
    /// (`PunchSystem`): what a creature that hangs on takes hold of.
    pub landed: Option<RigidBodyHandle>,
    /// Level distance from its centre to where its rush would meet its
    /// target's within which it throws its blow.
    pub reach: f32,
    /// Seconds from committing to the blow. This is the warning.
    pub windup: f32,
    /// Seconds after its rush before another blow can start.
    pub recovery: f32,
    pub phase: StrikePhase,
    /// Seconds before it begins a blow: its target has been down or
    /// dragged, or it has let go of one itself.
    pub holds_off: f32,
}

impl MeleeAttack {
    pub fn new(damage: f32, reach: f32, rush: Rush, punch: Punch) -> Self {
        Self {
            damage,
            rush,
            punch,
            armed: false,
            landed: None,
            reach,
            windup: 0.45,
            recovery: 0.8,
            phase: StrikePhase::Ready,
            holds_off: 0.0,
        }
    }

    /// Override the swing timing. A long wind-up and a short recovery is a
    /// heavy, dodgeable blow; the reverse is a jab that punishes standing
    /// still.
    pub fn with_timing(mut self, windup: f32, recovery: f32) -> Self {
        self.windup = windup.max(1e-3);
        self.recovery = recovery.max(1e-3);
        self
    }

    /// The velocity its blow drives it at, m/s, while it rushes, and while
    /// it winds up facing `facing` the one it is about to, if it rushes the
    /// way it faces: a creature reared back is as good as coming on, to
    /// anything that sees it.
    pub fn lunge(&self, facing: Vector3<f32>) -> Option<Vector3<f32>> {
        match self.phase {
            StrikePhase::Winding { .. } => {
                (self.rush.aim == RushAim::Facing).then(|| facing * self.rush.speed)
            }
            StrikePhase::Rushing { along, .. } => Some(along * self.rush.speed),
            StrikePhase::Ready | StrikePhase::Recovering { .. } => None,
        }
    }

    /// Whether the creature is mid-swing, and so has given up choosing
    /// where it goes and which way it faces until it is over.
    pub fn is_committed(&self) -> bool {
        !matches!(self.phase, StrikePhase::Ready)
    }

    /// How far through the swing the striking part is, in `[-1, 1]`:
    /// negative while it is drawn back, positive while it is thrown out,
    /// zero at rest.
    ///
    /// One number rather than an exposed phase, because a rig should be
    /// able to animate a strike without knowing what a strike *is*.
    pub fn thrust(&self) -> f32 {
        match self.phase {
            StrikePhase::Ready => 0.0,
            StrikePhase::Winding { elapsed } => -(elapsed / self.windup).clamp(0.0, 1.0),
            StrikePhase::Rushing {
                elapsed, seconds, ..
            } => (2.0 * elapsed / (THROWN_OUT_BY * seconds) - 1.0).clamp(-1.0, 1.0),
            StrikePhase::Recovering { remaining, .. } => {
                (remaining / self.recovery).clamp(0.0, 1.0)
            }
        }
    }

    /// How far it has gathered itself down on its legs to leap, in `[0, 1]`.
    pub fn gathered(&self) -> f32 {
        match self.phase {
            StrikePhase::Winding { elapsed } if self.rush.aim == RushAim::Leap => {
                (elapsed / self.windup).clamp(0.0, 1.0)
            }
            _ => 0.0,
        }
    }

    /// How far it is bent over with its beak in the ground, in `[0, 1]`.
    pub fn stuck(&self) -> f32 {
        match self.phase {
            StrikePhase::Recovering {
                remaining,
                stuck: true,
            } => (remaining / PULLING_OUT).clamp(0.0, 1.0),
            _ => 0.0,
        }
    }
}

/// Runs every creature's swing timer and throws its blows.
///
/// Runs after `BrainSystem`, so a creature that decided to attack this
/// frame starts winding up on it — and so it can overrule the intent the
/// brain just wrote, which is how a committed swing plants the creature
/// and then throws it.
pub struct MeleeAttackSystem;

impl<'a> System<'a> for MeleeAttackSystem {
    type SystemData = (
        Entities<'a>,
        Read<'a, Time>,
        ReadStorage<'a, Brain>,
        ReadStorage<'a, Perception>,
        WriteStorage<'a, MeleeAttack>,
        WriteStorage<'a, CharacterIntent>,
        ReadStorage<'a, RigidBodyComponent>,
        ReadStorage<'a, CharacterState>,
        ReadStorage<'a, Dead>,
        ReadStorage<'a, Rotation>,
        ReadStorage<'a, KeepsOffEdges>,
        ReadStorage<'a, Dragged>,
        Read<'a, PhysicsResource>,
        Option<Read<'a, TerrainWorld>>,
        Write<'a, DamageQueue>,
        Write<'a, DebugLog>,
    );

    fn run(&mut self, data: Self::SystemData) {
        let (
            entities,
            time,
            brains,
            perceptions,
            mut attacks,
            mut intents,
            bodies,
            states,
            deads,
            rotations,
            keepers,
            dragged,
            physics,
            terrain,
            mut queue,
            mut debug_log,
        ) = data;
        let scenery: &dyn StaticGeometry = match terrain.as_deref() {
            Some(terrain) => terrain,
            None => &EmptyGeometry,
        };
        let dt = time.delta_seconds();
        let mut swinging = 0;
        let mut striking: Vec<(Entity, Entity)> = (&entities, &perceptions, &attacks)
            .join()
            .filter(|(_, _, attack)| attack.is_committed())
            .filter_map(|(striker, perception, _)| Some((striker, perception.target?.entity)))
            .collect();

        // Intent is looked up rather than joined on: a creature that swings
        // without walking has no `CharacterIntent`, and joining on one would
        // silently cost it its attack rather than just its footwork.
        for (entity, brain, perception, attack) in
            (&entities, &brains, &perceptions, &mut attacks).join()
        {
            // A creature knocked down, or dead, drops whatever blow it was
            // throwing.
            if deads.contains(entity)
                || states
                    .get(entity)
                    .is_some_and(|state| !state.locomotion.in_control())
            {
                attack.phase = StrikePhase::Ready;
                continue;
            }
            // A body already knocked down is not struck, nor one another
            // creature is dragging: the creature waits for it to be up or
            // free, and a moment longer, so that it can step away.
            let seen = perception.target.filter(|target| target.visible);
            let target = seen.filter(|target| {
                !dragged.contains(target.entity)
                    && !states
                        .get(target.entity)
                        .is_some_and(|state| state.locomotion.is_down())
            });
            let least = if seen.is_some() && target.is_none() {
                FINDS_ITS_FEET
            } else {
                0.0
            };
            attack.holds_off = (attack.holds_off - dt).max(least);
            let committed = matches!(
                brain.behaviour,
                Behaviour::Chasing | Behaviour::Attacking { .. }
            );
            let striker = bodies
                .get(entity)
                .and_then(|rb| Some((rb.0, physics.world.body(rb.0)?)));
            let struck = target
                .and_then(|target| bodies.get(target.entity))
                .map(|rb| rb.0);
            // How its target is going: up or down with the ground it is on,
            // and level in the air, where it soon stops rising or falling.
            let on_foot = target
                .and_then(|target| states.get(target.entity))
                .is_some_and(|state| matches!(state.locomotion, LocomotionState::OnFoot(_)));
            let going = struck
                .and_then(|struck| physics.world.body(struck))
                .map_or_else(Vector3::zeros, |body| {
                    let velocity = body.linear_velocity();
                    let climbing = if on_foot { velocity.y } else { 0.0 };
                    Vector3::new(velocity.x, climbing, velocity.z)
                });
            // The way it faces, level: the way a rush along its facing
            // goes. A creature with no front rushes at what it is after.
            let facing = striker.and_then(|(_, body)| {
                rotations
                    .get(entity)
                    .map(|rotation| facing_from_rotation(rotation.0))
                    .or_else(|| level(body.rotation() * Vector3::z()))
                    .or_else(|| level(target?.position - body.position()))
            });
            let rush = attack.rush;
            // Whether the ground goes on `distance` m toward `at`, for a
            // creature that keeps off edges: another does not ask.
            let goes_on = |at: Point3<f32>, distance: f32| {
                keepers
                    .get(entity)
                    .zip(striker)
                    .map_or(true, |(keeper, (me, body))| {
                        keeper.ground(&physics.world, scenery, me, None).goes_on(
                            body.position(),
                            at,
                            distance,
                        )
                    })
            };
            // Where a rush thrown `delay` from now would meet its target, if
            // the two of them have the ground between them to themselves, and
            // it goes on all the way.
            let meeting = |delay: f32| -> Option<Meeting> {
                let ((handle, body), target) = striker.zip(target)?;
                let centre = body.position();
                rush.meeting(centre, target.position, going, delay)
                    .filter(|meeting| {
                        rush.is_clear(&physics.world, scenery, handle, struck, centre, meeting)
                            && goes_on(meeting.at, rush.ground_needed(meeting.gap))
                    })
            };
            let gravity = physics.world.config().gravity.norm();
            // Whether it is near enough to facing where they meet to square
            // up to it as it winds up. A stoop is thrown at its target
            // whichever way it faces.
            let can_square_up = |centre: Point3<f32>, meeting: &Meeting| {
                rush.aim == RushAim::AtTarget
                    || level(meeting.at - centre)
                        .zip(facing)
                        .is_some_and(|(toward, facing)| toward.dot(&facing) >= CAN_SQUARE_UP)
            };
            // A blow is begun only where its rush would meet its target up to
            // speed. Off it, the creature squares up to it first (its brain
            // faces it at its target), and too near it backs off to its
            // standoff (its brain keeps it there) to get its run-up.
            let in_reach = committed
                && !attack.is_committed()
                && attack.holds_off <= 0.0
                && target.is_some_and(|target| {
                    !striking
                        .iter()
                        .any(|&(other, at)| other != entity && at == target.entity)
                })
                && striker
                    .zip(meeting(attack.windup))
                    .is_some_and(|((_, body), meeting)| {
                        let centre = body.position();
                        (meeting.at - centre).xz().norm() <= attack.reach
                            && meeting.gap >= rush.nearest()
                            && can_square_up(centre, &meeting)
                    });

            // Thrown, it drives along its rush's line for as long as the gap
            // to its target takes to cross; at the air, along its facing as
            // far as it carries.
            let met = matches!(attack.phase, StrikePhase::Winding { .. })
                .then(|| meeting(0.0))
                .flatten();
            let along = striker
                .zip(facing)
                .zip(
                    met.map(|met| met.at)
                        .or(target.map(|target| target.position)),
                )
                .and_then(|(((_, body), facing), at)| rush.line(body.position(), facing, at))
                .map(|(_, along)| along)
                .or(facing)
                .unwrap_or_else(Vector3::zeros);
            let seconds = || met.map_or_else(|| rush.seconds_across(rush.carry), |met| met.seconds);
            let (mut phase, mut thrown) = advance(*attack, committed, in_reach, along, seconds, dt);
            // Its target may have gone where it will not follow since it began.
            if let Some(target) = target.filter(|_| thrown && met.is_none()) {
                let away = striker.map_or(0.0, |(_, body)| {
                    (target.position - body.position()).xz().norm()
                });
                if !goes_on(target.position, rush.ground_needed(away.min(rush.carry))) {
                    (phase, thrown) = (StrikePhase::Ready, false);
                }
            }
            attack.phase = phase;
            let takeoff = striker
                .zip(target)
                .filter(|_| thrown && rush.aim == RushAim::Leap)
                .map(|((_, body), target)| {
                    let at = met.map_or(target.position, |met| met.at);
                    rush.takeoff(body.position(), at, gravity)
                });
            // A leap goes over and comes down: its line tips with it.
            if let (StrikePhase::Rushing { along, .. }, RushAim::Leap) =
                (&mut attack.phase, rush.aim)
            {
                let flying = striker.map_or_else(Vector3::zeros, |(_, body)| {
                    takeoff.unwrap_or_else(|| body.linear_velocity())
                });
                if flying.xz().norm() > LEAST_LEAP {
                    *along = flying.normalize();
                }
            }
            if let Some(target) = target.filter(|_| in_reach && attack.is_committed()) {
                striking.push((entity, target.entity));
            }
            if thrown {
                attack.armed = true;
                if let Some(target) = target.filter(|_| met.is_some()) {
                    queue.push(target.entity, attack.damage, DamageKind::Melee);
                }
            }

            if let Some(intent) = intents.get_mut(entity) {
                match attack.phase {
                    // It throws its body along the line it threw the blow on,
                    // as fast as it can drive it, and does not turn: stepping
                    // aside is what beats it.
                    StrikePhase::Rushing { along, .. } if rush.aim == RushAim::Leap => {
                        intent.direction = Vector3::zeros();
                        intent.face = level(along);
                        intent.leap = takeoff;
                    }
                    StrikePhase::Rushing { along, .. } => {
                        intent.direction = along;
                        intent.sprint = true;
                        intent.face = None;
                    }
                    // Winding up, it turns to where its rush will meet its
                    // target, and stands: it neither closes nor circles, unless
                    // its target is getting away, which it goes after. A stooper
                    // hangs where it is.
                    StrikePhase::Winding { elapsed } => {
                        let left = (attack.windup - elapsed).max(0.0);
                        let meets = meeting(left);
                        let toward = target.zip(striker).and_then(|(target, (_, body))| {
                            let at = meets.map_or(target.position + going * left, |met| met.at);
                            Some((
                                level(at - body.position())?,
                                (at - body.position()).xz().norm(),
                            ))
                        });
                        intent.face = toward.map(|(toward, _)| toward);
                        intent.direction = toward
                            .filter(|&(_, distance)| {
                                rush.aim != RushAim::AtTarget
                                    && meets.is_none()
                                    && distance > attack.reach
                            })
                            .map_or_else(Vector3::zeros, |(toward, _)| toward);
                    }
                    // Nor while it recovers from a lunge or a leap. A stooper
                    // climbs back out of its stoop as its brain takes it.
                    StrikePhase::Recovering { .. } if rush.aim != RushAim::AtTarget => {
                        intent.direction = Vector3::zeros();
                        intent.face = None;
                    }
                    StrikePhase::Recovering { .. } | StrikePhase::Ready => {}
                }
            }
            if attack.is_committed() {
                swinging += 1;
            }
        }

        if swinging > 0 {
            debug_log.add("Creature/Striking", swinging.to_string());
        }
    }
}

/// `v` laid level, unit length; `None` if it is all but vertical.
fn level(v: Vector3<f32>) -> Option<Vector3<f32>> {
    Vector3::new(v.x, 0.0, v.z).try_normalize(1e-4)
}

/// Advance one swing, for a striker facing `along` (level, unit length)
/// whose rush, thrown now, lasts `seconds()`. Returns the next phase and
/// whether its blow was thrown on this step.
///
/// Pure, so the timing is testable without a world.
fn advance(
    attack: MeleeAttack,
    committed: bool,
    in_reach: bool,
    along: Vector3<f32>,
    seconds: impl FnOnce() -> f32,
    dt: f32,
) -> (StrikePhase, bool) {
    let stuck = attack.armed && attack.rush.aim == RushAim::Leap;
    let recovering = StrikePhase::Recovering {
        remaining: attack.recovery * if stuck { STUCK_FOR } else { 1.0 },
        stuck,
    };
    match attack.phase {
        StrikePhase::Ready if committed && in_reach => {
            (StrikePhase::Winding { elapsed: 0.0 }, false)
        }
        StrikePhase::Ready => (StrikePhase::Ready, false),
        StrikePhase::Winding { elapsed } if elapsed + dt >= attack.windup => (
            StrikePhase::Rushing {
                elapsed: 0.0,
                seconds: seconds(),
                along,
            },
            true,
        ),
        StrikePhase::Winding { elapsed } => (
            StrikePhase::Winding {
                elapsed: elapsed + dt,
            },
            false,
        ),
        // A stoop ends as it lands: it climbs away from what it struck.
        StrikePhase::Rushing {
            elapsed, seconds, ..
        } if elapsed + dt >= seconds || (attack.rush.aim == RushAim::AtTarget && !attack.armed) => {
            (recovering, false)
        }
        StrikePhase::Rushing {
            elapsed,
            seconds,
            along,
        } => (
            StrikePhase::Rushing {
                elapsed: elapsed + dt,
                seconds,
                along,
            },
            false,
        ),
        StrikePhase::Recovering { remaining, .. } if remaining <= dt => (StrikePhase::Ready, false),
        StrikePhase::Recovering { remaining, stuck } => (
            StrikePhase::Recovering {
                remaining: remaining - dt,
                stuck,
            },
            false,
        ),
    }
}

#[cfg(test)]
mod tests {
    use specs::{Builder, RunNow, World, WorldExt};

    use super::super::perception::PerceivedTarget;
    use super::*;
    use crate::character::locomotion::Down;
    use crate::physics::{ColliderDesc, RigidBodyDesc, RigidBodyHandle};

    /// A body 0.6 m across rushing 0.8 m to 4 m/s, which it is up to after
    /// 0.4 m: it rushes across no less than 0.2 m.
    const RUSH: Rush = Rush {
        speed: 4.0,
        grip: 20.0,
        carry: 0.8,
        radius: 0.3,
        half_height: 0.3,
        aim: RushAim::Facing,
    };

    /// [`advance`], for a rush that lasts 0.2 s.
    fn advance(
        attack: MeleeAttack,
        committed: bool,
        in_reach: bool,
        along: Vector3<f32>,
        dt: f32,
    ) -> (StrikePhase, bool) {
        super::advance(attack, committed, in_reach, along, || 0.2, dt)
    }

    fn an_attack() -> MeleeAttack {
        MeleeAttack::new(10.0, 2.0, RUSH, Punch { speed: 4.0 }).with_timing(0.4, 0.5)
    }

    #[test]
    fn a_strike_needs_both_the_intent_and_the_range() {
        let attack = an_attack();
        let along = Vector3::z();
        assert_eq!(
            advance(attack, true, false, along, 0.1).0,
            StrikePhase::Ready
        );
        assert_eq!(
            advance(attack, false, true, along, 0.1).0,
            StrikePhase::Ready
        );
        assert!(matches!(
            advance(attack, true, true, along, 0.1).0,
            StrikePhase::Winding { .. }
        ));
    }

    /// The wind-up over, the blow is thrown once: the striker rushes the
    /// way it faced then for the rush's seconds, and then recovers.
    #[test]
    fn a_blow_is_thrown_once_as_a_rush_the_way_it_faced_then_recovered_from() {
        let mut attack = an_attack();
        attack.phase = StrikePhase::Winding { elapsed: 0.39 };
        let along = Vector3::x();

        let (phase, thrown) = advance(attack, true, true, along, 0.05);
        assert!(thrown, "the wind-up must expire into a blow");
        assert_eq!(
            phase,
            StrikePhase::Rushing {
                elapsed: 0.0,
                seconds: 0.2,
                along
            }
        );
        attack.phase = phase;

        let (phase, thrown) = advance(attack, true, true, Vector3::z(), 0.15);
        assert!(!thrown, "a rush is one blow");
        assert!(
            matches!(phase, StrikePhase::Rushing { along: kept, .. } if kept == along),
            "it rushes the way it faced as it threw: {phase:?}"
        );
        attack.phase = phase;

        let (phase, thrown) = advance(attack, true, true, along, 0.1);
        assert!(!thrown);
        assert_eq!(
            phase,
            StrikePhase::Recovering {
                remaining: 0.5,
                stuck: false
            }
        );
    }

    /// A leap that landed on nothing leaves its beak in the ground, for longer
    /// than one that hit takes to get over; a lunge that missed does not.
    #[test]
    fn a_leap_that_misses_is_stuck() {
        let after = |aim, missed| {
            let mut attack = an_attack();
            attack.rush.aim = aim;
            attack.armed = missed;
            attack.phase = StrikePhase::Rushing {
                elapsed: 0.2,
                seconds: 0.2,
                along: Vector3::z(),
            };
            attack.phase = advance(attack, true, true, Vector3::z(), 0.05).0;
            attack
        };
        assert_eq!(after(RushAim::Leap, true).stuck(), 1.0);
        assert_eq!(after(RushAim::Leap, false).stuck(), 0.0);
        assert_eq!(after(RushAim::Facing, true).stuck(), 0.0);
        let left = |attack: MeleeAttack| match attack.phase {
            StrikePhase::Recovering { remaining, .. } => remaining,
            phase => panic!("{phase:?}"),
        };
        assert!(left(after(RushAim::Leap, true)) > left(after(RushAim::Leap, false)));
    }

    #[test]
    fn a_swing_cannot_be_called_off_once_committed() {
        let mut attack = an_attack();
        attack.phase = StrikePhase::Winding { elapsed: 0.1 };
        attack.phase = advance(attack, false, false, Vector3::z(), 0.05).0;
        assert!(
            matches!(attack.phase, StrikePhase::Winding { .. }),
            "a target that steps away must not rewind the swing"
        );
    }

    /// Winding up, a striker is as good as lunging the way it faces;
    /// rushing, it lunges the way it threw; otherwise it is not lunging.
    #[test]
    fn a_lunge_shows_from_the_wind_up_to_the_end_of_the_rush() {
        let mut attack = an_attack();
        let speed = attack.rush.speed;
        let facing = Vector3::x();
        attack.phase = StrikePhase::Winding { elapsed: 0.1 };
        assert_eq!(attack.lunge(facing), Some(facing * speed));
        attack.phase = StrikePhase::Rushing {
            elapsed: 0.1,
            seconds: 0.4,
            along: Vector3::z(),
        };
        assert_eq!(attack.lunge(facing), Some(Vector3::z() * speed));
        for phase in [
            StrikePhase::Ready,
            StrikePhase::Recovering {
                remaining: 0.2,
                stuck: false,
            },
        ] {
            attack.phase = phase;
            assert_eq!(attack.lunge(facing), None);
        }
    }

    #[test]
    fn thrust_reads_back_then_forward() {
        let mut attack = an_attack();
        attack.phase = StrikePhase::Winding { elapsed: 0.4 };
        assert!(attack.thrust() < -0.9, "a full wind-up is fully drawn back");

        let rushing = |elapsed| StrikePhase::Rushing {
            elapsed,
            seconds: 0.4,
            along: Vector3::z(),
        };
        attack.phase = rushing(0.0);
        assert_eq!(attack.thrust(), -1.0, "it rushes from drawn back");
        attack.phase = rushing(0.15);
        assert!(attack.thrust().abs() < 1e-6, "through where it rests");
        attack.phase = rushing(0.3);
        assert_eq!(attack.thrust(), 1.0, "thrown out as its body arrives");
        attack.phase = rushing(0.4);
        assert_eq!(attack.thrust(), 1.0, "and as it drives on");

        attack.phase = StrikePhase::Recovering {
            remaining: 0.5,
            stuck: false,
        };
        assert!(attack.thrust() > 0.9, "and recovers from there");

        attack.phase = StrikePhase::Ready;
        assert_eq!(attack.thrust(), 0.0);
    }

    /// What a striker asks of its body.
    #[derive(Debug)]
    struct Asked {
        direction: Vector3<f32>,
        sprint: bool,
        face: Option<Vector3<f32>>,
    }

    fn ball(physics: &mut PhysicsResource, at: Point3<f32>) -> RigidBodyHandle {
        let body = physics
            .world
            .create_body(RigidBodyDesc::dynamic().position(at));
        physics
            .world
            .attach_collider(body, ColliderDesc::sphere(0.3).density(1000.0));
        body
    }

    /// A striker at `from` facing `yaw` (0 is +z), attacking `target` from
    /// `phase` with its body `locomotion`.
    fn striker(
        world: &mut World,
        from: Point3<f32>,
        yaw: f32,
        phase: StrikePhase,
        target: PerceivedTarget,
        locomotion: LocomotionState,
    ) -> Entity {
        let body = ball(&mut world.write_resource::<PhysicsResource>(), from);
        world
            .create_entity()
            .with(Brain {
                behaviour: Behaviour::Attacking {
                    strafe_clockwise: true,
                    remaining: 1.0,
                },
                ..Brain::hunter(1.0)
            })
            .with(Perception {
                target: Some(PerceivedTarget {
                    distance: Vector3::new(
                        target.position.x - from.x,
                        0.0,
                        target.position.z - from.z,
                    )
                    .norm(),
                    ..target
                }),
                ..Perception::ground_creature(20.0)
            })
            .with(MeleeAttack {
                phase,
                ..an_attack()
            })
            .with(CharacterIntent {
                direction: Vector3::x(),
                face: Some(Vector3::x()),
                ..CharacterIntent::default()
            })
            .with(RigidBodyComponent(body))
            .with(Rotation(yaw))
            .with(CharacterState {
                locomotion,
                ..CharacterState::default()
            })
            .build()
    }

    /// A world with a ball at `at` for strikers to attack, as their target.
    fn target_at(at: Point3<f32>) -> (World, PerceivedTarget) {
        let mut world = World::new();
        System::setup(&mut MeleeAttackSystem, &mut world);
        let mut physics = PhysicsResource::default();
        let body = ball(&mut physics, at);
        world.insert(physics);
        let entity = world.create_entity().with(RigidBodyComponent(body)).build();
        let target = PerceivedTarget {
            entity,
            position: at,
            distance: 0.0,
            visible: true,
            since_seen: 0.0,
        };
        (world, target)
    }

    /// A striker at the origin facing +z, attacking a ball at `at` from
    /// `phase` with its body `locomotion`, after the system has run once:
    /// where it is in its swing, and what it asks of its body.
    fn struck_from(
        at: Point3<f32>,
        phase: StrikePhase,
        locomotion: LocomotionState,
    ) -> (StrikePhase, Asked) {
        let (mut world, target) = target_at(at);
        let striker = striker(&mut world, Point3::origin(), 0.0, phase, target, locomotion);
        MeleeAttackSystem.run_now(&world);
        let phase = world
            .read_storage::<MeleeAttack>()
            .get(striker)
            .unwrap()
            .phase;
        let intents = world.read_storage::<CharacterIntent>();
        let intent = intents.get(striker).unwrap();
        let asked = Asked {
            direction: intent.direction,
            sprint: intent.sprint,
            face: intent.face,
        };
        (phase, asked)
    }

    /// Two strikers on their feet either side of a ball between them, each
    /// where its rush would meet it, from `phases`, after the system has
    /// run once: where each is in its swing.
    fn struck_by_two(phases: [StrikePhase; 2]) -> [StrikePhase; 2] {
        let (mut world, target) = target_at(Point3::new(0.0, 0.0, 0.9));
        let on_feet = LocomotionState::default();
        let strikers = [
            striker(
                &mut world,
                Point3::origin(),
                0.0,
                phases[0],
                target,
                on_feet,
            ),
            striker(
                &mut world,
                Point3::new(0.0, 0.0, 1.8),
                std::f32::consts::PI,
                phases[1],
                target,
                on_feet,
            ),
        ];
        MeleeAttackSystem.run_now(&world);
        let attacks = world.read_storage::<MeleeAttack>();
        strikers.map(|striker| attacks.get(striker).unwrap().phase)
    }

    /// [`struck_from`], ready and on its feet.
    fn ready_at(at: Point3<f32>) -> (StrikePhase, Asked) {
        struck_from(at, StrikePhase::Ready, LocomotionState::default())
    }

    /// A striker lets its target find its feet: it begins nothing at one that
    /// is down, nor for a while after it is up.
    #[test]
    fn a_target_that_was_down_is_let_find_its_feet() {
        let (mut world, target) = target_at(Point3::new(0.0, 0.0, 0.9));
        world.insert(Time::fixed(1.0 / 60.0));
        let on_feet = LocomotionState::default();
        let ready = StrikePhase::Ready;
        let striker = striker(&mut world, Point3::origin(), 0.0, ready, target, on_feet);
        let run = |locomotion| {
            let state = CharacterState {
                locomotion,
                ..CharacterState::default()
            };
            world
                .write_storage::<CharacterState>()
                .insert(target.entity, state)
                .unwrap();
            MeleeAttackSystem.run_now(&world);
            let attacks = world.read_storage::<MeleeAttack>();
            attacks.get(striker).unwrap().phase
        };
        let down = LocomotionState::Down(Down::knocked(&on_feet, 2.0));
        assert_eq!(run(down), ready);
        let waited = (0..600)
            .take_while(|_| run(LocomotionState::default()) == ready)
            .count();
        assert!((1..600).contains(&waited), "held off for {waited} steps");
    }

    /// What another creature is dragging off is left to it, and a moment
    /// after it is free.
    #[test]
    fn a_target_being_dragged_is_not_struck() {
        let (mut world, target) = target_at(Point3::new(0.0, 0.0, 0.9));
        world.insert(Time::fixed(1.0 / 60.0));
        let ready = StrikePhase::Ready;
        let on_feet = LocomotionState::default();
        let striker = striker(&mut world, Point3::origin(), 0.0, ready, target, on_feet);
        let run = || {
            MeleeAttackSystem.run_now(&world);
            let attacks = world.read_storage::<MeleeAttack>();
            attacks.get(striker).unwrap().phase
        };
        world
            .write_storage::<Dragged>()
            .insert(
                target.entity,
                Dragged {
                    by: Point3::origin(),
                },
            )
            .unwrap();
        assert_eq!(run(), ready);
        world.write_storage::<Dragged>().remove(target.entity);
        let waited = (0..600).take_while(|_| run() == ready).count();
        assert!((30..600).contains(&waited), "held off for {waited} steps");
    }

    /// With its target in front, where its rush would meet it, a ready
    /// striker begins its swing and stands to throw it.
    #[test]
    fn a_striker_winds_up_at_a_target_its_rush_would_meet() {
        let (phase, intent) = ready_at(Point3::new(0.0, 0.0, 0.9));
        assert!(matches!(phase, StrikePhase::Winding { .. }), "{phase:?}");
        assert_eq!(intent.direction, Vector3::zeros());
    }

    /// Where their rushes would meet their target, two strikers take turns:
    /// one holds its blow while the other is in the middle of one, and of
    /// two ready at once, one begins.
    #[test]
    fn strikers_at_one_target_take_turns() {
        let winding = |phase| matches!(phase, StrikePhase::Winding { .. });
        for busy in [
            StrikePhase::Winding { elapsed: 0.1 },
            StrikePhase::Recovering {
                remaining: 0.1,
                stuck: false,
            },
        ] {
            let [phase, _] = struck_by_two([StrikePhase::Ready, busy]);
            assert_eq!(phase, StrikePhase::Ready, "beside one {busy:?}");
        }
        let both = struck_by_two([StrikePhase::Ready; 2]);
        assert_eq!(
            both.iter().filter(|&&phase| winding(phase)).count(),
            1,
            "{both:?}"
        );
    }

    /// With its target beside it, within its reach but not where its rush
    /// would meet it, a ready striker does not rush at the air, and goes
    /// where its brain takes it.
    #[test]
    fn beside_its_target_a_striker_does_not_rush_the_air() {
        let (phase, intent) = ready_at(Point3::new(-0.9, 0.0, 0.0));
        assert_eq!(phase, StrikePhase::Ready);
        assert_eq!(intent.direction, Vector3::x());
    }

    /// With its target within its rush a little off square, a ready striker
    /// winds up, turning to it.
    #[test]
    fn a_little_off_square_a_striker_turns_to_its_target_as_it_winds_up() {
        let at = Point3::new(0.4, 0.0, 0.9);
        let (phase, intent) = ready_at(at);
        assert!(matches!(phase, StrikePhase::Winding { .. }), "{phase:?}");
        assert_eq!(intent.direction, Vector3::zeros());
        assert!((intent.face.unwrap() - at.coords.normalize()).norm() < 1e-5);
    }

    /// A striker at the origin facing +z, in `phase`, and a ball at `at`
    /// going at `velocity`, after the system has run once.
    fn at_one_going(
        at: Point3<f32>,
        velocity: Vector3<f32>,
        phase: StrikePhase,
    ) -> (StrikePhase, Asked) {
        let (mut world, target) = target_at(at);
        {
            let body = world
                .read_storage::<RigidBodyComponent>()
                .get(target.entity)
                .unwrap()
                .0;
            let mut physics = world.write_resource::<PhysicsResource>();
            physics
                .world
                .set_body_velocity(body, velocity, Vector3::zeros());
        }
        let on_feet = LocomotionState::default();
        let striker = striker(&mut world, Point3::origin(), 0.0, phase, target, on_feet);
        MeleeAttackSystem.run_now(&world);
        let phase = world
            .read_storage::<MeleeAttack>()
            .get(striker)
            .unwrap()
            .phase;
        let intents = world.read_storage::<CharacterIntent>();
        let intent = intents.get(striker).unwrap();
        let asked = Asked {
            direction: intent.direction,
            sprint: intent.sprint,
            face: intent.face,
        };
        (phase, asked)
    }

    /// A target about to run across its front is wound up at before it gets
    /// there; one standing where that one is, or running away, is not.
    #[test]
    fn a_striker_winds_up_at_where_its_target_will_be() {
        // The wind-up is 0.4 s and the rush some 0.2 s: at 6 m/s the ball is
        // in front of the striker as it arrives.
        let at = Point3::new(-3.6, 0.0, 0.95);
        let (phase, intent) = at_one_going(at, Vector3::x() * 6.0, StrikePhase::Ready);
        assert!(matches!(phase, StrikePhase::Winding { .. }), "{phase:?}");
        let face = intent.face.unwrap();
        assert!(face.z > 0.9, "it turns to where they meet: {face:?}");
        for velocity in [Vector3::zeros(), -Vector3::x() * 6.0] {
            let (phase, _) = at_one_going(at, velocity, StrikePhase::Ready);
            assert_eq!(phase, StrikePhase::Ready, "at one going {velocity:?}");
        }
    }

    /// Winding up at a target that gets away, a striker goes after it.
    #[test]
    fn a_striker_follows_a_target_that_gets_away_as_it_winds_up() {
        let winding = StrikePhase::Winding { elapsed: 0.1 };
        let away = Vector3::z() * 8.0;
        let (phase, intent) = at_one_going(Point3::new(0.0, 0.0, 0.9), away, winding);
        assert!(matches!(phase, StrikePhase::Winding { .. }), "{phase:?}");
        assert!((intent.direction - Vector3::z()).norm() < 1e-5);
    }

    /// With its target in front but too near for its body to get up to
    /// speed, a ready striker does not rush it, and goes where its brain
    /// takes it (back to where it can).
    #[test]
    fn too_near_its_target_a_striker_does_not_rush_it() {
        let (phase, intent) = ready_at(Point3::new(0.0, 0.0, 0.7));
        assert_eq!(phase, StrikePhase::Ready);
        assert_eq!(intent.direction, Vector3::x());
    }

    /// Rushing, a striker drives its body the way it faced as it threw the
    /// blow, as fast as it can, wherever its target has gone.
    #[test]
    fn a_rushing_striker_drives_the_way_it_threw_as_fast_as_it_can() {
        let along = Vector3::new(0.6, 0.0, 0.8);
        let rushing = StrikePhase::Rushing {
            elapsed: 0.0,
            seconds: 0.2,
            along,
        };
        let (phase, intent) = struck_from(
            Point3::new(-0.9, 0.0, 0.0),
            rushing,
            LocomotionState::default(),
        );
        assert!(matches!(phase, StrikePhase::Rushing { .. }), "{phase:?}");
        assert_eq!(intent.direction, along);
        assert!(intent.sprint, "{intent:?}");
        assert_eq!(intent.face, None);
    }

    /// A stooper 3 m over a ball and off to one side, facing away from it,
    /// from `phase`, after the system has run a frame: where it is in its
    /// swing, what it asks of its body, and the way to the ball.
    fn stooped_from(phase: StrikePhase) -> (StrikePhase, Asked, Vector3<f32>) {
        let at = Point3::new(0.4, 0.0, 0.0);
        let (mut world, target) = target_at(at);
        let from = Point3::new(0.0, 3.0, 0.0);
        let on_feet = LocomotionState::default();
        let stooper = striker(
            &mut world,
            from,
            std::f32::consts::PI,
            phase,
            target,
            on_feet,
        );
        world
            .write_storage::<MeleeAttack>()
            .get_mut(stooper)
            .unwrap()
            .rush = Rush {
            aim: RushAim::AtTarget,
            carry: 4.0,
            ..RUSH
        };
        world.insert(Time::fixed(1.0 / 60.0));
        MeleeAttackSystem.run_now(&world);
        let phase = world
            .read_storage::<MeleeAttack>()
            .get(stooper)
            .unwrap()
            .phase;
        let intents = world.read_storage::<CharacterIntent>();
        let intent = intents.get(stooper).unwrap();
        let asked = Asked {
            direction: intent.direction,
            sprint: intent.sprint,
            face: intent.face,
        };
        (phase, asked, (at - from).normalize())
    }

    /// A stooper over its target begins its swing whichever way it faces,
    /// hanging where it is turned to its target, and throws its body
    /// straight down at it.
    #[test]
    fn a_stoop_is_thrown_straight_at_its_target_whichever_way_it_faces() {
        let (phase, intent, _) = stooped_from(StrikePhase::Ready);
        assert!(matches!(phase, StrikePhase::Winding { .. }), "{phase:?}");
        assert_eq!(intent.direction, Vector3::zeros());
        assert_eq!(intent.face, Some(Vector3::x()));

        let (phase, intent, toward) = stooped_from(StrikePhase::Winding { elapsed: 0.39 });
        let StrikePhase::Rushing { along, .. } = phase else {
            panic!("the wind-up must expire into a stoop: {phase:?}");
        };
        assert!((along - toward).norm() < 1e-4, "{along:?}, not {toward:?}");
        assert_eq!(intent.direction, along);
    }

    /// Recovering from a lunge, a striker stands where it is; recovering
    /// from a stoop, it goes where its brain takes it.
    #[test]
    fn after_a_lunge_a_striker_stands_and_after_a_stoop_it_flies_on() {
        let recovering = StrikePhase::Recovering {
            remaining: 0.3,
            stuck: false,
        };
        let (_, lunger) = struck_from(
            Point3::new(0.0, 0.0, 0.9),
            recovering,
            LocomotionState::default(),
        );
        assert_eq!(lunger.direction, Vector3::zeros());
        let (_, stooper, _) = stooped_from(recovering);
        assert_eq!(stooper.direction, Vector3::x());
    }

    /// Dead, a striker drops the blow it was throwing.
    #[test]
    fn a_dead_striker_throws_nothing() {
        let (mut world, target) = target_at(Point3::new(0.0, 0.0, 0.9));
        let on_feet = LocomotionState::default();
        let winding = StrikePhase::Winding { elapsed: 0.1 };
        let striker = striker(&mut world, Point3::origin(), 0.0, winding, target, on_feet);
        world
            .write_storage::<Dead>()
            .insert(striker, Dead::lingering(5.0))
            .unwrap();
        MeleeAttackSystem.run_now(&world);
        let attacks = world.read_storage::<MeleeAttack>();
        assert_eq!(attacks.get(striker).unwrap().phase, StrikePhase::Ready);
    }

    /// Knocked down, a striker throws nothing, though its rush would meet
    /// its target.
    #[test]
    fn a_striker_knocked_down_strikes_at_nothing() {
        let down = LocomotionState::Down(Down::knocked(&LocomotionState::default(), 2.0));
        let (phase, _) = struck_from(Point3::new(0.0, 0.0, 0.9), StrikePhase::Ready, down);
        assert_eq!(phase, StrikePhase::Ready);
    }
}
