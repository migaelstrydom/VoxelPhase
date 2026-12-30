//! A heavy hop on the spot, whose landing sets off a ring of shock.
//!
//! ```text
//!   Ready ──▶ Winding ──────▶ Hopping ─────▶ Recovering ──▶ Ready
//!     │       it stands and   CharacterIntent   it stands      it rests
//!     │       gathers itself  ::leap, straight
//!     │       down            up; as it lands,
//!     │                       a ShockRing
//!     └ its target is on its level, too far off to strike with its body
//!       (`MeleeAttack::reach`) and near enough for the ring
//! ```
//!
//! It neither strikes while it slams nor slams while it strikes. It hops where
//! it stands, so it slams at a brink as readily as anywhere, and is no
//! further from it.

use nalgebra::Vector3;
use specs::{
    Component, DenseVecStorage, Entities, Join, LendJoin, Read, ReadStorage, System, Write,
    WriteStorage,
};

use super::brain::{Behaviour, Brain};
use super::melee::MeleeAttack;
use super::perception::{PerceivedTarget, Perception};
use super::shock_ring::{Land, ShockRing, ShockRingConfig};
use crate::character::{CharacterIntent, CharacterState, Dragged, LocomotionState};
use crate::components::RigidBodyComponent;
use crate::damage::Dead;
use crate::debug::DebugLog;
use crate::physics::bench_harness::geometry::EmptyGeometry;
use crate::physics::StaticGeometry;
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::time::Time;
use crate::water::WaterWorld;

/// How far over or under it, m, its target may be: further, the ground
/// between them is no way for a ring to run.
const ON_ITS_LEVEL: f32 = 2.0;

/// Seconds it has to leave the ground once it has pushed off: held down for
/// longer, it does not hop.
const LEAVES_WITHIN: f32 = 0.3;

/// How much longer than its hop takes on the level it may be in the air, as a
/// multiple: any longer, it has fallen off something, and lands as anything
/// does.
const FELL_AFTER: f32 = 1.5;

/// Seconds, more than any frame, it is kept from striking at a time while it
/// slams.
const HOLDS_OFF: f32 = 0.2;

/// How a creature slams the ground.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlamConfig {
    /// How near, m, its target is before it slams.
    pub within: f32,
    /// Seconds it gathers itself down before it hops: the warning.
    pub windup: f32,
    /// How high it hops, m.
    pub rise: f32,
    /// Seconds it stands still after it lands.
    pub recovery: f32,
    /// Seconds after that before it slams again, in which it comes on.
    pub rest: f32,
    /// What its landing sets off.
    pub ring: ShockRingConfig,
}

impl SlamConfig {
    /// How fast it leaves the ground, m/s.
    fn takeoff(&self, gravity: f32) -> f32 {
        (2.0 * gravity * self.rise).sqrt()
    }

    /// Seconds its hop takes on the level.
    fn flight(&self, gravity: f32) -> f32 {
        2.0 * self.takeoff(gravity) / gravity
    }
}

/// Where a creature is in its slam. Every `elapsed` counts up, and every
/// `remaining` down.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Phase {
    /// Free to begin one, in `remaining` seconds.
    Ready { remaining: f32 },
    /// Committed, and cannot be called off.
    Winding { elapsed: f32 },
    /// Pushed off, and `up` once it has left the ground.
    Hopping { elapsed: f32, up: bool },
    /// Down again, and standing.
    Recovering { remaining: f32 },
}

/// What a creature that slams does now.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Now {
    Nothing,
    PushesOff,
    Lands,
}

/// A creature that slams the ground.
#[derive(Component, Debug, Clone)]
#[storage(DenseVecStorage)]
pub struct Slam {
    config: SlamConfig,
    phase: Phase,
}

impl Slam {
    pub fn new(config: SlamConfig) -> Self {
        Self {
            config,
            phase: Phase::Ready { remaining: 0.0 },
        }
    }

    /// Whether it is in the middle of one, and goes nowhere of its own.
    pub fn is_committed(&self) -> bool {
        !matches!(self.phase, Phase::Ready { .. })
    }

    /// How far it has gathered itself down on its legs to hop, in `[0, 1]`.
    pub fn gathered(&self) -> f32 {
        match self.phase {
            Phase::Winding { elapsed } => (elapsed / self.config.windup).clamp(0.0, 1.0),
            _ => 0.0,
        }
    }

    /// `dt` more of it: `wanted` if there is cause to begin one, on its feet if
    /// `on_foot`, and in the air for `flight` seconds by a hop.
    fn advance(&mut self, dt: f32, wanted: bool, on_foot: bool, flight: f32) -> Now {
        let config = &self.config;
        let recovering = Phase::Recovering {
            remaining: config.recovery,
        };
        let (phase, now) = match self.phase {
            Phase::Ready { remaining } if remaining <= 0.0 && wanted && on_foot => {
                (Phase::Winding { elapsed: 0.0 }, Now::Nothing)
            }
            Phase::Ready { remaining } => (
                Phase::Ready {
                    remaining: (remaining - dt).max(0.0),
                },
                Now::Nothing,
            ),
            Phase::Winding { elapsed } if elapsed + dt < config.windup => (
                Phase::Winding {
                    elapsed: elapsed + dt,
                },
                Now::Nothing,
            ),
            // The ground went from under it.
            Phase::Winding { .. } if !on_foot => (recovering, Now::Nothing),
            Phase::Winding { .. } => (
                Phase::Hopping {
                    elapsed: 0.0,
                    up: false,
                },
                Now::PushesOff,
            ),
            Phase::Hopping { elapsed, up: true } if on_foot => {
                let hopped = elapsed <= FELL_AFTER * flight;
                (recovering, if hopped { Now::Lands } else { Now::Nothing })
            }
            Phase::Hopping { elapsed, up: false } if on_foot && elapsed > LEAVES_WITHIN => {
                (recovering, Now::Nothing)
            }
            Phase::Hopping { elapsed, up } => (
                Phase::Hopping {
                    elapsed: elapsed + dt,
                    up: up || !on_foot,
                },
                Now::Nothing,
            ),
            Phase::Recovering { remaining } if remaining > dt => (
                Phase::Recovering {
                    remaining: remaining - dt,
                },
                Now::Nothing,
            ),
            Phase::Recovering { .. } => (
                Phase::Ready {
                    remaining: config.rest,
                },
                Now::Nothing,
            ),
        };
        self.phase = phase;
        now
    }
}

/// Has creatures slam the ground, and sets off the rings.
///
/// Runs once the creature's brain has said where it goes, which this
/// overrules, and its body's blow has had first call on it; and before
/// anything takes it there.
pub struct SlamSystem;

impl<'a> System<'a> for SlamSystem {
    type SystemData = (
        Entities<'a>,
        Read<'a, Time>,
        Read<'a, PhysicsResource>,
        Option<Read<'a, TerrainWorld>>,
        Option<Read<'a, WaterWorld>>,
        ReadStorage<'a, Brain>,
        ReadStorage<'a, Perception>,
        ReadStorage<'a, RigidBodyComponent>,
        ReadStorage<'a, CharacterState>,
        ReadStorage<'a, Dragged>,
        ReadStorage<'a, Dead>,
        WriteStorage<'a, Slam>,
        WriteStorage<'a, MeleeAttack>,
        WriteStorage<'a, CharacterIntent>,
        WriteStorage<'a, ShockRing>,
        Write<'a, DebugLog>,
    );

    fn run(&mut self, data: Self::SystemData) {
        let (
            entities,
            time,
            physics,
            terrain,
            water,
            brains,
            perceptions,
            bodies,
            states,
            dragged,
            deads,
            mut slams,
            mut attacks,
            mut intents,
            mut rings,
            mut log,
        ) = data;
        let dt = time.delta_seconds();
        let gravity = physics.world.config().gravity.norm();
        let land = Land {
            world: &physics.world,
            scenery: match terrain.as_deref() {
                Some(terrain) => terrain as &dyn StaticGeometry,
                None => &EmptyGeometry,
            },
            water: water.as_ref().map(|water| water.query()),
        };
        let mut landed = Vec::new();

        for (entity, slam, brain, perception, body, state, intent, mut attack) in (
            &entities,
            &mut slams,
            &brains,
            &perceptions,
            &bodies,
            &states,
            &mut intents,
            (&mut attacks).maybe(),
        )
            .join()
        {
            let Some(me) = physics.world.body(body.0) else {
                continue;
            };
            // Knocked down, or dead, it drops what it was doing.
            if deads.contains(entity) || !state.locomotion.in_control() {
                *slam = Slam::new(slam.config);
                continue;
            }
            let up_for_it = |target: &PerceivedTarget| {
                let off = target.position - me.position();
                let striking = attack.as_ref().map_or(0.0, |attack| attack.reach);
                target.visible
                    && (striking..=slam.config.within).contains(&off.xz().norm())
                    && off.y.abs() <= ON_ITS_LEVEL
                    && !dragged.contains(target.entity)
                    && states
                        .get(target.entity)
                        .map_or(true, |state| state.locomotion.in_control())
            };
            let fighting = matches!(
                brain.behaviour,
                Behaviour::Chasing | Behaviour::Attacking { .. }
            );
            let striking = attack.as_ref().is_some_and(|attack| attack.is_committed());
            let wanted = fighting && !striking && perception.target.as_ref().is_some_and(up_for_it);
            let on_foot = matches!(state.locomotion, LocomotionState::OnFoot(_));

            let now = slam.advance(dt, wanted, on_foot, slam.config.flight(gravity));
            if !slam.is_committed() {
                continue;
            }
            if let Some(attack) = &mut attack {
                attack.holds_off = attack.holds_off.max(HOLDS_OFF);
            }
            intent.direction = Vector3::zeros();
            intent.leap =
                (now == Now::PushesOff).then(|| Vector3::y() * slam.config.takeoff(gravity));
            if now == Now::Lands {
                landed.extend(ShockRing::set_off(
                    slam.config.ring,
                    &land,
                    me.position(),
                    body.0,
                ));
            }
            log.add(
                format!("Creature/{}/Slamming", entity.id()),
                format!("{:?}", slam.phase),
            );
        }
        for ring in landed {
            entities.build_entity().with(ring, &mut rings).build();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::creature::punch::Punch;

    const DT: f32 = 1.0 / 60.0;
    const FLIGHT: f32 = 0.7;
    const CONFIG: SlamConfig = SlamConfig {
        within: 8.0,
        windup: 0.8,
        rise: 0.6,
        recovery: 1.0,
        rest: 3.0,
        ring: ShockRingConfig {
            speed: 8.0,
            reach: 10.0,
            near: Punch { speed: 7.0 },
            far: Punch { speed: 2.0 },
        },
    };

    /// When, s, it pushes off and lands in the first `seconds`, with cause to
    /// slam all the while, leaving the ground if it `leaves` and staying in the
    /// air for `air` seconds.
    fn slammed(seconds: f32, leaves: bool, air: f32) -> Vec<(Now, f32)> {
        let mut slam = Slam::new(CONFIG);
        let mut done = Vec::new();
        let mut off = None;
        for frame in 0..(seconds / DT) as usize {
            let now = frame as f32 * DT;
            let flying = off.is_some_and(|off| now > off && now < off + air);
            match slam.advance(DT, true, !flying, FLIGHT) {
                Now::Nothing => {}
                happens => {
                    done.push((happens, now));
                    off = (happens == Now::PushesOff && leaves).then_some(now);
                }
            }
        }
        done
    }

    /// It warns, hops, lands, and does not slam again before it has rested.
    #[test]
    fn it_warns_hops_and_rests() {
        let done = slammed(8.0, true, FLIGHT);
        let [(Now::PushesOff, off), (Now::Lands, down), (Now::PushesOff, again), ..] = done[..]
        else {
            panic!("{done:?}");
        };
        assert!((off - CONFIG.windup).abs() < 3.0 * DT, "{off}");
        assert!((down - off - FLIGHT).abs() < 3.0 * DT, "{down}");
        let between = CONFIG.recovery + CONFIG.rest + CONFIG.windup;
        assert!((again - down - between).abs() < 5.0 * DT, "{again}");
    }

    /// Held to the ground, or off a brink, it lands on nothing it can shake.
    #[test]
    fn it_shakes_nothing_unless_it_hopped() {
        for (leaves, air) in [(false, 0.0), (true, 2.0 * FLIGHT)] {
            let done = slammed(4.0, leaves, air);
            assert_eq!(done.len(), 1, "{done:?}");
        }
    }

    /// Its hop rises as high as it is meant to.
    #[test]
    fn it_hops_as_high_as_it_says() {
        let speed = CONFIG.takeoff(9.81);
        let half = 0.5 * CONFIG.flight(9.81);
        let rise = speed * half - 0.5 * 9.81 * half * half;
        assert!((rise - CONFIG.rise).abs() < 1e-4, "{rise}");
    }
}
