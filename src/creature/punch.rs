//! What a blow gives beyond the momentum its striker brings.
//!
//! ```text
//!   MeleeAttackSystem ─► rush ─► PhysicsSyncSystem ─► PhysicsWorld::hits_on(striker)
//!                                                             │ the first body met
//!                                                             ▼
//!                       HarmSystem ◄── shoves_on ◄── PunchSystem: PhysicsWorld::strike
//! ```
//!
//! A creature strikes with its body, and a collision gives no more than the
//! striker's weight and speed hold: a fish of 16 kg hardly moves a player.
//! So a blow is also a blast in small, set off by touch: [`Punch`] says what
//! change of speed it is to give, and what the collision fell short of it is
//! added, as momentum nothing pays for. Everything else about it is the
//! collision's: whether it lands, on what, and how squarely.

use nalgebra::Vector3;
use specs::{Join, ReadStorage, System, Write, WriteStorage};

use super::melee::{MeleeAttack, StrikePhase};
use crate::components::RigidBodyComponent;
use crate::physics::{Hit, PhysicsWorld, RigidBodyHandle, Shove};
use crate::systems::PhysicsResource;

/// How much of its rush's speed a striker closes at, square on, in a blow
/// that lands in full, as a share. Slower or more glancing, it gives less in
/// proportion.
const LANDS_IN_FULL: f32 = 0.6;

/// The least share of its punch a touch gives and is a blow: under it, the
/// striker brushed past, and its blow is still to land.
const BRUSH: f32 = 0.25;

/// The weight a punch is stated for, kg: about the player's. What weighs
/// more is moved by as much less; what weighs less goes no faster.
const STATED_FOR: f32 = 56.0;

/// How far up a blow throws what it lands on, as a share of how far along:
/// enough to take the weight off its feet.
const LIFT: f32 = 0.2;

/// How hard a creature's blow hits, whatever the creature weighs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Punch {
    /// The change of speed a blow that lands in full gives a body of the
    /// player's weight, m/s, along the rush: what `HarmConfig`'s bands are
    /// stated in. One that runs into the blow is stopped harder, and is
    /// harmed no more.
    pub speed: f32,
}

/// The way (unit length) a blow along `along` (level, unit length) throws what
/// it lands on.
pub(super) fn lifted(along: Vector3<f32>) -> Vector3<f32> {
    (along + Vector3::y() * LIFT).normalize()
}

impl Punch {
    /// The change of speed it gives a body of `mass`, landing in full, m/s.
    pub(super) fn speed_for(&self, mass: f32) -> f32 {
        self.speed * (STATED_FOR / mass).min(1.0)
    }

    /// What this makes of `hit`, by which `striker` met another body on a
    /// rush along `along` (unit length) at up to `rush_speed`: the shove
    /// that completes it, and whether the blow landed. It did not on a body
    /// it brushed past, which it shoves with nothing. `None` if it met no
    /// body that moves.
    fn on(
        &self,
        world: &PhysicsWorld,
        striker: RigidBodyHandle,
        hit: &Hit,
        along: Vector3<f32>,
        rush_speed: f32,
    ) -> Option<(Shove, bool)> {
        let struck = if hit.body_b == striker {
            hit.body_a?
        } else {
            hit.body_b
        };
        let body = world.body(struck).filter(|body| body.is_dynamic())?;
        let square = hit.side(struck)?.push().dot(&along);
        let share = (hit.approach * square / (LANDS_IN_FULL * rush_speed)).min(1.0);
        let landed = share >= BRUSH;
        let mass = body.mass();
        let given = (hit.delta_v(mass) * square).max(0.0);
        let wanted = if landed {
            self.speed_for(mass) * share
        } else {
            0.0
        };
        let level = Vector3::new(along.x, 0.0, along.z).try_normalize(1e-4)?;
        let shove = Shove {
            body: struck,
            impulse: lifted(level) * (wanted - given).max(0.0) * mass,
            point: hit.point,
            completes: given,
            by: Some(striker),
            judged_at_most: self.speed,
            pressure: 0.0,
        };
        Some((shove, landed))
    }
}

/// Lands the blows of rushing strikers: each once, on the first body it
/// meets more than glancingly. Whatever else a rush runs into is struck
/// too, with nothing added, so that harm knows the collision for a strike's.
///
/// Runs on the step's hits, before harm judges them, so that the collision
/// and the punch are judged as the one blow they are.
pub struct PunchSystem;

impl<'a> System<'a> for PunchSystem {
    type SystemData = (
        Write<'a, PhysicsResource>,
        WriteStorage<'a, MeleeAttack>,
        ReadStorage<'a, RigidBodyComponent>,
    );

    fn run(&mut self, (mut physics, mut attacks, bodies): Self::SystemData) {
        for (attack, striker) in (&mut attacks, &bodies).join() {
            attack.landed = None;
            let StrikePhase::Rushing { along, .. } = attack.phase else {
                continue;
            };
            let world = &mut physics.world;
            let met: Vec<(Shove, bool)> = world
                .hits_on(striker.0)
                .filter_map(|hit| {
                    attack
                        .punch
                        .on(world, striker.0, hit, along, attack.rush.speed)
                })
                .collect();
            for (mut shove, landed) in met {
                if landed && std::mem::take(&mut attack.armed) {
                    attack.landed = Some(shove.body);
                } else {
                    shove.impulse = Vector3::zeros();
                }
                world.strike(shove);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Point3;

    use super::*;
    use crate::debug::DebugLines;
    use crate::physics::bench_harness::geometry::EmptyGeometry;
    use crate::physics::{ColliderDesc, PhysicsConfig, RigidBodyDesc, SequentialStepper, Stepper};

    const RUSH_SPEED: f32 = 5.0;

    /// A ball of `mass` at `at`, 0.5 m across, going at `velocity`, in a
    /// world with no gravity.
    fn ball(
        world: &mut PhysicsWorld,
        mass: f32,
        at: Point3<f32>,
        velocity: Vector3<f32>,
    ) -> RigidBodyHandle {
        let volume = 4.0 / 3.0 * std::f32::consts::PI * 0.25_f32.powi(3);
        let body = world.create_body(
            RigidBodyDesc::dynamic()
                .position(at)
                .linear_velocity(velocity)
                .gravity_scale(0.0),
        );
        world.attach_collider(
            body,
            ColliderDesc::sphere(0.25)
                .density(mass / volume)
                .restitution(0.0),
        );
        body
    }

    /// The change of speed along +x a striker of 16 kg gives a ball of
    /// `mass`, `across` metres off its line, striking it at `speed` with a
    /// punch of 4 m/s, and the shove its punch was.
    fn struck(mass: f32, across: f32, speed: f32) -> (f32, Option<Shove>) {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let along = Vector3::x();
        let striker = ball(&mut world, 16.0, Point3::origin(), along * speed);
        let target = ball(
            &mut world,
            mass,
            Point3::new(0.6, 0.0, across),
            Vector3::zeros(),
        );
        let punch = Punch { speed: 4.0 };
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let mut debug = DebugLines::default();
        for _ in 0..30 {
            stepper.step(&mut world, 1.0 / 60.0, &EmptyGeometry, &[], &[], &mut debug);
            let shove = world
                .hits_on(striker)
                .find_map(|hit| punch.on(&world, striker, hit, along, RUSH_SPEED));
            if let Some((shove, landed)) = shove {
                if !landed {
                    return (0.0, None);
                }
                world.strike(shove);
                let given = world.body(target).unwrap().linear_velocity().x;
                return (given, Some(shove));
            }
        }
        (world.body(target).unwrap().linear_velocity().x, None)
    }

    /// However light the striker, a blow that lands in full gives a body of
    /// the player's weight what its punch says, most of it added.
    #[test]
    fn a_light_strikers_blow_gives_what_its_punch_says() {
        let (given, shove) = struck(STATED_FOR, 0.0, RUSH_SPEED);
        assert!((given - 4.0).abs() < 0.25, "{given}");
        let shove = shove.unwrap();
        assert!((shove.completes - 1.1).abs() < 0.2, "{shove:?}");
        let total = shove.impulse.norm() / STATED_FOR + shove.completes;
        assert!((total - 4.0).abs() < 1e-3, "{total}");
    }

    /// What is heavier is moved by as much less, and what is lighter flies
    /// no faster than its punch.
    #[test]
    fn a_punch_moves_the_heavy_less_and_the_light_no_faster() {
        let (heavy, _) = struck(10.0 * STATED_FOR, 0.0, RUSH_SPEED);
        assert!((0.3..0.5).contains(&heavy), "{heavy}");
        let (light, _) = struck(8.0, 0.0, RUSH_SPEED);
        assert!((3.2..4.5).contains(&light), "{light}");
    }

    /// A glancing blow gives less than one square on, and a brush is none.
    #[test]
    fn a_glancing_blow_gives_less_and_a_brush_none() {
        let (square, _) = struck(STATED_FOR, 0.0, RUSH_SPEED);
        let (glancing, shove) = struck(STATED_FOR, 0.4, RUSH_SPEED);
        let share = shove.unwrap().impulse.norm() / STATED_FOR;
        assert!(share < 0.9 * (square - 1.0), "{share} against {square}");
        assert!(glancing < square, "{glancing} against {square}");
        assert!(struck(STATED_FOR, 0.47, RUSH_SPEED).1.is_none());
    }
}
