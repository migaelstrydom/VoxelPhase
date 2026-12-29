//! A creature's hold on somebody by a joint, and how they tug free of it.
//!
//! ```text
//!   CharacterIntent ──each jump of theirs──▶ Hold::struggle: a tug, which
//!                                            uses the jump up and heaves the
//!                                            two of them; the last one breaks
//!                                            the hold, and is jumped
//! ```
//!
//! Whose hold it is says what the joint is like, how many tugs break it, and
//! what else makes it let go.

use nalgebra::Vector3;
use specs::Entity;

use crate::character::CharacterIntent;
use crate::physics::{ConstraintHandle, ConstraintKind, PhysicsWorld, RigidBodyHandle};
use crate::systems::PHYSICS_STEP;

/// How fast a tug heaves the holder and its victim off the ground together,
/// m/s: a few centimetres, and well under what cracks a shell.
const HEAVE: f32 = 1.0;

/// A creature's hold on somebody.
#[derive(Clone, Copy, Debug)]
pub(super) struct Hold {
    /// Whom it holds.
    pub victim: Entity,
    /// The joint that has them.
    joint: ConstraintHandle,
    /// The holder's body and theirs.
    bodies: [RigidBodyHandle; 2],
    /// How often they have tugged at it, and how many tugs break it.
    tugs: u32,
    tugs_to_free: u32,
    /// Seconds since they last tugged, or since it took hold.
    since_tug: f32,
}

impl Hold {
    /// Fasten `victim`, whose body is `held`, to the body `holder` by
    /// `joint`, until `tugs_to_free` tugs break it.
    pub fn take(
        physics: &mut PhysicsWorld,
        holder: RigidBodyHandle,
        (victim, held): (Entity, RigidBodyHandle),
        joint: ConstraintKind,
        tugs_to_free: u32,
    ) -> Self {
        Self {
            victim,
            joint: physics.create_constraint(joint),
            bodies: [holder, held],
            tugs: 0,
            tugs_to_free,
            since_tug: 0.0,
        }
    }

    /// The joint that has them.
    pub fn joint(&self) -> ConstraintHandle {
        self.joint
    }

    /// The body it holds.
    pub fn held(&self) -> RigidBodyHandle {
        self.bodies[1]
    }

    /// Seconds since its victim last tugged at it, or since it took hold.
    pub fn since_tug(&self) -> f32 {
        self.since_tug
    }

    /// How near its victim is to breaking it, from 0 to 1.
    pub fn loosened(&self) -> f32 {
        self.tugs as f32 / self.tugs_to_free.max(1) as f32
    }

    /// What a hold by a ball joint pulled its victim with in the last physics
    /// step, N, in the world.
    pub fn pulled(&self, physics: &PhysicsWorld) -> Vector3<f32> {
        let impulses = physics
            .constraint(self.joint)
            .map(|joint| &joint.warm_impulses[..]);
        match impulses {
            // A ball joint's rows run along the world's axes.
            Some(&[x, y, z]) => Vector3::new(x, y, z) / PHYSICS_STEP,
            _ => Vector3::zeros(),
        }
    }

    /// `dt` more of its victim struggling as `intent` says: a jump of theirs
    /// is a tug. Returns whether that broke it, and then the jump is theirs
    /// to make. Any before is spent on the hold: made against it, it would
    /// tear at the holder as hard as a deadly blow.
    pub fn struggle(
        &mut self,
        dt: f32,
        intent: Option<&mut CharacterIntent>,
        physics: &mut PhysicsWorld,
    ) -> bool {
        self.since_tug += dt;
        let Some(intent) = intent.filter(|intent| intent.jump) else {
            return false;
        };
        self.tugs += 1;
        self.since_tug = 0.0;
        if self.tugs >= self.tugs_to_free {
            return true;
        }
        intent.jump = false;
        for body in self.bodies {
            let mass = physics.body(body).map_or(0.0, |body| body.mass());
            physics.apply_impulse(body, Vector3::y() * mass * HEAVE);
        }
        false
    }

    /// Let them go.
    pub fn release(self, physics: &mut PhysicsWorld) {
        physics.remove_constraint(self.joint);
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Point3;
    use specs::{Builder, World, WorldExt};

    use super::*;
    use crate::debug::DebugLines;
    use crate::physics::bench_harness::geometry::EmptyGeometry;
    use crate::physics::{ColliderDesc, RigidBodyDesc, SequentialStepper, Stepper};

    /// A ball hanging by a joint from a fixed one over it, held until 3
    /// tugs, and its mass.
    fn hanging() -> (PhysicsWorld, Hold, f32) {
        let mut physics = PhysicsWorld::default();
        let holder =
            physics.create_body(RigidBodyDesc::static_body().position(Point3::new(0.0, 5.0, 0.0)));
        let held =
            physics.create_body(RigidBodyDesc::dynamic().position(Point3::new(0.0, 4.0, 0.0)));
        physics.attach_collider(held, ColliderDesc::sphere(0.3).density(500.0));
        let joint = ConstraintKind::BallJoint {
            body_a: Some(holder),
            body_b: held,
            local_anchor_a: Vector3::zeros(),
            anchor_velocity: Vector3::zeros(),
            local_anchor_b: Vector3::y(),
            compliance: 0.0,
            max_impulse: f32::INFINITY,
        };
        let victim = World::new().create_entity().build();
        let mass = physics.body(held).unwrap().mass();
        let hold = Hold::take(&mut physics, holder, (victim, held), joint, 3);
        (physics, hold, mass)
    }

    /// Each jump but the last is spent on the hold; the last breaks it and is
    /// theirs to make.
    #[test]
    fn jumps_are_tugs_and_the_last_is_jumped() {
        let (mut physics, mut hold, _) = hanging();
        let mut jump = |hold: &mut Hold| {
            let mut intent = CharacterIntent {
                jump: true,
                ..CharacterIntent::default()
            };
            let free = hold.struggle(0.1, Some(&mut intent), &mut physics);
            (free, intent.jump)
        };
        assert_eq!(jump(&mut hold), (false, false));
        assert_eq!(hold.since_tug(), 0.0);
        assert!((hold.loosened() - 1.0 / 3.0).abs() < 1e-6);
        assert_eq!(jump(&mut hold), (false, false));
        assert_eq!(jump(&mut hold), (true, true));

        // Standing still is no tug.
        let still = &mut CharacterIntent::default();
        let since = hold.since_tug();
        assert!(!hold.struggle(0.1, Some(still), &mut physics));
        assert!(hold.since_tug() > since);
    }

    /// What it pulls with is what it takes to hold up what hangs from it.
    #[test]
    fn it_pulls_as_hard_as_its_victim_weighs() {
        let (mut physics, hold, mass) = hanging();
        let mut stepper = SequentialStepper::new(PHYSICS_STEP, 12);
        let mut lines = DebugLines::default();
        for _ in 0..30 {
            physics.wake_body(hold.held());
            stepper.step(
                &mut physics,
                1.0 / 60.0,
                &EmptyGeometry,
                &[],
                &[],
                &mut lines,
            );
        }
        let weight = mass * -physics.config().gravity.y;
        let pulled = hold.pulled(&physics);
        assert!(
            (pulled.y - weight).abs() < 0.05 * weight && pulled.xz().norm() < 0.05 * weight,
            "pulled with {pulled:?} against {weight} N"
        );
        hold.release(&mut physics);
        assert_eq!(hold.pulled(&physics), Vector3::zeros());
    }
}
