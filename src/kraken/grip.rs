//! Its hold on its quarry: a ball joint to a point in the world that carries
//! them under. The joint's end stands where they were carried to by the last
//! frame, and is given the speed that carries them on, as a ledge's `Grip` is.

use std::f32::consts::PI;

use nalgebra::{Point3, Vector3};

use super::config::KrakenConfig;
use crate::physics::{ConstraintHandle, ConstraintKind, PhysicsWorld, RigidBodyHandle};
use crate::utils::math::smoothstep;

/// How far down it jerks them as it squeezes, m, and how often a second.
const JERK: f32 = 0.12;
const JERK_RATE: f32 = 3.0;

/// The kraken's hold on somebody.
#[derive(Debug, Clone, Copy)]
pub struct Grip {
    joint: ConstraintHandle,
    /// Where it took them.
    taken_at: Point3<f32>,
    /// How far down it takes them from there, m.
    plunge: f32,
    /// Where it has carried them to by the end of this frame.
    carried: Point3<f32>,
}

impl Grip {
    /// Take hold of `body` where it is, to pull it `plunge` m down. `None` if
    /// the body is gone.
    pub fn take(physics: &mut PhysicsWorld, body: RigidBodyHandle, plunge: f32) -> Option<Self> {
        let at = physics.body(body)?.position();
        let joint =
            ConstraintKind::world_ball_joint(body, at, Vector3::zeros(), 0.0, f32::INFINITY);
        Some(Self {
            joint: physics.create_constraint(joint),
            taken_at: at,
            plunge,
            carried: at,
        })
    }

    /// Carry them on by `dt`, to where it has them `held` seconds after it
    /// took them. `None` if the joint is gone, as it is with the body.
    pub fn carry(
        &mut self,
        dt: f32,
        held: f32,
        config: &KrakenConfig,
        physics: &mut PhysicsWorld,
    ) -> Option<()> {
        let onward = self.taken_at - Vector3::y() * self.sunk(held, config);
        if let ConstraintKind::BallJoint {
            local_anchor_a,
            anchor_velocity,
            ..
        } = &mut physics.constraint_mut(self.joint)?.kind
        {
            *local_anchor_a = self.carried.coords;
            *anchor_velocity = (onward - self.carried) / dt.max(1e-4);
        }
        self.carried = onward;
        Some(())
    }

    /// Let them go.
    pub fn release(self, physics: &mut PhysicsWorld) {
        physics.remove_constraint(self.joint);
    }

    /// How far down it has them `held` seconds after it took them, m.
    fn sunk(&self, held: f32, config: &KrakenConfig) -> f32 {
        let squeezed = (held / config.squeeze_time).min(1.0);
        let jerks = (held * JERK_RATE * PI).sin().powi(2);
        let pulled = smoothstep(0.0, config.plunge_time, held - config.squeeze_time);
        JERK * jerks * squeezed * (1.0 - pulled) + self.plunge * pulled
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::debug::DebugLines;
    use crate::physics::bench_harness::geometry::EmptyGeometry;
    use crate::physics::{ColliderDesc, RigidBodyDesc, SequentialStepper, Stepper};

    /// Whoever it holds goes under by as much as it pulls, and is free again
    /// once let go.
    #[test]
    fn it_carries_its_quarry_under() {
        const DT: f32 = 1.0 / 60.0;
        let config = KrakenConfig::default();
        let mut physics = PhysicsWorld::default();
        let body =
            physics.create_body(RigidBodyDesc::dynamic().position(Point3::new(1.0, 0.0, 2.0)));
        physics.attach_collider(body, ColliderDesc::sphere(0.3).density(500.0));
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let plunge = 4.0;
        let mut grip = Grip::take(&mut physics, body, plunge).unwrap();

        let seconds = config.squeeze_time + config.plunge_time + 0.2;
        for frame in 1..=(seconds / DT) as usize {
            let held = frame as f32 * DT;
            grip.carry(DT, held, &config, &mut physics).unwrap();
            stepper.step(
                &mut physics,
                DT,
                &EmptyGeometry,
                &[],
                &[],
                &mut DebugLines::default(),
            );
        }
        let at = physics.body(body).unwrap().position();
        assert!(
            (at - Point3::new(1.0, -plunge, 2.0)).norm() < 0.05,
            "{at:?}"
        );

        grip.release(&mut physics);
        assert!(grip.carry(DT, seconds, &config, &mut physics).is_none());
    }
}
