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
    /// Take hold of `body` where it is, to pull it down to the height `bottom`.
    /// `None` if the body is gone. It lasts as long as the body does.
    pub fn take(physics: &mut PhysicsWorld, body: RigidBodyHandle, bottom: f32) -> Option<Self> {
        let at = physics.body(body)?.position();
        let joint =
            ConstraintKind::world_ball_joint(body, at, Vector3::zeros(), 0.0, f32::INFINITY);
        Some(Self {
            joint: physics.create_constraint(joint),
            taken_at: at,
            plunge: (at.y - bottom).max(0.0),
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
        let velocity = (onward - self.carried) / dt.max(1e-4);
        physics.drive_ball_joint(self.joint, self.carried.coords, velocity)?;
        self.carried = onward;
        Some(())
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

    /// Whoever it holds ends at the height it pulls to, however high it took
    /// them, and its hold goes with them.
    #[test]
    fn it_carries_its_quarry_under() {
        const DT: f32 = 1.0 / 60.0;
        let config = KrakenConfig::default();
        let mut physics = PhysicsWorld::default();
        let body =
            physics.create_body(RigidBodyDesc::dynamic().position(Point3::new(1.0, 2.5, 2.0)));
        physics.attach_collider(body, ColliderDesc::sphere(0.3).density(500.0));
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let bottom = -2.0;
        let mut grip = Grip::take(&mut physics, body, bottom).unwrap();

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
        assert!((at - Point3::new(1.0, bottom, 2.0)).norm() < 0.05, "{at:?}");

        physics.remove_body(body);
        assert!(grip.carry(DT, seconds, &config, &mut physics).is_none());
    }
}
