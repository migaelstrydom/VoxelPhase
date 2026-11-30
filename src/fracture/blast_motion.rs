//! What this frame's blasts gave a compound before it split, so a piece is
//! not kicked again by the share it already carries away.

use nalgebra::{Point3, Vector3};

use crate::physics::{PhysicsWorld, RigidBodyHandle};

/// The change of motion this frame's blasts gave a whole body: what every
/// piece split off it inherits, at its own place on the body.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BlastMotion {
    /// The body's centre of mass when it was shoved, world space.
    centre: Point3<f32>,
    /// Its change of velocity, m/s.
    velocity: Vector3<f32>,
    /// Its change of spin, rad/s, world space.
    spin: Vector3<f32>,
}

impl BlastMotion {
    /// No blast: nothing inherited.
    pub const NONE: Self = Self {
        centre: Point3::new(0.0, 0.0, 0.0),
        velocity: Vector3::new(0.0, 0.0, 0.0),
        spin: Vector3::new(0.0, 0.0, 0.0),
    };

    /// What the step's shoves gave `body`, read from the world before
    /// anything is split off it. [`Self::NONE`] for no body or no shove.
    pub fn of(world: &PhysicsWorld, body: RigidBodyHandle) -> Self {
        let Some(rigid) = world.body(body) else {
            return Self::NONE;
        };
        let centre = rigid.position();
        let (linear, angular) =
            world
                .shoves_on(body)
                .fold((Vector3::zeros(), Vector3::zeros()), |(l, a), shove| {
                    (
                        l + shove.impulse,
                        a + (shove.point - centre).cross(&shove.impulse),
                    )
                });
        if linear == Vector3::zeros() && angular == Vector3::zeros() {
            return Self::NONE;
        }
        Self {
            centre,
            velocity: linear / rigid.mass(),
            spin: rigid.world_inv_inertia() * angular,
        }
    }

    /// The velocity the blast gave the body at `point`: what a piece whose
    /// centre of mass is there carries off with it.
    pub fn at(&self, point: Point3<f32>) -> Vector3<f32> {
        self.velocity + self.spin.cross(&(point - self.centre))
    }
}
