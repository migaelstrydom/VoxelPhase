//! What is left lying when a hard-skinned body bursts: the pieces of its
//! skin, each a body of its own from the moment it breaks.

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, Vector3};
use rand::Rng;

use crate::model::Look;
use crate::physics::{ColliderDesc, ColliderHandle, PhysicsWorld, RigidBodyDesc, RigidBodyHandle};

/// How fast a piece leaves the middle of the burst, m/s, as a range.
const FLUNG: (f32, f32) = (0.8, 2.0);

/// How much of a blast's push on the whole a piece takes with it.
const BLAST_SHARE: f32 = 0.8;

/// How much of the body's motion before the blow a piece keeps.
const KEPT_MOTION: f32 = 0.4;

/// How fast a piece tumbles, rad/s at most about each axis.
const TUMBLE: f32 = 4.0;

/// One piece of a husk, where it sits in the whole.
#[derive(Clone)]
pub struct HuskPiece {
    /// What it collides as, about its own middle.
    pub collider: ColliderDesc,
    /// Its middle, in the frame of the body it is a piece of.
    pub at: Point3<f32>,
    /// Its volume, m³: what the debris budget ranks it by.
    pub size: f32,
    /// How it is drawn, about its own middle.
    pub look: Arc<Look>,
}

/// How the whole was lying and moving when it burst.
#[derive(Debug, Clone, Copy)]
pub struct Bursting {
    pub pose: Isometry3<f32>,
    /// Its velocity before the blow, m/s.
    pub velocity: Vector3<f32>,
    /// What a blast gave it, m/s, if one burst it.
    pub blast: Option<Vector3<f32>>,
}

impl HuskPiece {
    pub fn new(collider: ColliderDesc, at: Point3<f32>, look: Arc<Look>) -> Self {
        Self {
            size: collider.shape.solid().volume(),
            collider,
            at,
            look,
        }
    }

    /// Make a body of it in `world`, flung out of `bursting`.
    pub fn fling(
        &self,
        world: &mut PhysicsWorld,
        bursting: &Bursting,
        rng: &mut impl Rng,
    ) -> Option<(RigidBodyHandle, ColliderHandle)> {
        let out = (bursting.pose.rotation * self.at.coords)
            .try_normalize(1e-6)
            .unwrap_or_else(Vector3::y);
        let velocity = bursting.velocity * KEPT_MOTION
            + bursting.blast.unwrap_or_else(Vector3::zeros) * BLAST_SHARE
            + out * rng.gen_range(FLUNG.0..FLUNG.1);
        let tumble = Vector3::new(rng.gen(), rng.gen(), rng.gen())
            .map(|share: f32| (2.0 * share - 1.0) * TUMBLE);
        let body = world.create_body(
            RigidBodyDesc::dynamic()
                .position(bursting.pose * self.at)
                .rotation(bursting.pose.rotation)
                .linear_velocity(velocity)
                .angular_velocity(tumble),
        );
        let Some(collider) = world.attach_collider(body, self.collider.clone()) else {
            world.remove_body(body);
            return None;
        };
        world.wake_body(body);
        Some((body, collider))
    }
}
