//! Casting against the rigid bodies while ignoring a few of them.

use nalgebra::{Point3, Vector3};

use super::probe::{ProbeHit, ProbeTarget};
use crate::physics::{CollisionFilter, Layers, PhysicsWorld, RigidBodyHandle};

/// The physics world as a probe target, minus a handful of bodies.
///
/// What casts often starts inside a body, or is one: a predicted flight starts
/// inside the thrower, a splinter flies off what it broke from, and a petal
/// feels out from its own deck. Cast against everything, each would find that
/// first.
pub struct BodiesExcept<'a> {
    world: &'a PhysicsWorld,
    ignored: &'a [RigidBodyHandle],
    /// What the cast stands for as a collider: it passes through what that
    /// would.
    caster: CollisionFilter,
}

impl<'a> BodiesExcept<'a> {
    /// Every body of `world` but those `ignored`.
    pub fn new(world: &'a PhysicsWorld, ignored: &'a [RigidBodyHandle]) -> Self {
        Self {
            world,
            ignored,
            caster: CollisionFilter::seeing(Layers::ALL),
        }
    }

    /// Of those, the ones a collider of `caster` meets: a grenade's flight
    /// passes through leaves.
    pub fn met_by(mut self, caster: CollisionFilter) -> Self {
        self.caster = caster;
        self
    }
}

impl ProbeTarget for BodiesExcept<'_> {
    fn raycast(
        &self,
        origin: Point3<f32>,
        direction: Vector3<f32>,
        length: f32,
    ) -> Option<ProbeHit> {
        self.world
            .raycast_as(origin, direction, length, self.ignored, self.caster)
    }
}
