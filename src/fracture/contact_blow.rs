//! The blows a compound's colliders took, read from the world's hits.
//!
//! ```text
//!   PhysicsWorld::hits_on(body)  ──►  contact_blows  ──►  one ContactBlow
//!     (contacts that closed fast)      (hardest each)       per collider
//! ```
//!
//! A hit is a contact that closed fast, so what a body only carries (its own
//! weight, a structure settling, an arch's thrust swinging between blocks)
//! is no blow at all, and needs no deadband to keep it out. A blow is the
//! impulse the hit drove through the collider's side, which for a body
//! lying on something is the whole stop of what struck it.
//!
//! Each frame's blows are judged on their own. A stop the solver split
//! across two frames reads at its full approach in the first and at what
//! is left in the second, so it never reads harder than it was; a second
//! contact the next frame (a column landing on one end and slapping down
//! on the other) is a blow of its own.
//!
//! A blow that breaks a piece loose owes it only what the step did not
//! already give it with the whole ([`ContactBlow::kick_for`]): the solver
//! has stopped the whole, and kicking the piece again with the blow would
//! count it twice.

use nalgebra::{Point3, Vector3};

use crate::physics::{ColliderHandle, Hit, HitSide, PhysicsWorld, RigidBodyHandle};

/// The hardest blow one collider took in the last step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactBlow {
    /// The impulse the hit drove through its side, N·s
    /// ([`HitSide::impulse_through`]). Zero for no blow.
    pub magnitude: f32,
    /// Where it was struck, world space.
    pub point: Point3<f32>,
    /// The way the blow pushed it, unit length; zero for no blow.
    pub push: Vector3<f32>,
    /// What struck it: the other side's collider, if it has one.
    pub by: Option<ColliderHandle>,
    /// The hit it came from and the body struck, `None` for no blow.
    pub(super) source: Option<(Hit, RigidBodyHandle)>,
}

impl Default for ContactBlow {
    fn default() -> Self {
        Self {
            magnitude: 0.0,
            point: Point3::origin(),
            push: Vector3::zeros(),
            by: None,
            source: None,
        }
    }
}

impl ContactBlow {
    /// The blow a hit dealt `side`.
    fn of(side: &HitSide, body: RigidBodyHandle) -> Self {
        Self {
            magnitude: side.impulse_through(),
            point: side.hit().point,
            push: side.push(),
            by: side.struck_by(),
            source: Some((*side.hit(), body)),
        }
    }

    /// The impulse a piece weighing `mass` kg broken loose by the blow
    /// leaves with, on top of the motion it shares with the whole, world
    /// space ([`HitSide::impulse_owed_to_piece`]). Zero for no blow.
    pub fn kick_for(&self, mass: f32) -> Vector3<f32> {
        let owed = self
            .source
            .as_ref()
            .and_then(|(hit, body)| hit.side(*body))
            .map_or(0.0, |side| side.impulse_owed_to_piece(mass));
        self.push * owed
    }
}

/// The hardest blow each of `colliders`, on `body`, took in the last step,
/// in their order. A hit on another of the body's colliders lands on none
/// of them; one that names no collider on the body's side (a sweep's) lands
/// on the nearest of them.
pub fn contact_blows(
    world: &PhysicsWorld,
    body: RigidBodyHandle,
    colliders: &[ColliderHandle],
) -> Vec<ContactBlow> {
    let mut blows = vec![ContactBlow::default(); colliders.len()];
    for hit in world.hits_on(body) {
        let Some(side) = hit.side(body) else {
            continue;
        };
        let blow = ContactBlow::of(&side, body);
        if !blow.magnitude.is_finite() {
            continue;
        }
        // A hit on another of the body's colliders is not theirs: the
        // stone round a bubble takes the player's shoulder, not the glass.
        let index = match side.collider() {
            Some(own) => colliders.iter().position(|&c| c == own),
            None => nearest(world, body, colliders, hit.point),
        };
        if let Some(index) = index {
            if blow.magnitude > blows[index].magnitude {
                blows[index] = blow;
            }
        }
    }
    blows
}

/// Which of `colliders` on `body` is centred nearest `point`.
fn nearest(
    world: &PhysicsWorld,
    body: RigidBodyHandle,
    colliders: &[ColliderHandle],
    point: Point3<f32>,
) -> Option<usize> {
    let body = world.body(body)?;
    let (position, rotation) = (body.position(), body.rotation());
    colliders
        .iter()
        .enumerate()
        .filter_map(|(index, handle)| {
            let centre = world
                .collider(*handle)?
                .world_transform(position, rotation)
                .translation
                .vector;
            Some((index, (centre - point.coords).norm_squared()))
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(index, _)| index)
}
