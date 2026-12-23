//! Pushes that a sleeper cannot hold.
//!
//! To whoever leans on it a sleeper is ground, so a row of crates shoved from
//! one end would stop dead at the first one asleep. A push is therefore
//! followed from whoever makes it through every body it is too much for, and
//! those wake. Only a driven body makes one: stones of a pile lean on one
//! another for good, hard enough, and what holds still under that may sleep.

use generational_arena::Arena;
use nalgebra::Vector3;
use rustc_hash::{FxHashMap, FxHashSet};

use crate::physics::body::RigidBody;
use crate::physics::handle::RigidBodyHandle;
use crate::physics::pipeline::pair::SolverManifold;

/// The friction a sleeper is taken to hold its place with.
const HOLD: f32 = 0.6;

/// The bodies that a push made by one of `pushers` over a substep `dt` long is
/// too much for: across, more than friction under their own weight and what
/// bears down on them would hold. `solved` are the substep's contacts.
pub fn overcome(
    pushers: &[RigidBodyHandle],
    bodies: &Arena<RigidBody>,
    solved: &[SolverManifold],
    gravity: Vector3<f32>,
    dt: f32,
) -> FxHashSet<RigidBodyHandle> {
    let mut overcome = FxHashSet::default();
    if pushers.is_empty() {
        return overcome;
    }
    // What each body presses on, and with what impulse.
    let mut presses: FxHashMap<RigidBodyHandle, Vec<(RigidBodyHandle, Vector3<f32>)>> =
        FxHashMap::default();
    for manifold in solved {
        let (Some(a), b) = (manifold.header.body_a, manifold.header.body_b) else {
            continue;
        };
        let push: Vector3<f32> = manifold
            .contacts
            .iter()
            .map(|c| c.normal * c.accumulated_normal_impulse + c.accumulated_friction_impulse_ws)
            .sum();
        presses.entry(a).or_default().push((b, push));
        presses.entry(b).or_default().push((a, -push));
    }
    let down = gravity.try_normalize(0.0).unwrap_or_else(Vector3::zeros);
    let mut queue = pushers.to_vec();
    while let Some(pusher) = queue.pop() {
        for &(pushed, push) in presses.get(&pusher).into_iter().flatten() {
            let Some(body) = bodies.get(pushed.0).filter(|body| body.is_dynamic()) else {
                continue;
            };
            let bearing = push.dot(&down);
            let across = push - down * bearing;
            let holds = HOLD * (body.mass() * gravity.norm() * dt + bearing.max(0.0));
            if across.norm() > holds && overcome.insert(pushed) {
                queue.push(pushed);
            }
        }
    }
    overcome
}
