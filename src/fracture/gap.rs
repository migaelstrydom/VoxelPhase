//! How far apart two sets of one body's colliders are.

use crate::collision::discrete::gjk::{gjk_query, GjkResult};
use crate::collision::ShapeView;
use crate::physics::{Collider, ColliderHandle, PhysicsWorld};

/// The least distance between a collider of `a` and one of `b`, all on one
/// body, each as its solid: 0 where they meet, infinite if either has none.
pub fn gap(world: &PhysicsWorld, a: &[ColliderHandle], b: &[ColliderHandle]) -> f32 {
    let found = |handles: &[ColliderHandle]| -> Vec<&Collider> {
        handles.iter().filter_map(|h| world.collider(*h)).collect()
    };
    let (a, b) = (found(a), found(b));
    a.iter()
        .flat_map(|a| b.iter().map(|b| between(a, b)))
        .fold(f32::INFINITY, f32::min)
}

fn between(a: &Collider, b: &Collider) -> f32 {
    let [a, b] = [a, b].map(|collider| ShapeView {
        center: collider.offset().translation.vector.into(),
        rotation: collider.offset().rotation,
        shape: collider.shape().solid(),
    });
    match gjk_query(&a, &b) {
        GjkResult::Separated { distance, .. } => distance,
        GjkResult::Intersecting { .. } => 0.0,
    }
}
