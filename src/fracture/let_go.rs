//! Letting a compound go: what becomes of its body, and of what is measured
//! from its origin, when nothing holds it where it stands any more.

use nalgebra::Vector3;

use super::components::CompoundFracture;
use crate::model::PartLooks;
use crate::physics::{BodyType, PhysicsWorld, RigidBodyHandle};

/// Lets `body` move: it meets static geometry again, and is dynamic if it was
/// static, its surfaces their solids.
///
/// A static body that pieces have left has its origin off its centre of mass,
/// and made dynamic it is re-centred. The anchors of its `fracture`'s bonds
/// follow, and its `looks` are drawn again about the new origin.
pub fn let_go(
    world: &mut PhysicsWorld,
    body: RigidBodyHandle,
    fracture: Option<&mut CompoundFracture>,
    looks: Option<&mut PartLooks>,
) {
    world.set_ignores_static(body, false);
    let Some(moved) = world.set_body_type(body, BodyType::Dynamic) else {
        return;
    };
    if moved == Vector3::zeros() {
        return;
    }
    if let Some(fracture) = fracture {
        fracture.graph.follow_origin(moved);
    }
    if let Some(looks) = looks {
        looks.mark_changed();
    }
}
