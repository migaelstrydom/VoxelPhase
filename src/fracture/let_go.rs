//! Letting a compound go: what becomes of its body, and of what is measured
//! from its origin, when nothing holds it where it stands any more.

use nalgebra::{Isometry3, Vector3};

use super::components::CompoundFracture;
use super::parts::PartId;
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
        let all: Vec<PartId> = fracture.graph.parts().iter().map(|part| part.id).collect();
        let into_new_frame = Isometry3::translation(-moved.x, -moved.y, -moved.z);
        fracture.graph.transform_anchors(&all, &into_new_frame);
    }
    if let Some(looks) = looks {
        looks.mark_changed();
    }
}
