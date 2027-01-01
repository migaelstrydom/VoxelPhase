//! What fire does to what it burns: joints burn through, and solid blocks
//! crack.

use nalgebra::{Point3, Vector3};
use specs::{Join, LendJoin, Read, ReadStorage, System, WriteStorage};

use crate::cleave::BrittleSolid;
use crate::components::RigidBodyComponent;
use crate::fire::Burning;
use crate::fracture::{Bond, CompoundFracture, Part};
use crate::physics::{ColliderHandle, PhysicsWorld, RigidBodyHandle};
use crate::systems::PhysicsResource;

/// How far through its burning the wood about a joint is when the joint gives
/// way.
const JOINT_GIVES_WAY: f32 = 0.42;
/// How far through its burning a block's wood is, all of it together, when the
/// block cracks: well before its joints go, so that the side that burnt first
/// falls away first.
const BLOCK_CRACKS: f32 = 0.2;
/// How fast what a joint held leaves it as it gives way, m/s: wedges cut from
/// one block would otherwise stand leaning on each other as if it were whole.
const PARTS_AT: f32 = 1.8;

/// Breaks burning compounds where they have burnt through: a bond whose wood is
/// gone lets go, and a whole block cracks into wedges, held by bonds that then
/// burn through in their turn.
///
/// Only says what has given way. `SolidCleaveSystem` cuts the blocks and
/// `FractureSystem` splits the pieces off, both later in the same frame, as
/// they do for a blow.
pub struct BurnThroughSystem;

impl<'a> System<'a> for BurnThroughSystem {
    type SystemData = (
        Read<'a, PhysicsResource>,
        ReadStorage<'a, RigidBodyComponent>,
        ReadStorage<'a, Burning>,
        WriteStorage<'a, CompoundFracture>,
        WriteStorage<'a, BrittleSolid>,
    );

    fn run(&mut self, (physics, bodies, fires, mut fractures, mut solids): Self::SystemData) {
        let burning = (&fires, &bodies, &mut fractures, (&mut solids).maybe());
        for (fire, body, fracture, solid) in burning.join() {
            fracture.give_way(
                |bond| fire.burnt_at(bond.anchor) > JOINT_GIVES_WAY,
                |bond, part| settling(&physics.world, body.0, bond, part),
            );
            let Some(solid) = solid else {
                continue;
            };
            if fire.burnt() < BLOCK_CRACKS {
                continue;
            }
            if let (Some(at), Some(body)) = (fire.most_burnt(), physics.world.body(body.0)) {
                crack(solid, body.colliders(), at);
            }
        }
    }
}

/// What `part` on `body` is pushed by as `bond`, which held it, gives way: off
/// to its own side.
fn settling(world: &PhysicsWorld, body: RigidBodyHandle, bond: &Bond, part: &Part) -> Vector3<f32> {
    let (Some((mass, centre)), Some(body)) = (
        world.mass_centre_of(body, &part.colliders),
        world.body(body),
    ) else {
        return Vector3::zeros();
    };
    let joint = body.position() + body.rotation() * bond.anchor.coords;
    let apart = (centre - joint).try_normalize(1e-4);
    apart.map_or_else(Vector3::zeros, |way| way * mass * PARTS_AT)
}

/// Has every whole block of `solid` among `colliders` crack by `at`, in the
/// body's frame.
fn crack(solid: &mut BrittleSolid, colliders: &[ColliderHandle], at: Point3<f32>) {
    for &block in colliders {
        if solid.is_brittle(block) && solid.may_cleave(block) {
            solid.give_way(block, at);
        }
    }
}
