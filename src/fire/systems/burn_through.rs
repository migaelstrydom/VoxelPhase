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
/// block cracks: well before the joints between its wedges go, so that the side
/// that burnt first falls away first.
const BLOCK_CRACKS: f32 = 0.2;
/// How fast what a joint held leaves it as it gives way, m/s: wedges cut from
/// one block would otherwise stand leaning on each other as if it were whole.
const PARTS_AT: f32 = 1.8;

/// Breaks burning compounds where they have burnt through: a bond whose wood is
/// gone lets go, and a whole block cracks into wedges, held by bonds that then
/// burn through in their turn. Each block goes by its own wood, so a bridge lit
/// at one side loses that side's beam first.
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
            for (block, at) in burnt_blocks(&physics.world, body.0, fire, solid) {
                solid.give_way(block, at);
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

/// The blocks on `body` that have burnt enough to crack, each with where it is
/// most burnt, in the body's frame.
fn burnt_blocks(
    world: &PhysicsWorld,
    body: RigidBodyHandle,
    fire: &Burning,
    solid: &BrittleSolid,
) -> Vec<(ColliderHandle, Point3<f32>)> {
    let colliders = world.body(body).map_or(&[][..], |body| body.colliders());
    let whole: Vec<ColliderHandle> = colliders
        .iter()
        .copied()
        .filter(|block| solid.is_brittle(*block) && solid.may_cleave(*block))
        .collect();
    if whole.is_empty() {
        return Vec::new();
    }
    let wood: Vec<(ColliderHandle, Point3<f32>, f32)> = fire
        .wood()
        .filter_map(|(at, burnt)| Some((nearest(world, colliders, at)?, at, burnt)))
        .collect();
    whole
        .into_iter()
        .filter_map(|block| {
            let of_block = || wood.iter().filter(|(on, ..)| *on == block);
            let burnt: f32 = of_block().map(|(.., burnt)| burnt).sum();
            let (_, worst, _) = of_block().max_by(|a, b| a.2.total_cmp(&b.2))?;
            (burnt >= BLOCK_CRACKS * of_block().count() as f32).then_some((block, *worst))
        })
        .collect()
}

/// The one of `colliders` that `at`, in their body's frame, is on or nearest to.
fn nearest(
    world: &PhysicsWorld,
    colliders: &[ColliderHandle],
    at: Point3<f32>,
) -> Option<ColliderHandle> {
    let off = |handle: &ColliderHandle| {
        let collider = world.collider(*handle)?;
        let in_collider = collider.offset().inverse_transform_point(&at);
        Some(collider.shape().solid().distance_to(in_collider))
    };
    colliders
        .iter()
        .filter_map(|handle| Some((off(handle)?, *handle)))
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, handle)| handle)
}
