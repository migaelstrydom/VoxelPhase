//! The system that keeps a held solid closed as its tiles leave.

use specs::{Entities, Join, Read, ReadStorage, System, Write, WriteStorage};

use super::components::HeldTiles;
use crate::components::RigidBodyComponent;
use crate::fracture::PieceSplits;
use crate::physics::RigidBody;
use crate::systems::PhysicsResource;

/// Gives a piece split off a held solid its share of the tiling, if it is
/// held too; forgets the tiling of one let go; and walls up the tiles left
/// beside any that have gone.
///
/// Runs after whatever takes tiles away (the fracture, a cleaving, the
/// terrain anchor's release) and before the next step, so that nothing ever
/// meets a hole in the solid.
pub struct HeldTilesSystem;

impl<'a> System<'a> for HeldTilesSystem {
    type SystemData = (
        Entities<'a>,
        Read<'a, PieceSplits>,
        WriteStorage<'a, HeldTiles>,
        ReadStorage<'a, RigidBodyComponent>,
        Write<'a, PhysicsResource>,
    );

    fn run(&mut self, (entities, splits, mut held, bodies, mut physics): Self::SystemData) {
        for split in splits.iter() {
            if let Some(share) = held.get(split.from).cloned() {
                let _ = held.insert(split.piece, share);
            }
        }
        let mut let_go = Vec::new();
        for (entity, tiles, body) in (&entities, &mut held, &bodies).join() {
            let world = &mut physics.world;
            if world.body(body.0).is_some_and(RigidBody::is_static) {
                tiles.wall_up(world, body.0);
            } else {
                let_go.push(entity);
            }
        }
        for entity in let_go {
            held.remove(entity);
        }
    }
}
