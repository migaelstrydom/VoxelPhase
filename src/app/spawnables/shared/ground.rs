//! The ground a level stands an object on.

use specs::{World, WorldExt};

use crate::terrain::{GroundSpot, TerrainWorld};

/// The height of the ground `spot` names, or `None` where there is none: the
/// level moved, and the spot went with it. What was to stand there is then
/// left out, which beats spawning something that falls forever.
pub fn named_ground(world: &World, spot: GroundSpot) -> Option<f32> {
    spot.ground(&world.read_resource::<TerrainWorld>())
}
