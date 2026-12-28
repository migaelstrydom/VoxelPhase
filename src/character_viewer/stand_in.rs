//! The player as the rest of the level knows them, stood in for while the
//! pilot drives the player's body.
//!
//! ```text
//!   the character's body ──▶ StandIn: Player + Position, nothing else
//!                               │
//!            creatures notice it, solids are taken by it, it reaches the goal
//! ```
//!
//! The pilot's character has no `Player` marker, or the keyboard would write
//! its intent (`driver`). A creature then takes no notice of it, it takes no
//! solid and lights no brazier. This is an entity that has the marker and
//! nothing the keyboard could drive.

use nalgebra::Point3;
use specs::{Builder, Entity, World, WorldExt};

use crate::components::Position;
use crate::player::Player;

/// The entity that stands where the character does.
pub(super) struct StandIn(Entity);

impl StandIn {
    /// A stand-in at `body`, the middle of the character's.
    pub(super) fn create(world: &mut World, body: Point3<f32>) -> Self {
        let entity = world
            .create_entity()
            .with(Player)
            .with(Position(body.coords))
            .build();
        Self(entity)
    }

    /// Moves it to `body`.
    pub(super) fn follow(&self, world: &World, body: Point3<f32>) {
        if let Some(position) = world.write_storage::<Position>().get_mut(self.0) {
            position.0 = body.coords;
        }
    }
}
