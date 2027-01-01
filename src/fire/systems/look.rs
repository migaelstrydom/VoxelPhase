//! The looks of the fires there are.

use specs::{Entities, Entity, Join, LendJoin, ReadStorage, System, WriteStorage};

use crate::components::{Orientation, Position};
use crate::fire::{Burning, FireLook};

/// Gives every fire its [`FireLook`], keeps it up with the fire, and takes it
/// away when the fire is gone.
///
/// Runs once the fires have burnt for the frame, and before they are drawn.
/// Nothing else has to see to a look, whatever becomes of its body.
pub struct FireLookSystem;

impl<'a> System<'a> for FireLookSystem {
    type SystemData = (
        Entities<'a>,
        ReadStorage<'a, Burning>,
        ReadStorage<'a, Position>,
        ReadStorage<'a, Orientation>,
        WriteStorage<'a, FireLook>,
    );

    fn run(&mut self, (entities, burnings, positions, orientations, mut looks): Self::SystemData) {
        let gone: Vec<Entity> = (&entities, &looks, !&burnings)
            .join()
            .map(|(entity, ..)| entity)
            .collect();
        for entity in gone {
            looks.remove(entity);
        }
        let fires = (&entities, &burnings, &positions, (&orientations).maybe());
        for (entity, fire, at, turned) in fires.join() {
            let pose = at.pose(turned);
            match looks.get_mut(entity) {
                Some(look) => look.follow(fire, &pose),
                None => {
                    let _ = looks.insert(entity, FireLook::of(fire, &pose));
                }
            }
        }
    }
}
