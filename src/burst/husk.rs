//! What a burst leaves lying in its splat (torn skin, a heap of flesh),
//! which lasts as long as the splat does: once water has washed the stain
//! thin, the husk is gone with it.

use specs::{Component, DenseVecStorage, Entities, Join, Read, ReadStorage, System};

use crate::stains::{Stains, StrokeId};

/// Below this strength of its splat a husk is gone.
const WASHED_AWAY: f32 = 0.35;

#[derive(Component, Debug, Clone, Copy)]
#[storage(DenseVecStorage)]
pub struct Husk {
    /// The splat it lies in.
    pub splat: StrokeId,
}

/// Takes away the husks whose splats are washed thin or gone.
#[derive(Default)]
pub struct HuskSystem;

impl<'a> System<'a> for HuskSystem {
    type SystemData = (Entities<'a>, ReadStorage<'a, Husk>, Read<'a, Stains>);

    fn run(&mut self, (entities, husks, stains): Self::SystemData) {
        for (entity, husk) in (&entities, &husks).join() {
            let lasting = stains
                .stroke(husk.splat)
                .is_some_and(|splat| splat.strength > WASHED_AWAY);
            if !lasting {
                let _ = entities.delete(entity);
            }
        }
    }
}
