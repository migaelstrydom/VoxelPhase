//! A burning body's fire, shared out among its pieces when it breaks.

use specs::{Read, ReadStorage, System, WriteStorage};

use crate::components::{ModelInstance, Orientation, Position};
use crate::fire::components::{Flammable, OnFire};
use crate::fire::{burn_points, Burning, Tinder};
use crate::fracture::PieceSplits;
use crate::rendering::material::MaterialManager;

use super::pose::pose_of;
use super::spread::Kindling;

/// Gives each piece of a burning body the fire that was on it, and leaves
/// pieces of what is flammable flammable.
///
/// Runs once the pieces have their models.
pub struct FireShareSystem;

impl<'a> System<'a> for FireShareSystem {
    type SystemData = (
        Read<'a, PieceSplits>,
        Option<Read<'a, MaterialManager>>,
        ReadStorage<'a, ModelInstance>,
        ReadStorage<'a, Position>,
        ReadStorage<'a, Orientation>,
        WriteStorage<'a, Flammable>,
        WriteStorage<'a, Kindling>,
        WriteStorage<'a, OnFire>,
        WriteStorage<'a, Burning>,
    );

    fn run(
        &mut self,
        (
            splits,
            materials,
            models,
            positions,
            orientations,
            mut flammables,
            mut kindlings,
            mut on_fires,
            mut burnings,
        ): Self::SystemData,
    ) {
        let share_of = |whole: &Burning, entity| {
            let look = &models.get(entity)?.model;
            let pose = pose_of(positions.get(entity)?, orientations.get(entity));
            let points = burn_points::over_part_of(whole.points(), look, |id| {
                Tinder::of(materials.as_deref(), id)
            });
            Some(whole.carried_to(points, &pose))
        };

        // What is left of a body is given its own share last: until then its
        // fire is the whole's, and every piece takes from that.
        let mut broken = Vec::new();
        for split in splits.iter() {
            if !broken.contains(&split.from) {
                broken.push(split.from);
            }
            if flammables.contains(split.from) {
                let _ = flammables.insert(split.piece, Flammable);
            }
            if let Some(fire) = on_fires.get(split.from).copied() {
                let _ = on_fires.insert(split.piece, fire);
            }
            let share = burnings
                .get(split.from)
                .and_then(|whole| share_of(whole, split.piece));
            if let Some(share) = share {
                let _ = burnings.insert(split.piece, share);
            }
        }
        for entity in broken {
            kindlings.remove(entity);
            let rest = burnings
                .get(entity)
                .and_then(|whole| share_of(whole, entity));
            if let Some(rest) = rest {
                let _ = burnings.insert(entity, rest);
            }
        }
    }
}
