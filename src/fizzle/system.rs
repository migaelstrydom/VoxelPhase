//! Shows every fizzle under way.

use specs::{Entities, Join, Read, ReadExpect, System, Write, WriteStorage};

use super::component::{Fizzle, FizzleState};
use crate::particles::ParticlePool;
use crate::time::Time;
use crate::water::WaterWorld;

/// System that shows each [`Fizzle`] and removes those that are over.
pub struct FizzleSystem;

impl<'a> System<'a> for FizzleSystem {
    type SystemData = (
        Entities<'a>,
        ReadExpect<'a, Time>,
        Option<Read<'a, WaterWorld>>,
        WriteStorage<'a, Fizzle>,
        Write<'a, ParticlePool>,
    );

    fn run(&mut self, (entities, time, water, mut fizzles, mut pool): Self::SystemData) {
        let mut rng = rand::thread_rng();
        for (entity, fizzle) in (&entities, &mut fizzles).join() {
            let surface = water
                .as_ref()
                .and_then(|water| water.query().sample_in_open(fizzle.at()))
                .map(|water| water.surface);
            let state = fizzle.step(time.delta_seconds(), surface, &mut pool, &mut rng);
            if state == FizzleState::Finished {
                let _ = entities.delete(entity);
            }
        }
    }
}
