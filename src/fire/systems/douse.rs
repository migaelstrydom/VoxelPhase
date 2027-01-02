//! What water puts out, and wets.

use nalgebra::{Isometry3, Point3};
use specs::{Entities, Join, LendJoin, Read, ReadStorage, System, Write, WriteStorage};

use crate::components::{Orientation, Position};
use crate::fire::wetting::Wetting;
use crate::fire::{steam, Burning, Kindling};
use crate::particles::ParticlePool;
use crate::time::Time;
use crate::water::WaterWorld;

/// Each body that burns, or is by a fire, is looked at once in this many
/// frames.
const TURNS: u32 = 6;

/// Wets what of a body is under water or under a fall, and puts the fire on it
/// out there, in a burst of steam. A tended fire is fed, and burns on.
///
/// Runs before the fires burn for the frame, so that nothing burns that has
/// just been put out.
#[derive(Default)]
pub struct DouseSystem {
    frame: u32,
}

impl<'a> System<'a> for DouseSystem {
    type SystemData = (
        Entities<'a>,
        Read<'a, Time>,
        Option<Read<'a, WaterWorld>>,
        ReadStorage<'a, Position>,
        ReadStorage<'a, Orientation>,
        WriteStorage<'a, Burning>,
        WriteStorage<'a, Kindling>,
        Option<Write<'a, ParticlePool>>,
    );

    fn run(
        &mut self,
        (entities, time, water, positions, orientations, mut burnings, mut kindlings, mut pool): Self::SystemData,
    ) {
        self.frame = self.frame.wrapping_add(1);
        let Some(water) = water else {
            return;
        };
        let dt = TURNS as f32 * time.delta_seconds();
        let frame = self.frame;
        let about = |pose: &Isometry3<f32>, reach: f32| {
            let middle = Point3::from(pose.translation.vector);
            Wetting::about(water.query(), &middle, reach)
        };
        let mut rng = rand::thread_rng();
        let wet = (
            &entities,
            &positions,
            (&orientations).maybe(),
            (&mut burnings).maybe(),
            (&mut kindlings).maybe(),
        );
        for (entity, at, turned, fire, kindling) in wet.join() {
            if entity.id().wrapping_add(frame) % TURNS != 0 {
                continue;
            }
            let pose = at.pose(turned);
            if let Some(fire) = fire {
                let water = about(&pose, fire.reach());
                let mut out = fire.douse(dt, |at| water.takes(at));
                // Steam comes up where the water ends.
                for at in &mut out {
                    at.y = water.surface_over(at).unwrap_or(at.y);
                }
                if let Some(pool) = &mut pool {
                    steam::hiss(&out, pool, &mut rng);
                }
            }
            if let Some(kindling) = kindling {
                let water = about(&pose, kindling.reach());
                kindling.quench(&pose, |at| water.takes(at) * dt);
            }
        }
    }
}
