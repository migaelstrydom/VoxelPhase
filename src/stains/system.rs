//! Each frame's work on the stains: those laid under water never form, the
//! rest dry, and water washes them.

use specs::{Read, System, Write};

use super::store::Stains;
use crate::time::Time;
use crate::water::WaterWorld;

/// Seconds between washes: water moves slowly against how long a stain
/// lasts, and sampling it for every stroke each frame would be waste.
const WASH_INTERVAL: f32 = 0.1;

#[derive(Default)]
pub struct StainSystem {
    /// Seconds since the stains were last washed.
    unwashed: f32,
}

impl<'a> System<'a> for StainSystem {
    type SystemData = (
        Read<'a, Time>,
        Option<Read<'a, WaterWorld>>,
        Write<'a, Stains>,
    );

    fn run(&mut self, (time, water, mut stains): Self::SystemData) {
        if let Some(water) = &water {
            stains.drown_fresh(&water.query());
        }
        let dt = time.delta_seconds();
        stains.age(dt);
        self.unwashed += dt;
        if self.unwashed < WASH_INTERVAL {
            return;
        }
        if let Some(water) = water {
            stains.wash(&water.query(), self.unwashed);
        }
        self.unwashed = 0.0;
    }
}
