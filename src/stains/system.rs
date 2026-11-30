//! Each frame's work on the stains: they dry.

use specs::{Read, System, Write};

use super::stains::Stains;
use crate::time::Time;

#[derive(Default)]
pub struct StainSystem;

impl<'a> System<'a> for StainSystem {
    type SystemData = (Read<'a, Time>, Write<'a, Stains>);

    fn run(&mut self, (time, mut stains): Self::SystemData) {
        stains.age(time.delta_seconds());
    }
}
