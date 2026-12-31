//! Blasts taken in as in play, a stage a frame, over a pond's dam.

use std::path::Path;

use nalgebra::Point3;
use rayon::prelude::*;

use super::*;
use crate::level::load_level;
use crate::level_check::build_terrain;
use crate::rendering::water::RiverParts;
use crate::terrain::BlastConfig;
use crate::water::WaterWorld;

/// Grenades along room W1's dam, far enough apart that no crater takes in the
/// columns of another.
const SITES: [(f32, f32, f32); 5] = [
    (11.2, 6.5, 8.0),
    (11.5, 9.5, 14.0),
    (11.2, 6.5, 20.0),
    (11.8, 12.0, 26.0),
    (11.2, 8.0, 32.0),
];

/// Frames run after the last of them: well past the ground's stages and the
/// water's lag.
const AFTER: usize = 60;

/// However the blasts fall across the stages of the ones before, each frame's
/// water holds together, and in the end it knows all the ground they dug.
#[test]
fn blasts_hard_on_each_other_leave_the_water_on_the_ground_there_is() {
    let level = load_level(Path::new("levels/rooms/w1_flood_the_hollow.level.ron")).unwrap();
    (1..=6).into_par_iter().for_each(|apart| {
        let mut terrain = build_terrain(&level);
        let mut water = WaterWorld::from_config(level.water.as_ref().unwrap(), &terrain);
        let mut parts = RiverParts::default();
        let mut audit = WaterAudit::default();
        for frame in 0..apart * SITES.len() + AFTER {
            if frame % apart == 0 {
                if let Some(&(x, y, z)) = SITES.get(frame / apart) {
                    terrain.detonate(Point3::new(x, y, z), &BlastConfig::default());
                }
            }
            terrain.update_in_stages();
            water.follow(&terrain);
            water.step(1.0 / 60.0);
            parts.sync(&water);
            audit.look(frame as f32 / 60.0, parts.mesh(), &water, &terrain);
        }
        assert!(audit.seams.following.frames > 0, "the water never trailed");
        audit.close(0.0, &water, &terrain);
        assert_eq!(audit.faults, [], "{apart} frames apart");
    });
}
