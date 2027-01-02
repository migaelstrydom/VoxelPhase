//! A sea to test the kraken in.

use crate::level::{create_level_water, resolve_placements, Level};
use crate::level_check::build_terrain;
use crate::water::WaterWorld;

/// How far from the middle of [`square_of_sea`] its edges lie, m: partway
/// through a chunk.
pub const HALF_WIDTH: f32 = 21.0;

/// A square of open sea `depth` m deep, its level at 0, open on every side.
pub fn square_of_sea(depth: f32) -> WaterWorld {
    let text = format!(
        r#"Level(
            name: "A square of sea",
            segments: [(
                name: "sea",
                terrain: Terrain(
                    voxel_size: 0.5,
                    bounds: (
                        min: (-{HALF_WIDTH:?}, -12.0, -{HALF_WIDTH:?}),
                        max: ({HALF_WIDTH:?}, 4.0, {HALF_WIDTH:?}),
                    ),
                    base_height: -{depth:?},
                    features: [],
                ),
            )],
            placements: [Root(segment: "sea")],
            player_spawn: (0.0, 0.0, 0.0),
            water: Some((ocean: Some((level: 0.0, swell: 0.0)))),
        )"#
    );
    let mut level: Level = ron::from_str(&text).expect("the level parses");
    level.frames = resolve_placements(&level).expect("its placement resolves");
    let terrain = build_terrain(&level);
    create_level_water(&level, &terrain).expect("it has a sea")
}
