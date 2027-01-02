//! What the fire tests burn.

use nalgebra::{Isometry3, Point3, Vector3};

#[cfg(feature = "fire_scenarios")]
use crate::{
    level::{resolve_placements, Level},
    level_check::build_terrain,
    terrain::TerrainWorld,
    water::WaterWorld,
};

use super::burn_points::BurnPoint;
use super::burning::Burning;
use super::kindling::Kindling;
use super::tinder::Tinder;

/// A wooden post `height` tall standing at the origin, its points 0.1 m
/// apart, lowest first.
pub fn post(height: f32) -> Vec<BurnPoint> {
    let count = (height / 0.1).round() as usize;
    (0..=count)
        .map(|i| point(Point3::new(0.0, i as f32 * 0.1, 0.0)))
        .collect()
}

/// A post 2 m tall that has just caught at its foot.
pub fn burning_post() -> Burning {
    let kindling = Kindling::new(post(2.0));
    Burning::caught(kindling, Point3::origin(), &Isometry3::identity()).unwrap()
}

/// A point of wood at `position`, 0.1 m from the next.
pub fn point(position: Point3<f32>) -> BurnPoint {
    BurnPoint {
        position,
        normal: Vector3::x(),
        tinder: Tinder::Wood,
        spacing: 0.1,
        seed: 0.2,
        patch: 0.2,
    }
}

/// The Fire Garden's ground and its water, as the level opens.
#[cfg(feature = "fire_scenarios")]
pub fn fire_garden() -> (TerrainWorld, WaterWorld) {
    let mut level: Level =
        ron::from_str(include_str!("../../levels/fire_garden.level.ron")).expect("it parses");
    level.frames = resolve_placements(&level).expect("its placement resolves");
    let terrain = build_terrain(&level);
    let water = WaterWorld::from_config(level.water.as_ref().expect("a pond"), &terrain);
    (terrain, water)
}
