//! Whom the kraken can take: somebody in deep water near the sea's edge.

use nalgebra::Point3;

use super::config::KrakenConfig;
use super::sea_edge::{Offing, SeaEdge};
use crate::character::WaterAtBody;

/// How far over the sea's level a swimmer's centre may bob and still be in
/// the water, m.
const BOBS: f32 = 0.3;

/// Somebody it can take.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quarry {
    pub at: Point3<f32>,
    /// How they lie to the sea's edge.
    pub offing: Offing,
    /// How deep the water they are in, or over, is, m.
    pub depth: f32,
}

impl Quarry {
    /// Somebody `at` a point in, or over, `water`, if it can take them: in
    /// water deep enough for it, or `leaping` out of some.
    pub fn in_water(
        at: Point3<f32>,
        water: &WaterAtBody,
        leaping: bool,
        edge: &SeaEdge,
        config: &KrakenConfig,
    ) -> Option<Self> {
        let depth = water.depth();
        let in_it = water.below_level(at.y) > -BOBS || leaping;
        if !in_it || depth < config.least_depth {
            return None;
        }
        Some(Self {
            at,
            offing: edge.offing(at)?,
            depth,
        })
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector3;

    use super::*;
    use crate::kraken::testing::square_of_sea;

    #[test]
    fn it_takes_who_is_in_deep_water_or_leaping_from_it() {
        let config = KrakenConfig::default();
        let edge = SeaEdge::of(square_of_sea(6.0).field()).unwrap();
        let takes = |height: f32, depth: f32, leaping: bool| {
            let water = WaterAtBody {
                level: 0.0,
                surface: 0.0,
                floor: -depth,
                current: Vector3::zeros(),
            };
            let at = Point3::new(18.0, height, 0.0);
            Quarry::in_water(at, &water, leaping, &edge, &config).is_some()
        };
        let deep = config.least_depth + 1.0;
        assert!(takes(-0.1, deep, false), "a swimmer");
        assert!(takes(2.0, deep, true), "a leaper");
        assert!(!takes(2.0, deep, false), "somebody on a deck over the sea");
        assert!(!takes(-0.1, config.least_depth - 0.1, false), "a wader");
    }
}
