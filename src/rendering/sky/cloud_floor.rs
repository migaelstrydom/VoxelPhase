//! A floor of cloud under a level's islands, and land far below it seen
//! through its gaps: what the void looks like when a level floats.
//!
//! ```text
//!   Daylight::cloud_floor ──▶ SceneLighting ──▶ SkyRenderer ──push──▶ sky.frag
//!                                                            (rays below the horizon)
//! ```
//!
//! Neither is geometry. The sky pass meets each ray that runs below the
//! horizon with the deck's plane, then the land's, and shades them with a few
//! octaves of noise, so they cost only the pixels where the void shows.

use serde::Deserialize;

/// Share of the deck that is cloud when a level does not say.
pub const DEFAULT_CLOUD_COVERAGE: f32 = 0.6;

/// The cloud deck under a level and the land below it.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
pub struct CloudFloor {
    /// Height of the deck, m: below the lowest keel, or it cuts through it.
    pub height: f32,
    /// Share of the deck that is cloud, 0 to 1; the rest is gaps onto the
    /// land below.
    #[serde(default = "CloudFloor::default_coverage")]
    pub coverage: f32,
    /// Height of the land far below, m.
    pub land_height: f32,
}

impl CloudFloor {
    fn default_coverage() -> f32 {
        DEFAULT_CLOUD_COVERAGE
    }

    /// The deck as `sky.frag` reads it: height, coverage, land height, and 1
    /// for a deck at all.
    pub fn uniform(floor: Option<CloudFloor>) -> [f32; 4] {
        match floor {
            Some(f) => [f.height, f.coverage.clamp(0.0, 1.0), f.land_height, 1.0],
            None => [0.0; 4],
        }
    }
}
