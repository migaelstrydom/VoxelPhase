//! What a level asks of a mountain on its horizon.

use serde::Deserialize;

/// A mountain on the horizon, as a level file writes it.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DistantMountain {
    /// Middle of its body where that is widest: the height its slopes rise
    /// from. In a level with a sea, the sea's level.
    pub at: (f32, f32, f32),
    /// Radius of the body there, m.
    pub radius: f32,
    /// Height of its highest peak over `at`, m.
    pub height: f32,
    /// How many peaks it has.
    #[serde(default = "DistantMountain::default_peaks")]
    pub peaks: u32,
    /// Which mountain of all those these measures could make.
    #[serde(default)]
    pub seed: u32,
}

impl DistantMountain {
    pub fn default_peaks() -> u32 {
        4
    }
}
