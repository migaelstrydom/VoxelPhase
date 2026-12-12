//! `HollowProfile`: a pit sunk into a massif, open to the sky.

use crate::utils::sdf::round_intersection;

use super::profile::Profile;

/// The cross-section of a hollow: walls straight down the outline to a level
/// floor, the corner between them rounded.
///
/// ```text
///   │         │   ← walls on the outline; the massif's blend rounds the rim
///   │         │
///   ╰─────────╯   ← floor at `floor`, corners rounded to `corner`
/// ```
///
/// A hollow is carved, so it is the shape of the air it leaves: inside the
/// profile is air. It reaches up without end, through whatever it is cut
/// into.
pub struct HollowProfile {
    /// Height of the level floor, m.
    floor: f32,
    /// Radius of the rounding where the floor meets the walls, m.
    corner: f32,
}

impl HollowProfile {
    pub fn new(floor: f32, corner: f32) -> Self {
        Self {
            floor,
            corner: corner.max(0.0),
        }
    }
}

impl Profile for HollowProfile {
    fn distance(&self, out: f32, y: f32) -> f32 {
        round_intersection(self.floor - y, out, self.corner)
    }

    fn heights(&self) -> (f32, f32) {
        (self.floor, f32::INFINITY)
    }

    fn reach(&self) -> f32 {
        0.0
    }
}
