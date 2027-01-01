//! What burns, and how: leaves flare and are gone, wood takes its time.

use crate::utils::math::smoothstep;

/// What a surface burns as.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tinder {
    Leaves,
    Wood,
}

impl Tinder {
    pub const ALL: [Tinder; 2] = [Tinder::Leaves, Tinder::Wood];

    /// How many points what a look has of it is given, about, whatever its
    /// size: a big thing burns with big flames rather than with more of them.
    pub fn points(self) -> f32 {
        match self {
            Tinder::Leaves => 170.0,
            Tinder::Wood => 130.0,
        }
    }

    /// How long a point of it burns, s.
    pub fn burns_for(self) -> f32 {
        match self {
            Tinder::Leaves => 7.0,
            Tinder::Wood => 26.0,
        }
    }

    /// How fast fire creeps over it on the level, m/s.
    pub fn creep(self) -> f32 {
        match self {
            Tinder::Leaves => 0.55,
            Tinder::Wood => 0.22,
        }
    }

    /// How tall its flames stand, for each metre between them.
    pub fn flame_height(self) -> f32 {
        match self {
            Tinder::Leaves => 4.3,
            Tinder::Wood => 4.1,
        }
    }

    /// The shares of its burning between which the flame on a point of it
    /// sinks and is gone. A leaf's ends with the leaf, which the surface
    /// shader has eaten by then (`shader/burn.glsl`).
    pub fn sinks(self) -> (f32, f32) {
        match self {
            Tinder::Leaves => (0.32, 0.56),
            Tinder::Wood => (0.55, 1.0),
        }
    }

    /// How high the flame on a point keeps once it has flared up, in 0..1,
    /// for a point in the patch `patch`. Leaves blaze until they are gone;
    /// most of a log sinks to coals, with a stretch of it still in flames.
    pub fn keeps(self, patch: f32) -> f32 {
        match self {
            Tinder::Leaves => 1.0,
            Tinder::Wood => 0.8 * smoothstep(0.55, 0.35, patch),
        }
    }
}
