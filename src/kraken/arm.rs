//! The arm's dimensions: what it is sculpted to, and bent and wound by.

/// How long the arm is, m.
pub const ARM_LENGTH: f32 = 16.0;

/// Its radius at its root and at its tip, m, and how soon it tapers: 1 is
/// evenly.
const ROOT_GIRTH: f32 = 0.75;
const TIP_GIRTH: f32 = 0.025;
const TAPER: f32 = 1.15;

/// Its radius a share of the way from root to tip, m.
pub fn girth_at(along: f32) -> f32 {
    TIP_GIRTH + (ROOT_GIRTH - TIP_GIRTH) * (1.0 - along.clamp(0.0, 1.0)).powf(TAPER)
}
