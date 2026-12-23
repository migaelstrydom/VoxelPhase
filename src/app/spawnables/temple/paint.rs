//! The temple's paint, as tints on its marble, whose veins show through: a
//! Greek temple was painted, and these are the garden's lapis and rose
//! (`docs/VISUAL_DIRECTION.md`), faded by the weather.

use crate::rendering::colour::Colour;

/// Lapis: the triglyphs, what hangs over and under them, and the ground of
/// the pediments.
pub(super) const LAPIS: Colour = Colour::new(0.3, 0.45, 0.8, 1.0);
/// Rose: the metopes.
pub(super) const ROSE: Colour = Colour::new(0.88, 0.57, 0.52, 1.0);
/// Ochre, for gold where gilt would glitter: the band under the frieze.
pub(super) const OCHRE: Colour = Colour::new(0.95, 0.66, 0.26, 1.0);
