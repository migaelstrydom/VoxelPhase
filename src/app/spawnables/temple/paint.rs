//! The temple's colours, as tints on its marble, whose veins show through: a
//! Greek temple was painted, and these are the garden's lapis and rose
//! (`docs/VISUAL_DIRECTION.md`), faded by the weather.

use crate::rendering::colour::Colour;

/// Lapis: the triglyphs, what hangs over and under them, and the ground of
/// the pediments.
pub(super) const LAPIS: Colour = Colour::new(0.3, 0.45, 0.8, 1.0);
/// Rose: the metopes.
pub(super) const ROSE: Colour = Colour::new(0.88, 0.57, 0.52, 1.0);
/// Ochre, for gold where gilt would glitter: the band under the frieze, and
/// the roof's palmettes, where a mirror would show only sky.
pub(super) const OCHRE: Colour = Colour::new(0.95, 0.66, 0.26, 1.0);

/// The floor's blocks: greyer than the columns, which stand out from it.
pub(super) const PAVING: Colour = Colour::new(0.86, 0.88, 0.92, 1.0);
/// The figure let into them: lapis, trodden grey.
pub(super) const INLAY: Colour = Colour::new(0.27, 0.36, 0.54, 1.0);

/// The roof's pans, a little darker than the covers between them: rain lies
/// on them.
pub(super) const PAN: Colour = Colour::new(0.84, 0.8, 0.78, 1.0);
