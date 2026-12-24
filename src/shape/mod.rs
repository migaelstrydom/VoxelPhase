//! Shapes: geometry described by its dimensions, colour and grain, that
//! meshes itself at its finest.
//!
//! ```text
//!   Shape ── mesh() ──────────▶ Mesh, its finest, in its own frame, coloured as described
//!         ── own_levels() ────▶ its own coarser meshes, if it makes them (the override)
//!
//!   rounded, by a count:               Ovoid · Sweep · Cylinder · Capsule · Dome · Lathe · Disc
//!   a surface over a square:           Sheet · Membrane
//!   long and thin, gathered:           Strands
//!   a web on rays:                     Fin
//!   a column's, cut into flutes:         FlutedDrum · FlutedShaft
//!   flat-faced:                        Block · BevelledBox · BandedBox · Stepped · Faceted · HullSolid
//!   a hull worn down:                  WornHull
//!   modelled in lumps, skinned:        Clay
//!   another, less what is never seen:  Trimmed
//!   another, stretched along its axes: Scaled
//!   another, a hair out from it:       Proud
//!   made by a closure at each detail:  ByDetail
//! ```
//!
//! A shape knows no material and no coarser levels: a sculpture
//! (`crate::sculpture`) puts its meshes in materials and simplifies its
//! finest for each coarser level, measuring how far each strays
//! (`measure`). `ByDetail` is the override, for what the simplifier makes
//! worse of: it makes its own levels.

mod banded_box;
mod bevelled_box;
mod by_detail;
mod clay;
mod disc;
mod ellipsoid;
mod fin;
mod fluted_drum;
mod fluted_shaft;
mod hull;
mod lathe;
pub mod measure;
mod membrane;
mod meshing;
mod proud;
mod round;
mod rounded_box;
mod scaled;
mod sheet;
mod solid;
mod stepped;
mod strands;
mod sweep;
mod trimmed;
mod warp;
mod worn_hull;

pub use banded_box::BandedBox;
#[cfg(test)]
pub(crate) use bevelled_box::distinct_normals;
pub use bevelled_box::BevelledBox;
pub use by_detail::ByDetail;
pub use clay::{Clay, Lump, Relief};
pub use disc::Disc;
pub use ellipsoid::{Ellipsoid, Ovoid};
pub use fin::{Fin, FinHole, FinPaint, FinRay, FinTear};
pub use fluted_drum::FlutedDrum;
pub use fluted_shaft::FlutedShaft;
#[cfg(test)]
pub(crate) use hull::project_at_scale;
pub use hull::{hull_mesh, HullSolid, PieceHull, SurfaceUvs};
pub use lathe::Lathe;
pub use membrane::{Fold, Membrane};
pub use meshing::{OwnLevels, Shape};
pub use proud::Proud;
pub use round::{Capsule, Cylinder, Dome};
pub use rounded_box::RoundedBox;
pub use scaled::Scaled;
pub use sheet::{Sheet, Surface};
pub use solid::{Block, Faceted};
pub use stepped::{Stepped, Tier};
pub use strands::Strands;
pub use sweep::Sweep;
pub use trimmed::Trimmed;
pub use warp::{warp_point, Warp};
pub use worn_hull::{WearGrid, Weathering, WornHull, WornPoint};
