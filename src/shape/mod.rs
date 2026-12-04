//! Shapes: geometry described by its dimensions, colour and grain, that
//! meshes itself at any level of detail and says how far each level strays
//! from its finest.
//!
//! ```text
//!   Shape ── mesh(Detail) ─────▶ Mesh, in its own frame, coloured as described
//!         ── deviation(Detail) ─▶ how far that strays from the finest, m
//!         ── coarsest() ────────▶ the coarsest Detail that still holds together
//!
//!   round, fewer divisions each step:  Ovoid · Sweep · Cylinder · Capsule · Dome
//!                                      · Lathe · Sheet · Disc · Strands · Membrane · Fin
//!   flat, one level:                   Block · BevelledBox · Faceted · HullSolid
//!   a hull worn, a coarser grid:       WornHull
//!   cut from a grid, coarser grain:    Clay
//!   another, less what is never seen:  Trimmed
//!   another, stretched along its axes: Scaled
//!   another, a hair out from it:       Proud
//!   anything else, declared:           ByDetail
//! ```
//!
//! A shape knows no material: a sculpture (`crate::sculpture`) puts its
//! meshes in materials. Every declared deviation is checked against the
//! meshes themselves (`measure`).

mod bevelled_box;
mod by_detail;
mod clay;
mod disc;
mod ellipsoid;
mod fin;
mod hull;
mod lathe;
pub mod measure;
mod membrane;
mod meshing;
mod proud;
mod round;
mod scaled;
mod sheet;
mod solid;
mod strands;
mod sweep;
mod trimmed;
mod warp;
mod worn_hull;

#[cfg(test)]
pub(crate) use bevelled_box::distinct_normals;
pub use bevelled_box::BevelledBox;
pub use by_detail::ByDetail;
pub use clay::{Clay, Lump, Relief};
pub use disc::Disc;
pub use ellipsoid::{Ellipsoid, Ovoid};
pub use fin::{Fin, FinHole, FinPaint, FinRay, FinTear};
#[cfg(test)]
pub(crate) use hull::project_at_scale;
pub use hull::{hull_mesh, HullSolid, PieceHull, SurfaceUvs};
pub use lathe::Lathe;
pub use membrane::{Fold, Membrane};
pub use meshing::{facet_sag, sagitta, Divisions, Shape};
pub use proud::Proud;
pub use round::{Capsule, Cylinder, Dome};
pub use scaled::Scaled;
pub use sheet::{Sheet, Surface};
pub use solid::{Block, Faceted};
pub use strands::Strands;
pub use sweep::Sweep;
pub use trimmed::Trimmed;
pub use warp::{warp_point, Warp};
pub use worn_hull::{WearGrid, Weathering, WornHull, WornPoint};
