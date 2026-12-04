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
//!                                      · Lathe · Sheet · Disc
//!   flat, one level:                   Block · BevelledBox · Faceted · HullSolid
//!   a hull worn, a coarser grid:       WornHull
//!   cut from a grid, coarser grain:    Clay
//!   anything else, declared:           ByDetail
//!   any of these, measured instead:    Measured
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
mod hull;
mod lathe;
pub mod measure;
mod measured;
mod meshing;
mod round;
mod sheet;
mod solid;
mod sweep;
mod warp;
mod worn_hull;

#[cfg(test)]
pub(crate) use bevelled_box::distinct_normals;
pub use bevelled_box::BevelledBox;
pub use by_detail::ByDetail;
pub use clay::{Clay, Lump, Relief};
pub use disc::Disc;
pub use ellipsoid::{Ellipsoid, Ovoid};
pub(crate) use hull::planar_face_uvs;
#[cfg(test)]
pub(crate) use hull::project_at_scale;
pub use hull::{hull_mesh, HullSolid, PieceHull, SurfaceUvs};
pub use lathe::Lathe;
pub use measured::Measured;
pub use meshing::{facet_sag, sagitta, Divisions, Shape};
pub use round::{Capsule, Cylinder, Dome};
pub use sheet::{Sheet, Surface};
pub use solid::{Block, Faceted};
pub use sweep::Sweep;
pub use warp::{warp_point, Warp};
pub use worn_hull::{WearGrid, Weathering, WornHull, WornPoint};
