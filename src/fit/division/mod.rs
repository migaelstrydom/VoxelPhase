//! A closed surface divided into tiles along planes, for a solid that comes
//! apart: each tile's own skin, the walls between tiles, and the surface
//! each collides as while others have left.
//!
//! ```text
//!   a whole reduced surface (ReducedSurface)
//!        │  Division::of ── one tile
//!        ▼
//!   cut_off(tile, plane), as often as the solid is cut
//!        │   Cells: its faces split where the plane crosses them, every
//!        │          face across a split edge split with it
//!        │   weld:  crossings nearer each other than ON_CUT made one
//!        │   close: the cut closed by a wall, a face of both tiles
//!        ▼
//!   FaceIndex: its faces by tile and by corner, and each tile's
//!        │     neighbours, made the first time it is asked after a cut
//!        ▼
//!   surface(tile, which have left) ──▶ TriangleSurface
//!        own:       its skin, and its walls towards tiles that have left
//!        bordering: the faces of tiles still there that it runs on into
//! ```
//!
//! The whole is reduced once and then cut, not reduced tile by tile, so two
//! tiles meet along the very same corners: their skins leave no gap and do
//! not overlap, and no border has to be kept as fine as what is drawn.
//!
//! A tile's neighbours and its surface are asked for each time a tile
//! leaves, for every tile beside it, so they read the index (`index`): the
//! tile's own faces and those at its border's corners, not every face of
//! the solid.

mod cells;
mod close;
mod divided;
mod index;
#[cfg(all(test, feature = "physics_scenarios"))]
mod scenes;
#[cfg(test)]
mod tests;
mod weld;

pub use cells::{TileId, ON_CUT};
pub use close::Unclosed;
pub use divided::Division;
