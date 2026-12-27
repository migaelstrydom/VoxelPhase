//! The gauge: how far what collides strays from what is drawn, both ways
//! (`docs/COLLIDER_FIT.md`).
//!
//! ```text
//!   Drawn (closed triangles) ─────────┐
//!                                     ├──▶ gauge ──▶ Fit { proud, sunk }
//!   Collided: Shapes │ Triangles ─────┘
//!             │ Standing (both: a held solid's triangles, the shapes set in it)
//! ```
//!
//! *Proud* is collider outside what is drawn: what a thing stands on in the
//! air. *Sunk* is what is drawn outside its collider: what clips.
//!
//! And the fitter, which makes what collides from what is drawn and answers
//! with the gauge's reading of it:
//!
//! ```text
//!   Drawn ──▶ Fitter (HullFitter, within HullLimits) ──▶ Fitted { hulls, Fit }
//! ```
//!
//! And the reducer, which makes a surface that collides as its triangles:
//!
//! ```text
//!   drawn triangles ──▶ SurfaceReducer (within a Tolerance) ──▶ ReducedSurface { triangles, Fit }
//! ```
//!
//! And the division, which cuts such a surface into the tiles a solid comes
//! apart in:
//!
//! ```text
//!   ReducedSurface ──▶ Division ──cut_off (tile, plane)…──▶ surface (tile, which have left)
//! ```
//!
//! Fits and reduced surfaces are kept on disk by what they were made to
//! (`crate::baked`): after a change to how they are made, raise
//! `baked::VERSION`.

mod collided;
mod corners;
mod division;
mod drawn;
mod fitter;
mod gauge;
mod hull;
mod hull_fitter;
mod looks;
mod lump;
mod sampling;
mod shape_surface;
mod shapes;
mod standing;
mod surface_reducer;
mod triangles;

pub use collided::{Collided, SurfacePoint};
pub use division::{Division, TileId, Unclosed, ON_CUT};
pub use drawn::Drawn;
pub use fitter::{Fitted, Fitter, Tolerance};
pub use gauge::{gauge, gauge_where, gauge_within, proud, Fit};
pub use hull_fitter::{HullFitter, HullLimits, Wrapped};
pub use looks::{look_triangles, mesh_triangles, model_triangles};
pub use lump::cut_triangles;
pub use shapes::Shapes;
pub use standing::Standing;
pub use surface_reducer::{ReducedSurface, SurfaceReducer};
#[cfg(test)]
pub(crate) use triangles::tests::box_triangles;
pub use triangles::Triangles;
