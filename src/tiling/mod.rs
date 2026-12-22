//! Laying a sculpted solid in tiles it comes apart in: its look and the surface it collides as cut by one plan, and the hull each tile collides as once loose.
//!
//! ```text
//!   whoever knows the solid ──▶ CutPlan: a tree of cuts, and where its
//!   (an outcrop's clay)             │    tiles meet
//!                                   │ deal, by a Cutter
//!        ┌──────────────────────────┴─────────────┐
//!        ▼ LookCutter                             ▼ SurfaceCutter
//!   a look per tile                          a Division, a TileId per tile
//!        │ TileBuilder                            │ held::Skin
//!        ▼                                        ▼
//!   LooseTile: look, hull once loose         what each collides as, held
//! ```
//!
//! Nothing here knows how the cuts were chosen, or what the tiles become:
//! what bonds them, breaks them and holds them up is their owner's.

mod builder;
mod cutter;
mod plan;

pub use builder::{LooseTile, TileBuilder, STOOD_IN};
pub use cutter::{Cutter, LookCutter, SurfaceCutter, Takes};
pub use plan::{CutPlan, CutTree, Joint};
