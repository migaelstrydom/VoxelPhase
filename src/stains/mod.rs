//! Stains: marks left on the ground by what bursts, leaks or spills on it,
//! kept as strokes on the CPU and drawn by the terrain's shader.
//!
//! ```text
//!   a burst, a leak ──Stroke──▶ Stains (resource) ◀── StainSystem: dries them
//!                                   │
//!                     RenderSystem ─┴─▶ StainBins ──▶ stain table (set 0, binding 6)
//!                                                          │
//!                                    shader/stain.glsl ◀───┘ over the terrain's albedo
//! ```
//!
//! What a stain looks like is its [`StainKind`]'s [`StainLook`]; where it
//! lies and how it is shaped is its [`Stroke`]s.

mod bins;
mod drop_key;
mod kind;
mod stains;
mod stroke;
mod system;

pub use bins::{
    bucket_of, cell_of, StainBins, BUCKET_CAPACITY, STAIN_BUCKETS, STAIN_CELL, STAIN_MAX_INDICES,
};
pub use drop_key::StainDropSystem;
pub use kind::{StainKind, StainLook};
pub use stains::{Stains, StrokeId, STAIN_CAPACITY};
pub use stroke::Stroke;
pub use system::StainSystem;
