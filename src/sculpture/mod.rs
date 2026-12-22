//! Sculptures: a look described as shapes (`crate::shape`) placed in parts
//! and slots, tinted, and shaded where they meet, made once at its finest
//! and simplified into every coarser level, and drawn in whatever materials
//! a level gives its slots.
//!
//! ```text
//!   Sculpture ──sculpt()──▶ Sculpted (every level, against slots; cached)
//!     Part: shapes in slots · tints · splits     .model(ids, origin) ──▶ Model with its levels
//!     contact shade                              .looks(ids) ──▶ a Look per part, with its levels
//!                                                .rest_mesh(part, slot) ──▶ for a deformer
//!                                                .collision_surface(part, tolerance) ──▶ triangles to collide as (kept)
//! ```
//!
//! How to build a spawnable's look with one: `src/app/spawnables/README.md`.

mod cache;
mod describe;
pub mod pattern;
mod sculpted;
mod simplify;
mod surfaces;
mod tally;
mod tint;

pub use cache::{millimetres, MadeOnce, SculptCache};
pub use describe::{Part, Sculpture, Slot, Take};
pub use pattern::{Clouds, SkinPattern, Spots, Veins};
pub use sculpted::Sculpted;
pub use simplify::flats_merged;
pub use tally::SculptTally;
pub use tint::{Blush, ContactShade, Grime, Mottle, Spot, Tint};
