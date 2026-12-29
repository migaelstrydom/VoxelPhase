//! Distant mountains: the range on a level's horizon, there only to be looked at.
//!
//! ```text
//!   level file ── DistantMountain ──▶ Mountain ──▶ its Sheets ──▶ one model, an entity
//!                 (where, how big,    (its body    (body, peaks)
//!   water ─────── Footing ──────────▶  and peaks)
//!                 (floats, or stands in the sea)
//! ```
//!
//! They are drawn and nothing more. No voxels lie behind them, nothing
//! collides with them, and neither the water nor the terrain knows of them, so
//! the sea runs on past their feet and a fall ends where it would without
//! them. A player would pass straight through one: what can be reached is
//! built as ground.

mod config;
mod mountain;
mod spawn;

pub use config::DistantMountain;
pub use mountain::Footing;
pub use spawn::{distant_mountain_material, spawn_distant_mountains};
