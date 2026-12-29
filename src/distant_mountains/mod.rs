//! Distant mountains: the range on a level's horizon, there only to be looked at.
//!
//! ```text
//!   level file ── DistantMountain ──▶ body, and spires as its     ──▶ a mesh each ──▶ one entity
//!                 (where, how big)     Character has them, joined
//!   water ─────── Footing ──────────▶ (roots under it, or a foot in the sea)
//!                                     an Oddity grown on a few
//! ```
//!
//! They are drawn and nothing more. No voxels lie behind them, nothing
//! collides with them, and neither the water nor the terrain knows of them, so
//! the sea runs on past their feet and a fall ends where it would without
//! them. A player would pass straight through one: what can be reached is
//! built as ground.

mod body;
mod brink;
mod character;
mod config;
mod joined;
mod mountain;
mod oddity;
mod round;
mod spawn;
mod spire;
mod stone;

pub use body::Footing;
pub use config::DistantMountain;
pub use spawn::{distant_mountain_material, spawn_distant_mountains};
