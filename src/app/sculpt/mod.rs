//! Looks made the old way, before sculptures (`crate::sculpture`): a
//! `SculptedPart` is an ovoid in a material, and `painted_model` mottles
//! them and shades where they meet. Kept for the creatures and spawnables
//! not yet ported; nothing new uses it.

pub mod paint;
pub mod parts;

pub use paint::{painted_meshes, painted_model};
pub use parts::SculptedPart;
