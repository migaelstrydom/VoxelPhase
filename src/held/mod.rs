//! Solids held to the world that collide as the triangles of their skin, tile by tile, and the walls their tiles gain where a neighbour has left.
//!
//! ```text
//!   a sculpted solid's Division (fit) ──▶ a Skin per tile, each a triangle
//!                                         surface, colliders of one static body
//!        │  a blast, a blow, ground gone: some tiles leave
//!        ▼  (each then collides as its hull, or is gone)
//!   HeldTiles ── HeldTilesSystem ──▶ the surfaces of the tiles that stood
//!                                    next to them, made anew with walls
//! ```
//!
//! Anything welded where it stands and laid in the tiles of a `Division` can
//! carry a [`HeldTiles`]; nothing here knows what it is. Design:
//! `docs/COLLIDER_FIT.md`, "Held solids".

mod components;
mod skin;
mod systems;
#[cfg(test)]
mod tests;

pub use components::HeldTiles;
pub use skin::Skin;
pub use systems::HeldTilesSystem;
