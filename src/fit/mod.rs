//! The gauge: how far what collides strays from what is drawn, both ways
//! (`docs/COLLIDER_FIT.md`).
//!
//! ```text
//!   Drawn (closed triangles) ─────────┐
//!                                     ├──▶ gauge ──▶ Fit { proud, sunk }
//!   Collided: Shapes │ Triangles ─────┘
//! ```
//!
//! *Proud* is collider outside what is drawn: what a thing stands on in the
//! air. *Sunk* is what is drawn outside its collider: what clips.

mod collided;
mod drawn;
mod gauge;
mod sampling;
mod shape_surface;
mod shapes;
mod triangles;

pub use collided::{Collided, SurfacePoint};
pub use drawn::Drawn;
pub use gauge::{gauge, gauge_where, Fit};
pub use shapes::Shapes;
#[cfg(test)]
pub(crate) use triangles::tests::box_triangles;
pub use triangles::Triangles;
