//! How a sculpture's levels look, drawn small without a GPU, and how much a
//! change from one to another shows.
//!
//! ```text
//!   camera: two levels drawn from one side, at the size they have on screen
//!   eye:    both blurred as an eye blurs them, their colours compared
//!   change: the patch that changes most ──▶ Change
//! ```
//!
//! How far a surface has moved does not say what is seen of it: a petal that
//! moves a centimetre can sink behind the plate it lies on, and a groove be
//! gone.

mod camera;
mod change;
mod eye;

pub use camera::{Camera, Drawn, Picture};
pub use change::{sides, Change};
