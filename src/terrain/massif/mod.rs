//! Massifs: ground modelled as clay is, from masses pressed together and
//! hollows cut out of them, for terrain that reads as sculpted rather than
//! built.
//!
//! ```text
//!   Outline (plan) ─┐
//!   Profile (section): MassProfile | HollowProfile ─┴─▶ Extrusion ─▶ Field
//!
//!   masses  ─┐
//!   hollows ─┴─▶ Massif (smooth union, smooth subtract) ─▶ Relief ─▶ rasterise ◀─ SkinPaint
//! ```
//!
//! Each piece is a [`Field`](super::field::Field) or wraps one, so a new kind
//! of part is a new `Profile` (or any `Field`), and a new kind of surface
//! treatment another wrapper. Walkable tops stay at their authored heights:
//! the shoulder rounds only their edges, and the relief leaves what faces up
//! alone. Design: `docs/MASSIFS.md`.

mod build;
mod hollow;
mod mass;
mod massif;
mod outline;
mod profile;
mod relief;
mod skin;
mod slope;

pub use build::{massif_of, rasterise_massif};
pub use hollow::HollowProfile;
pub use mass::MassProfile;
pub use massif::{Massif, FUSE_DEPTH};
pub use outline::Outline;
pub use profile::{Extrusion, Profile};
pub use relief::Relief;
pub use skin::SkinPaint;
pub use slope::{Ramp, Sloped};
#[cfg(test)]
mod tests;
