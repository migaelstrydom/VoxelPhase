//! Clay: a form modelled as lumps pressed together and smoothed, hollowed
//! and carved, then skinned with a dense mesh.
//!
//! ```text
//!   lumps (balls, limbs) ──smooth union──▶ a solid, as a distance field
//!        ├── relief: folds, lumps and scales raised on its surface
//!        ├── hollow: only a shell of it kept
//!        └── cuts: lumps carved out of it (sockets, mouths, breaks)
//!   field ──skin(spacing)──▶ mesh: a vertex per cell the surface crosses,
//!                            its normal the field's gradient, its colour the
//!                            lumps' colours blended, its occlusion how
//!                            closed-in the surface is there
//! ```
//!
//! Where [`super::parts`] sets ellipsoids side by side and shades the crease
//! between them, clay has no crease: a toe runs into a foot and a foot into
//! an ankle as flesh does. It has no texture coordinates either, so what is
//! painted on it is painted on its vertices ([`super::paint`]) and its fine
//! grain comes from its material.

mod form;
mod grid;
mod lump;
mod net;
mod region;
mod relief;
mod samples;
mod skin;

pub use form::Clay;
pub use lump::Lump;
pub use relief::Relief;
