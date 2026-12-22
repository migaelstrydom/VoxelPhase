//! Sealed jars of wine, amphorae and pithoi: turned and pot-bellied, they
//! roll in a curve, leak when they are knocked and shatter into the sherds
//! of their own walls.
//!
//! ```text
//!   JarKind ──▶ Style (a row a kind: outline, handles, lid, cracks, paint)
//!   Wall (the outline, by distance along it)
//!     ├─ form   ──▶ the whole jar: Lathe, handles, stopper ──▶ hulls (HullFitter)
//!     ├─ paint  ──▶ its bands, a texture laid round and along the wall
//!     └─ sherds ──▶ the wall cut along jagged cracks: Sheets, a hull each
//!   JarDef ──spawn──▶ one body, Burstable (wine) with the sherds as its husk
//! ```
//!
//! `visual_bench jars` shows them whole, lying and broken.

mod def;
mod form;
mod kind;
mod paint;
mod sherds;
mod wall;

pub(crate) use def::sculptures;
pub use def::JarDef;
pub use kind::JarKind;
