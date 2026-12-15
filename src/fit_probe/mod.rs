//! The gauge run over a level's objects, as they spawn or as a blast leaves
//! them: what each collides as against what it is drawn as
//! (`docs/COLLIDER_FIT.md`).
//!
//! ```text
//!   level ──▶ RestTrial (headless) ──▶ blasts, played out ──▶ each body
//!                                                                │
//!                  ┌─ what is drawn of it ─┐                     │
//!                  └─ its colliders ───────┴─▶ gauge ──▶ ObjectFit
//!                                          └─▶ a loose piece against the ground ──▶ Lying
//!
//!   one of every kind ──▶ survey ──▶ catalogue: each kind held to the
//!                                    tolerance or to what it is let off
//! ```

mod blast;
mod catalogue;
mod floor;
mod lying;
mod stand;
mod survey;

pub use blast::Aftermath;
pub use catalogue::{allowance, catalogue, catalogue_level, let_off, Judged, KindFit};
pub use floor::{floor, Rested};
pub use lying::Lying;
pub use stand::Stand;
pub use survey::{survey, Measured, ObjectFit, Refit, Standing, Survey, Surveyed};
