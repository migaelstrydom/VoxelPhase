//! The gauge run over a level's objects as they spawn: what each collides
//! as against what it is drawn as (`docs/COLLIDER_FIT.md`).
//!
//! ```text
//!   level ──▶ RestTrial (headless) ──▶ each body ─┬─ what is drawn of it ─┐
//!                                                 └─ its colliders ───────┴─▶ gauge ──▶ ObjectFit
//! ```

mod drawn_of;
mod stand;
mod survey;

pub use stand::Stand;
pub use survey::{survey, Measured, ObjectFit, Standing, Survey};
