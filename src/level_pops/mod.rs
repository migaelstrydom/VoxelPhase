//! Whether a look visibly changes where a coarser level of detail takes over:
//! each drawn before and after, at the size it has there, and compared.
//!
//! ```text
//!   Sculpted ──each coarser level──▶ the distance it takes over at
//!                 │                  (its deviation is a pixel there)
//!                 ▼
//!   sculpture::seen: both levels drawn at that size, and compared (no GPU)
//!                 ▼
//!   survey: the worst side of each level of every look, the worst look first
//!   sheet:  before, after and the difference, as a picture
//! ```
//!
//! The sculptor holds a level back until the change to it hardly shows from a
//! few sides (`Sculpture::sculpt`); this looks from others.

mod sheet;
mod survey;

pub use sheet::sheet;
pub use survey::{survey, LookPops, Pop};
