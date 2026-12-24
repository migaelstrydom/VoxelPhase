//! Whether a look visibly changes where a coarser level of detail takes over:
//! each drawn before and after, at the size it has there, and compared.
//!
//! ```text
//!   Sculpted ──each coarser level──▶ the distance it takes over at
//!                 │                  (its deviation is a pixel there)
//!                 ▼
//!   camera: both levels drawn at that size, from several sides (no GPU)
//!                 ▼
//!   eye:    both blurred as an eye blurs, and their colours compared ──▶ Pop
//!                 ▼
//!   survey: the worst side of each level of every look, the worst look first
//!   sheet:  before, after and the difference, as a picture
//! ```
//!
//! A level's deviation says how far its surface has moved, and not what is
//! seen of it: a petal that moves a centimetre can sink behind the plate it
//! lies on, and a groove be gone.

mod camera;
mod eye;
mod sheet;
mod survey;

pub use sheet::sheet;
pub use survey::{survey, LookPops, Pop};
