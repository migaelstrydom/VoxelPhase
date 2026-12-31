//! The water as it is drawn: for each chunk, one snapshot of everything its
//! surface shows, taken again once that has changed by more than can be seen.
//!
//! ```text
//!   field, after a step
//!     └─▶ each chunk that may have changed ──▶ has anything it shows moved?
//!           no  ──▶ drawn as it was
//!           yes ──▶ taken again: where each cell's water stands, its depth,
//!                   flow and foam; the faces the surface runs on across; the
//!                   falls leaving it and the jets landing in it
//!                     └─▶ its version moves, and those of the chunks round it
//!                         that draw something of it that moved
//! ```
//!
//! A corner of the drawn surface is a mean of the cells round it, so along a
//! border two chunks lay the same corners from the same cells. They meet only
//! if both read the same numbers, so a cell on a border keeps the ones its
//! neighbours were last told until it has moved enough to tell them again.
//!
//! Whether the surface runs on from one cell into the next is asked here
//! once, for every corner, square and shore that turns on it, and of the
//! field: it does unless the field has water falling over the edge between
//! them.

mod cell;
mod chunk;
mod falls;
mod joins;
mod sides;
mod water;

pub use cell::DrawnCell;
pub use falls::DrawnFall;
pub use water::DrawnWater;
