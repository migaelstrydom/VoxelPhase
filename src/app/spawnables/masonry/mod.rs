//! Loose masonry: stones that collide as exactly what is drawn of them,
//! bonded into pieces, which stand by their weight and crack when they land
//! hard. What the temple and the horned gate are built of.
//!
//! ```text
//!   solid   Solid: a flat-faced convex shape, collided and drawn as one
//!   piece   Rock: what a stone is cut from
//!           Stone: a Solid of a Rock, and what dresses it
//!           Piece: one body of bonded Stones, and how it cracks
//! ```

mod piece;
mod solid;

pub use piece::{sculpture, Joint, Piece, Rock, Stone, BY_THE_METRE, TEXTURE_SPAN};
pub use solid::Solid;
