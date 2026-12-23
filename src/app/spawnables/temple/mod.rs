//! The Greek temple: loose marble stacked on a stylobate that the ground
//! holds up, block by block.
//!
//! ```text
//!   def          TempleDef: the spawnable, its marble, and where each piece stands
//!   layout       TempleLayout: every length, from the columns' height and number
//!   column       the fluted shafts and their capitals
//!   entablature  the beams on them: architrave, painted frieze, cornice
//!   pediment     the gables: the five solids in front, Euclid's figure behind
//!   roof         its two panels
//!   paint        the colours of its frieze and pediments
//!   piece        MarblePiece: one body of bonded Stones, and how it cracks
//!   solid        Solid: a flat-faced shape, collided and drawn as one
//!   stylobate    Stylobate: the stepped floor, laid in paving blocks that each
//!                stand on a footing of their own
//! ```

mod column;
mod def;
mod entablature;
mod layout;
mod paint;
mod pediment;
mod piece;
mod roof;
mod solid;
mod stylobate;

pub(crate) use def::sculptures;
pub use def::{TempleDef, MARBLE, MARBLE_PATTERN};
