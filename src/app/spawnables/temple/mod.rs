//! The Greek temple: loose marble stacked on a stylobate that the ground
//! holds up, block by block.
//!
//! ```text
//!   def          TempleDef: the spawnable, its marble, and where each piece stands
//!   layout       TempleLayout: every length, from the columns' height and number
//!   column       the fluted shafts and their capitals
//!   entablature  the beams on them: architrave, painted frieze, cornice
//!   pediment     the gables: the five solids in front, Euclid's figure behind
//!   ceiling      the coffered slabs under the roof, on beams of their own
//!   roof         its two panels, tiled, and the ornaments on them
//!   palmette     the fan of petals those ornaments are
//!   paint        the colours of its frieze, pediments and roof
//!   piece        MarblePiece: one body of bonded Stones, and how it cracks
//!   paving       Paver: a stone of the floor as it is dressed and inlaid
//!   solid        Solid: a flat-faced shape, collided and drawn as one
//!   stylobate    Stylobate: the stepped floor, laid in paving blocks that each
//!                stand on a footing of their own
//! ```

mod ceiling;
mod column;
mod def;
mod entablature;
mod layout;
mod paint;
mod palmette;
mod paving;
mod pediment;
mod piece;
mod roof;
mod solid;
mod stylobate;

pub(crate) use def::sculptures;
pub use def::{TempleDef, MARBLE, MARBLE_PATTERN};
