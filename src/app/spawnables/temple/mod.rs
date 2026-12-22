//! The Greek temple: loose marble stacked on a stylobate that the ground
//! holds up, block by block.
//!
//! ```text
//!   def        TempleDef: the spawnable, its proportions and its marble
//!   stylobate  Stylobate: the stepped floor, laid in paving blocks that each
//!              stand on a footing of their own
//! ```

mod def;
mod stylobate;

pub(crate) use def::sculptures;
pub use def::{TempleDef, MARBLE, MARBLE_PATTERN};
