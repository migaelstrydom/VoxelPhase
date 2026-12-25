//! Archimedes' garden: the theorem he was proudest of, and his tomb.
//!
//! A sphere and a cone weigh together what the cylinder that encloses either
//! weighs, and he found it by hanging the solids on a balance. Here is the
//! balance, and here are the solids; nothing knows the answer but the masses.
//!
//! ```text
//!   quarry    what it is all made of: limestone, oak, gilding
//!   turned    TurnedStoneDef: a sphere, a cone or a cylinder of one bore, of
//!             the true solid's volume to a gram or so
//!   scales    the balance's pieces (`masonry`): frame, beam and pans
//!   balance   BalanceDef: stands the pieces and joins them
//!   tomb      ArchimedesTombDef: a column with a sphere in a cylinder on top
//! ```

mod balance;
mod quarry;
mod scales;
#[cfg(all(test, feature = "physics_scenarios"))]
mod scenarios;
mod tomb;
mod turned;

pub use balance::BalanceDef;
pub use tomb::ArchimedesTombDef;
pub use turned::{TurnedSolid, TurnedStoneDef};

pub(crate) use balance::sculptures as balance_sculptures;
pub(crate) use tomb::sculptures as tomb_sculptures;
pub(crate) use turned::sculptures as turned_sculptures;
