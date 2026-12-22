//! The cupped half of a giant oyster's shell, empty: frilled and chalky
//! outside, pearl inside. It rocks under whoever steps in, floats as a boat,
//! and slides down what is steep. Turned over, it is a low hump to hop on.
//!
//! ```text
//!   Outline (seen from above) ──▶ how far a point has grown out from the beak
//!     ├─ form  ──▶ the dish: Sheets for its outside, inside and lip
//!     ├─ paint ──▶ chalk in layers, and pearl with its scar, laid from above
//!     └─ tiles ──▶ the dish cut in a middle and two rings, a hull each
//!   OysterShellDef ──spawn──▶ one body, displacing the air it holds
//! ```
//!
//! `visual_bench oyster` shows it lying open and turned over.

mod def;
mod form;
mod outline;
mod paint;
mod tiles;

pub(crate) use def::sculptures;
pub use def::OysterShellDef;
