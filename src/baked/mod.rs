//! Baked art: the slow steps of making a look (its coarser levels, the
//! hulls and surfaces fitted to it) kept on disk by what they were made
//! from, so that a launch finds them made (`docs/BAKED_ART.md`).
//!
//! ```text
//!   what a step is made from ──bytes──▶ key ──▶ <cache>/v<VERSION>/<step>-<key>
//!                                                 ├─ there ──bytes──▶ what it made
//!                                                 └─ not ──▶ made now; saved only by `bake`
//! ```
//!
//! Off unless the program calls [`open`]: tests always make art afresh.

mod store;

#[cfg(test)]
pub(crate) use store::reread;
pub use store::{kept, open, BakedTally, Mode, VERSION};
