//! Baked art: the slow steps of making a look (its coarser levels, the
//! hulls and surfaces fitted to it) kept on disk by what they were made
//! from, so that a launch finds them made (`docs/BAKED_ART.md`).
//!
//! ```text
//!   what a step is made from ──words──▶ key ──▶ <cache>/v<VERSION>/<step>-<key>
//!                                                 ├─ there ──words──▶ what it made
//!                                                 └─ not ──▶ made now; saved only by `bake`
//! ```
//!
//! Off unless the program calls [`open`]: tests always make art afresh.

mod store;
mod words;

pub use store::{kept, open, BakedTally, Use, VERSION};
pub use words::{write_triangles, Reader, Words};
