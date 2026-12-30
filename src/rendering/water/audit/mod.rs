//! A drawn river mesh checked against the water it was drawn from: water
//! drawn where none is (`strays`), and holes where some is (`gaps`).

mod gaps;
mod strays;

pub use gaps::{gaps, Gap, GapKind};
pub use strays::{indexed_within, worst_stray, Drawn, Stray};
