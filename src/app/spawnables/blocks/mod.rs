//! Blocks to move, stack and float, one family per material: the dressed
//! marble ashlar and the fluted column drum (reason's), timber, wicker,
//! coral and the garden's flesh-stone. A block's silhouette says it can be
//! moved; its material says how heavy it is and what it does.

mod ashlar;
mod coral;
mod drum;
mod faced;
mod flesh;
mod marble;
mod texels;
mod timber;
mod wicker;

pub(crate) use ashlar::sculptures as ashlar_sculptures;
pub use ashlar::AshlarDef;
pub(crate) use coral::sculptures as coral_sculptures;
pub use coral::CoralDef;
pub(crate) use drum::sculptures as drum_sculptures;
pub use drum::DrumDef;
pub(crate) use flesh::sculptures as flesh_sculptures;
pub use flesh::FleshStoneDef;
pub(crate) use timber::sculptures as timber_sculptures;
pub use timber::TimberDef;
pub(crate) use wicker::sculptures as wicker_sculptures;
pub use wicker::WickerDef;
