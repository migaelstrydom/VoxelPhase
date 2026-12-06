//! Blocks to move, stack and float, one family per material: the dressed
//! marble ashlar and the fluted column drum (reason's), timber, wicker,
//! coral and the garden's flesh-stone. A block's silhouette says it can be
//! moved; its material says how heavy it is and what it does.

mod ashlar;
mod faced;
mod texels;
mod timber;
mod wicker;

pub(crate) use ashlar::sculptures as ashlar_sculptures;
pub use ashlar::AshlarDef;
pub(crate) use timber::sculptures as timber_sculptures;
pub use timber::TimberDef;
pub(crate) use wicker::sculptures as wicker_sculptures;
pub use wicker::WickerDef;
