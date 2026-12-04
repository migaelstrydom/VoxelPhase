mod block;
mod ice_box;
mod igloo;
mod wall;

pub(crate) use block::sculptures as block_sculptures;
#[cfg(test)]
pub use block::IceBlock;
pub use block::{
    ice_block_mesh, ice_cleaving, ice_uvs, ice_wedge_mesh, texture_spread as ice_texture_spread,
};
pub use ice_box::IceBoxDef;
pub(crate) use igloo::sculptures as igloo_sculptures;
pub use igloo::IglooDef;
pub use wall::IceWallDef;
