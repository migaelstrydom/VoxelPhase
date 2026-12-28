//! What a level's objects are spawned into, made with their looks sculpted
//! beside it.
//!
//! ```text
//!   Level ─┬─▶ materials (their textures painted) ─▶ terrain ─▶ water ─┬─▶ LevelSetting
//!          └─▶ every object's looks sculpted, on threads of their own ─┘
//! ```
//!
//! Sculpting asks for nothing but the level. Painting leaves most cores idle
//! and terrain does not, so the painting comes first, for the sculpting to be
//! well on by the time the terrain wants them.

use std::thread;

use super::data::Level;
use super::spawner::{
    create_level_materials, create_level_terrain, create_level_water, sculpt_looks, LevelMaterials,
};
use crate::core::error::EngineResult;
use crate::rendering::material::MaterialManagerBuilder;
use crate::resources::textures::TextureManager;
use crate::terrain::TerrainWorld;
use crate::water::WaterWorld;

/// All of a level but its objects.
pub struct LevelSetting {
    /// What its objects are drawn in.
    pub materials: LevelMaterials,
    pub terrain: TerrainWorld,
    /// If it has any.
    pub water: Option<WaterWorld>,
}

impl LevelSetting {
    /// `level`'s, its materials registered with `material_builder`, which must
    /// not be built before. Every look its objects ask for is sculpted by the
    /// time this returns, so that spawning them finds it made.
    pub fn make(
        level: &Level,
        texture_manager: &TextureManager,
        material_builder: &mut MaterialManagerBuilder,
    ) -> EngineResult<Self> {
        thread::scope(|scope| {
            scope.spawn(|| sculpt_looks(level));
            let materials = create_level_materials(level, texture_manager, material_builder)?;
            let terrain = create_level_terrain(level, texture_manager)?;
            let water = create_level_water(level, &terrain);
            Ok(Self {
                materials,
                terrain,
                water,
            })
        })
    }
}
