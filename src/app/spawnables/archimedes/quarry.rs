//! What Archimedes' things are made of.

use crate::app::spawnables::masonry::Rock;
use crate::app::spawnables::shared::gilt::gilt;
use crate::app::spawnables::MaterialCtx;
use crate::core::error::EngineResult;
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;
use crate::rendering::pattern;
use crate::rendering::reflection::Reflects;
use crate::rendering::substance::palette::Palette;
use crate::rendering::substance::{self, Substance};
use crate::sculpture::Slot;

const TEXTURE_SIZE: u32 = 256;
/// Fixed, so that everything here is of one quarry and shares its textures.
const STONE_SEED: u32 = 212;
const OAK_SEED: u32 = 287;

pub(super) const STONE_SLOT: Slot = Slot(0);
pub(super) const OAK_SLOT: Slot = Slot(1);
pub(super) const GILT_SLOT: Slot = Slot(2);
pub(super) const MATERIAL_COUNT: usize = 3;

/// The white stone of Syracuse: a young limestone, porous and light.
const SYRACUSAN: Substance = Substance {
    name: "syracusan limestone",
    palette: Palette::from_base_const(Colour::new(0.78, 0.72, 0.60, 1.0), 0.14)
        .with_dark(Colour::new(0.56, 0.49, 0.38, 1.0)),
    ..substance::LIMESTONE.with_coefficients(0.1, 0.75, 1500.0)
};

/// Weathered bronze's weight, for the bob, which is gilded.
const BRONZE: Substance = Substance {
    name: "bronze",
    ..substance::LIMESTONE.with_coefficients(0.1, 0.5, 8800.0)
};

/// Raw limestone, paler where it has just broken.
pub(super) const STONE: Rock = Rock {
    substance: SYRACUSAN,
    slot: STONE_SLOT,
    fresh: Colour::new(1.25, 1.25, 1.3, 1.0),
};
/// Seasoned oak.
pub(super) const OAK: Rock = Rock {
    substance: substance::OAK,
    slot: OAK_SLOT,
    fresh: Colour::new(1.4, 1.3, 1.2, 1.0),
};
/// The same oak under gilding.
pub(super) const GILDED_OAK: Rock = Rock {
    slot: GILT_SLOT,
    ..OAK
};
/// The same stone under gilding.
pub(super) const GILDED_STONE: Rock = Rock {
    slot: GILT_SLOT,
    ..STONE
};
/// Gilded bronze.
pub(super) const GILDED_BRONZE: Rock = Rock {
    substance: BRONZE,
    slot: GILT_SLOT,
    fresh: Colour::WHITE,
};

/// The materials the slots stand for, in their order.
pub(super) fn materials(ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
    Ok(vec![
        ctx.patterned(
            &SYRACUSAN,
            &pattern::DRESSED_STONE,
            STONE_SEED,
            TEXTURE_SIZE,
        )?,
        ctx.patterned(&substance::OAK, &pattern::MOTTLE, OAK_SEED, TEXTURE_SIZE)?,
        ctx.materials
            .register(gilt().with_reflections(Reflects::Sky)),
    ])
}
