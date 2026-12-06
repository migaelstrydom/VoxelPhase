//! The marble reason's blocks are cut from, the ashlar and the column drum:
//! one quarry, one texture seed, one look where it breaks.

use crate::app::spawnables::MaterialCtx;
use crate::core::error::EngineResult;
use crate::fracture::BreakFace;
use crate::rendering::colour::Colour;
use crate::rendering::material::{MaterialId, SurfaceFinish};
use crate::rendering::pattern;
use crate::rendering::substance::palette::Palette;
use crate::rendering::substance::{self, Substance};

/// Honed marble, whiter than the temple's weathered ivory: the crisp
/// register the garden's warm ground is read against. Warm and matte all the
/// same, as the temple's is, or its shaded faces mirror the sky and read as
/// ice; a little sheen on the honed margin, and grey-blue veins dark enough
/// that warm light does not turn the field to concrete.
///
/// Its density is a gameplay value: heavy enough to sink, and too heavy for
/// the hero to shove a block of it big enough to stand on. Blasts, falls and
/// seesaws move it; a drum of it rolls.
pub const MARBLE: Substance = Substance {
    finish: SurfaceFinish {
        roughness: 0.6,
        metallic: 0.0,
    },
    palette: Palette::from_base_const(Colour::new(0.9, 0.87, 0.81, 1.0), 0.06)
        .with_dark(Colour::new(0.79, 0.75, 0.7, 1.0))
        .with_accent(Colour::new(0.48, 0.5, 0.56, 1.0)),
    ..substance::MARBLE.with_coefficients(0.05, 0.5, 2000.0)
};

/// The markings of the marble, as baked over its palette.
pub const PATTERN: &pattern::Pattern = &pattern::HONED_MARBLE;

/// One quarry for every block: one seed.
pub const SEED: u32 = 404;

/// Texels across the marble a break shows.
const BREAK_TEXTURE_SIZE: u32 = 256;

/// The colour of fresh marble where a block cracks, and how far across a
/// break one repeat of its texture reaches, m.
const FRESH: Colour = Colour::new(1.05, 1.06, 1.08, 1.0);
const BREAK_TEXTURE_SPAN: f32 = 1.0;

/// The material a break in the marble is drawn in.
pub fn break_material(ctx: &mut MaterialCtx) -> EngineResult<MaterialId> {
    ctx.patterned(&MARBLE, PATTERN, SEED, BREAK_TEXTURE_SIZE)
}

/// How a break in the marble is drawn, in `material` from [`break_material`].
pub fn breaks(material: MaterialId) -> BreakFace {
    BreakFace {
        material,
        colour: FRESH.to_vec4(),
        texture_span: BREAK_TEXTURE_SPAN,
    }
}
