//! Work cut into a baked texture after its pattern: text engraved in a
//! stamp, a mason's dressing of a stone face. Whatever the cut is, it
//! recolours the texels it reaches and lowers the relief height the texture
//! carries in its alpha, which the shader turns into shaded walls.
//!
//! ```text
//!   pattern bake (RGBA, alpha = height 1) ──▶ Carving::carve ──▶ RGBA
//!                                                                 rgb = colour
//!                                                                 alpha = height
//! ```

use crate::core::error::EngineResult;

/// Something cut into a square texture laid once across the face that wears
/// it: the mesh must map that face across exactly `0..1`.
pub trait Carving {
    /// Names what is cut, for the texture cache: two carvings with the same
    /// id over the same bake must cut the same texture.
    fn id(&self) -> &'static str;

    /// How deep the deepest cut runs, in texture widths: what the material's
    /// relief is set to, since the alpha carries height across exactly this.
    fn depth(&self) -> f32;

    /// Cut into a square RGBA8 texture `size` texels across, whose alpha is
    /// height (`1` at the surface), as it is for any bake whose pattern
    /// carries no relief of its own.
    fn carve(&self, pixels: &mut [u8], size: u32) -> EngineResult<()>;
}
