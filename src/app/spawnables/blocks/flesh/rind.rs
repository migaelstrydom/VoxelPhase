//! Flesh-stone's skin, cut into its texture: the undefined pink stuff
//! Bosch's fountain of life is made of, neither stone nor flesh. He keeps
//! it undefined by keeping it architectural: soft flutes run up its sides,
//! a few round openings pierce it, pale streaks show in it, all in its one
//! pink. Detail is how people recognise meat, so there is little of it; the
//! block speaks by its gloss and swell, and what is inside shows only in
//! the red of its openings.
//!
//! ```text
//!   sides: soft vertical flutes, swelling, not grooved ─┬─ round openings
//!   crown (top and bottom): plain                     └─ pale streaks
//! ```

use std::f32::consts::TAU;

use crate::app::spawnables::blocks::texels::{each_texel, smoothstep};
use crate::core::error::EngineResult;
use crate::rendering::carving::Carving;
use crate::rendering::colour::Colour;
use crate::utils::noise::{fbm_2d_periodic, scatter};

/// The full range of the relief, in texture widths: an opening's depth.
const DEPTH: f32 = 0.04;

/// Flutes across a side, and how far below their crowns the hollows
/// between them sit.
const FLUTES: f32 = 3.0;
const FLUTE_HEIGHT: f32 = 0.5;

/// Openings: cells across a face, the share of cells that hold one, an
/// opening's radii, how far its lip stands, and the red of its hollow.
const OPENING_CELLS: u32 = 5;
const OPENING_CHANCE: f32 = 0.25;
const OPENING_SIZE: (f32, f32) = (0.018, 0.014);
const LIP_HEIGHT: f32 = 0.06;
const HOLLOW: Colour = Colour::new(0.78, 0.34, 0.36, 1.0);
const HOLLOW_TINT: f32 = 0.8;

/// Pale streaks: their pearly colour, how thin, and the most they tint.
const STREAK: Colour = Colour::new(0.97, 0.82, 0.78, 1.0);
const STREAK_WIDTH: f32 = 0.025;
const STREAK_TINT: f32 = 0.18;

/// Which face of a flesh-stone block is cut.
#[derive(Clone, Copy, Debug)]
pub enum FleshFace {
    /// A side whose texture's `v` runs up the block: its flutes run along
    /// `v`, set out across `u`.
    UpV,
    /// A side whose texture's `u` runs up the block.
    UpU,
    /// The top or bottom.
    Crown,
}

impl FleshFace {
    /// How much of an opening covers `(u, v)`: `1` in its hollow, and how
    /// much of its lip.
    fn opening(u: f32, v: f32) -> (f32, f32) {
        let cell = 1.0 / OPENING_CELLS as f32;
        let (i, j) = ((u / cell).floor(), (v / cell).floor());
        let key = (i as u32) * 31 + j as u32;
        if 0.5 + 0.5 * scatter(key, 11) > OPENING_CHANCE {
            return (0.0, 0.0);
        }
        let centre = (
            (i + 0.5 + 0.25 * scatter(key, 12)) * cell,
            (j + 0.5 + 0.25 * scatter(key, 13)) * cell,
        );
        let (dx, dy) = (u - centre.0, v - centre.1);
        let reach = ((dx / OPENING_SIZE.0).powi(2) + (dy / OPENING_SIZE.1).powi(2)).sqrt();
        let hollow = smoothstep(1.0, 0.75, reach);
        let lip = smoothstep(1.7, 1.2, reach) * smoothstep(0.9, 1.1, reach);
        (hollow, lip)
    }
}

impl Carving for FleshFace {
    fn id(&self) -> &'static str {
        match self {
            FleshFace::UpV => "flesh-side-v",
            FleshFace::UpU => "flesh-side-u",
            FleshFace::Crown => "flesh-crown",
        }
    }

    fn depth(&self) -> f32 {
        DEPTH
    }

    fn carve(&self, pixels: &mut [u8], size: u32) -> EngineResult<()> {
        each_texel(pixels, size, |mut texel| {
            let (u, v) = (texel.u, texel.v);
            let across = match self {
                FleshFace::UpV => Some(u),
                FleshFace::UpU => Some(v),
                FleshFace::Crown => None,
            };
            let mut height = across.map_or(1.0, |across| {
                let swell = 0.5 + 0.5 * (TAU * (across * FLUTES + 0.5)).cos();
                FLUTE_HEIGHT + (1.0 - FLUTE_HEIGHT) * swell
            });

            let (hollow, lip) = Self::opening(u, v);
            height = (height - LIP_HEIGHT * (1.0 - lip)).max(0.0) + LIP_HEIGHT * (1.0 - lip);
            height = height.min(1.0 - hollow);

            let streaks = fbm_2d_periodic(u * 3.0, v * 3.0, 4, 0.5, 2.0, 29, Some(3));
            let streak = smoothstep(STREAK_WIDTH, 0.0, (streaks - 0.5).abs());

            texel.blend([STREAK.r, STREAK.g, STREAK.b], streak * STREAK_TINT);
            texel.blend([HOLLOW.r, HOLLOW.g, HOLLOW.b], hollow * HOLLOW_TINT);
            texel.cut(height);
        });
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::spawnables::blocks::texels::blank;

    fn heights(face: FleshFace) -> Vec<f32> {
        let size = 256;
        let mut pixels = blank(size);
        face.carve(&mut pixels, size).expect("carves");
        pixels
            .chunks_exact(4)
            .map(|t| t[3] as f32 / 255.0)
            .collect()
    }

    /// A few openings pierce it deep; the rest is flutes or plain.
    #[test]
    fn openings_are_few_and_deep() {
        for face in [FleshFace::UpV, FleshFace::Crown] {
            let heights = heights(face);
            let deep = heights.iter().filter(|&&h| h < 0.3).count() as f32 / heights.len() as f32;
            assert!(deep > 0.0 && deep < 0.03, "{face:?}: openings cover {deep}");
        }
    }

    /// A side's flutes run up it: its relief changes across `u` and not
    /// along `v`, away from its openings.
    #[test]
    fn a_side_s_flutes_run_up_it() {
        let heights = heights(FleshFace::UpV);
        let at = |u: f32, v: f32| heights[(v * 256.0) as usize * 256 + (u * 256.0) as usize];
        let crest = at(0.5, 0.02);
        assert!((at(0.5, 0.98) - crest).abs() < 0.02);
        assert!(at(1.0 / 3.0, 0.02) < crest - 0.05);
    }
}
