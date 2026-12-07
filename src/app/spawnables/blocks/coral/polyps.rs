//! A coral head's surface, cut into its texture: the cups its polyps lived
//! in (corallites), packed edge to edge, each walled off from its
//! neighbours by a ridge and ribbed inside by radial septa, all in the one
//! glazed blue Bosch paints his fountains in.
//!
//! ```text
//!   jittered grid of cup centres ──▶ nearest two ──▶ wall where they tie
//!   cup: sinks from its wall to its floor, ribbed by septa round its centre
//!   colour: one blue, walls a little lighter, cups a little deeper
//! ```

use crate::app::spawnables::blocks::texels::{each_texel, smoothstep};
use crate::core::error::EngineResult;
use crate::rendering::carving::Carving;
use crate::rendering::colour::Colour;
use crate::utils::noise::{fbm_2d_periodic, scatter};

/// The full range of the relief, in texture widths: a cup's depth.
const DEPTH: f32 = 0.03;

/// Cups across a face, and how far each strays from its grid point, as a
/// share of the spacing.
const CUPS: u32 = 6;
const JITTER: f32 = 0.35;

/// A wall's half-width, as a share of the spacing, and how far down a cup's
/// floor is.
const WALL: f32 = 0.08;
const FLOOR: f32 = 0.15;

/// Septa round a cup, and how high they stand off its floor.
const SEPTA: f32 = 8.0;
const SEPTUM_RISE: f32 = 0.25;

/// The walls' lighter blue and how far they are tinted to it, and how dark
/// a cup's floor is: one hue throughout, the cups told by relief and gloss
/// more than by paint, or a pale net over dark floors reads as crackle
/// glaze and shimmers at a distance.
const WALL_COLOUR: Colour = Colour::new(0.58, 0.72, 0.92, 1.0);
const WALL_TINT: f32 = 0.35;
const FLOOR_SHADE: f32 = 0.88;

/// The surface of every face of a coral block.
#[derive(Clone, Copy, Debug)]
pub struct Corallites;

impl Corallites {
    /// The cup centre of grid cell `(i, j)`, in face coordinates.
    fn centre(i: i32, j: i32) -> (f32, f32) {
        let key = (i + 64) as u32 * 131 + (j + 64) as u32;
        let spacing = 1.0 / CUPS as f32;
        (
            (i as f32 + 0.5 + JITTER * scatter(key, 1)) * spacing,
            (j as f32 + 0.5 + JITTER * scatter(key, 2)) * spacing,
        )
    }

    /// At `(u, v)`: how far into its cup from the wall (in spacings), and
    /// the bearing round the cup's centre.
    fn nearest(u: f32, v: f32) -> (f32, f32) {
        let spacing = 1.0 / CUPS as f32;
        let (ci, cj) = ((u / spacing).floor() as i32, (v / spacing).floor() as i32);
        let (mut first, mut second) = (f32::MAX, f32::MAX);
        let mut bearing = 0.0;
        for i in ci - 1..=ci + 1 {
            for j in cj - 1..=cj + 1 {
                let (x, y) = Self::centre(i, j);
                let d = ((u - x).powi(2) + (v - y).powi(2)).sqrt();
                if d < first {
                    second = first;
                    first = d;
                    bearing = (v - y).atan2(u - x);
                } else if d < second {
                    second = d;
                }
            }
        }
        ((second - first) * 0.5 / spacing, bearing)
    }
}

impl Carving for Corallites {
    fn id(&self) -> &'static str {
        "coral-corallites"
    }

    fn depth(&self) -> f32 {
        DEPTH
    }

    fn carve(&self, pixels: &mut [u8], size: u32) -> EngineResult<()> {
        each_texel(pixels, size, |mut texel| {
            let (inside, bearing) = Self::nearest(texel.u, texel.v);
            let wall = smoothstep(WALL + 0.04, WALL, inside);
            let sink = smoothstep(WALL * 0.5, WALL + 0.1, inside);
            let septum = (0.5 + 0.5 * (bearing * SEPTA).cos()).powi(3);
            let floor = FLOOR + SEPTUM_RISE * septum * (1.0 - smoothstep(0.3, 0.45, inside));
            let height = 1.0 + (floor - 1.0) * sink;
            texel.shade(1.0 + (FLOOR_SHADE - 1.0) * sink * (1.0 - 0.25 * septum));
            texel.blend(
                [WALL_COLOUR.r, WALL_COLOUR.g, WALL_COLOUR.b],
                wall * WALL_TINT,
            );
            texel.cut(height);
        });
        Ok(())
    }
}

/// The coral's inside, as a break shows it: a pale skeleton riddled with
/// pores where its polyps' channels ran, the same blue as its glaze gone
/// chalky, so a broken piece is still plainly coral.
#[derive(Clone, Copy, Debug)]
pub struct CoralCore;

/// Pores across a repeat of the core's texture, how much of it they open,
/// and how dark their depths are.
const CORE_PORES: f32 = 14.0;
const CORE_OPEN: f32 = 0.55;
const CORE_DEPTH_SHADE: f32 = 0.55;

impl Carving for CoralCore {
    fn id(&self) -> &'static str {
        "coral-core"
    }

    fn depth(&self) -> f32 {
        DEPTH
    }

    fn carve(&self, pixels: &mut [u8], size: u32) -> EngineResult<()> {
        let period = CORE_PORES as i32;
        each_texel(pixels, size, |mut texel| {
            let (u, v) = (texel.u * CORE_PORES, texel.v * CORE_PORES);
            let porous = fbm_2d_periodic(u, v, 3, 0.5, 2.0, 53, Some(period));
            let pore = smoothstep(CORE_OPEN, CORE_OPEN + 0.12, porous);
            texel.shade(1.0 + (CORE_DEPTH_SHADE - 1.0) * pore);
            texel.cut(1.0 - pore);
        });
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::spawnables::blocks::texels::blank;

    /// The face is mostly cups, walled by narrow ridges at full height.
    #[test]
    fn cups_are_walled_by_ridges() {
        let size = 256;
        let mut pixels = blank(size);
        Corallites.carve(&mut pixels, size).expect("carves");
        let heights: Vec<f32> = pixels
            .chunks_exact(4)
            .map(|t| t[3] as f32 / 255.0)
            .collect();
        let ridge = heights.iter().filter(|&&h| h > 0.95).count() as f32 / heights.len() as f32;
        let deep = heights.iter().filter(|&&h| h < 0.5).count() as f32 / heights.len() as f32;
        assert!((0.05..0.4).contains(&ridge), "ridges cover {ridge}");
        assert!(deep > 0.3, "cups cover {deep}");
    }

    /// Faces wear the same cups whatever block they are on, so the walls do
    /// not jump between neighbouring texels of one face.
    #[test]
    fn a_cup_centre_is_fixed() {
        assert_eq!(Corallites::centre(3, 4), Corallites::centre(3, 4));
    }

    /// A break shows pores: some of the core is cut deep, most stands.
    #[test]
    fn the_core_is_porous() {
        let size = 128;
        let mut pixels = blank(size);
        CoralCore.carve(&mut pixels, size).expect("carves");
        let heights: Vec<f32> = pixels
            .chunks_exact(4)
            .map(|t| t[3] as f32 / 255.0)
            .collect();
        let open = heights.iter().filter(|&&h| h < 0.5).count() as f32 / heights.len() as f32;
        assert!((0.1..0.5).contains(&open), "pores open {open} of it");
    }
}
