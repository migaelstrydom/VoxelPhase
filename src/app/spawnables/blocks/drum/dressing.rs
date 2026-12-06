//! A column drum's beds (the flat ends where drums met), cut into their
//! texture: a drafted ring, a rougher middle, and the square socket the
//! wooden dowel sat in that centred one drum on the next (the empolion).
//! The flutes are the drum's geometry, not its texture.
//!
//! ```text
//!   bed: smooth ring ─ step ─ pecked middle ─ square socket, moss in it
//! ```

use std::f32::consts::TAU;

use crate::app::spawnables::blocks::texels::{each_texel, rect, smoothstep};
use crate::core::error::EngineResult;
use crate::rendering::carving::Carving;
use crate::rendering::colour::Colour;
use crate::utils::noise::fbm_2d_periodic;

/// The full range of the relief, in texture widths.
const DEPTH: f32 = 0.04;

/// A bed: the drafted ring's inner edge, as a radius in texture widths (the
/// bed's rim is at 0.5), the pecked middle's height and shade, and the
/// empolion's half-width, height and shade.
const RING_INNER: f32 = 0.36;
const MIDDLE_HEIGHT: f32 = 0.88;
const MIDDLE_SHADE: f32 = 0.88;
const PECK_DEPTH: f32 = 0.04;
const SOCKET: f32 = 0.06;
const SOCKET_HEIGHT: f32 = 0.0;
const SOCKET_SHADE: f32 = 0.45;

/// Moss: its colour and the most of a hollow's dark it may hide.
const MOSS: Colour = Colour::new(0.27, 0.36, 0.13, 1.0);
const MOSS_COVER: f32 = 0.7;

/// The cutting of a drum's bed, its texture once across the drum's
/// diameter.
#[derive(Clone, Copy, Debug)]
pub struct DrumBed;

impl DrumBed {
    /// A bed at `(u, v)`: height and shade, and how much moss.
    fn bed(u: f32, v: f32, soft: f32) -> (f32, f32, f32) {
        let radius = ((u - 0.5).powi(2) + (v - 0.5).powi(2)).sqrt();
        let middle = smoothstep(RING_INNER + 0.006, RING_INNER - 0.006, radius);
        let peck = fbm_2d_periodic(u * 48.0, v * 48.0, 2, 0.5, 2.0, 43, Some(48));
        let furrow = 0.5 + 0.5 * (TAU * (u + v) * 50.0).sin();
        let pecked = MIDDLE_HEIGHT - PECK_DEPTH * (0.5 * peck + 0.5 * furrow);
        let mut height = 1.0 + (pecked - 1.0) * middle;
        let mut shade = 1.0 + (MIDDLE_SHADE - 1.0) * middle;
        let socket = rect(u, v, (0.5, 0.5), (SOCKET, SOCKET), soft);
        height += (height.min(SOCKET_HEIGHT) - height) * socket;
        shade *= 1.0 + (SOCKET_SHADE - 1.0) * socket;
        let patches = fbm_2d_periodic(u * 9.0, v * 9.0, 3, 0.5, 2.0, 37, Some(9));
        let moss = MOSS_COVER * socket * smoothstep(0.4, 0.6, patches);
        (height, shade, moss)
    }
}

impl Carving for DrumBed {
    fn id(&self) -> &'static str {
        "drum-bed"
    }

    fn depth(&self) -> f32 {
        DEPTH
    }

    fn carve(&self, pixels: &mut [u8], size: u32) -> EngineResult<()> {
        let soft = 1.2 / size as f32;
        each_texel(pixels, size, |mut texel| {
            let (height, shade, moss) = Self::bed(texel.u, texel.v, soft);
            texel.shade(shade);
            texel.blend([MOSS.r, MOSS.g, MOSS.b], moss);
            texel.cut(height);
        });
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::spawnables::blocks::texels::{blank, height_at};

    const SIZE: u32 = 256;

    /// A bed has its dowel socket in the middle and a smooth ring at its rim.
    #[test]
    fn a_bed_has_its_socket_and_ring() {
        let mut bed = blank(SIZE);
        DrumBed.carve(&mut bed, SIZE).expect("carves");
        assert!(height_at(&bed, SIZE, 0.5, 0.5) < 0.05);
        assert!(height_at(&bed, SIZE, 0.5, 0.06) > 0.99);
        assert!(height_at(&bed, SIZE, 0.5, 0.3) < 0.92);
    }
}
