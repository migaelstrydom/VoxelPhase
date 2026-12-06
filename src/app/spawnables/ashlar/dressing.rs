//! How a mason dressed each face of an ashlar, cut into its texture: the
//! detail lives in texels and relief, never in triangles, so a block is a
//! bevelled box however much work is on its faces.
//!
//! ```text
//!   every face:  smooth drafted margin ─┬─ claw-tooled field, sunk a few mm
//!   the top:     + lewis hole (lifted by) + two clamp cuttings (joined by)
//!   one side:    + the mason's letter, cut in the field
//!   hollows:     moss, wherever the cut runs deep enough to hold it
//! ```
//!
//! Lengths are fractions of the face, which the texture spans once from edge
//! to edge, so the dressing keeps its proportions on any size of block.

use crate::core::error::EngineResult;
use crate::rendering::carving::Carving;
use crate::rendering::colour::Colour;
use crate::rendering::engraving::{Align, CutFill, EngravedLine, Engraving};
use crate::utils::noise::fbm_2d_periodic;

/// The full range of the relief, in texture widths: as deep as the lewis
/// hole, about 3 cm on a block 0.8 m across. Every other cut is a share of it.
const DEPTH: f32 = 0.04;

/// Width of the smooth margin drafted round each face's edge (anathyrosis),
/// as a share of the face. Where blocks met, only this band touched.
const MARGIN: f32 = 0.07;

/// How wide the step from the margin down into the field is.
const STEP: f32 = 0.006;

/// Height of the field, below the margin: sunk a few millimetres.
const FIELD_HEIGHT: f32 = 0.88;

/// The field is left rougher, and scatters more: a shade darker, so the
/// margin reads as a pale frame even where the sun flattens the relief.
const FIELD_SHADE: f32 = 0.87;

/// The step down into the field catches grime: a fine darker line, how dark
/// at its middle.
const STEP_SHADE: f32 = 0.8;

/// The claw chisel's furrows: how many cross a face, which way they run (rad
/// from `u`), how deep they score, and how much the strokes wander.
const CLAW_FURROWS: f32 = 70.0;
const CLAW_ANGLE: f32 = 0.6;
const CLAW_DEPTH: f32 = 0.03;
const CLAW_WANDER: f32 = 4.0;

/// Pecking left between the furrows: shallow, uneven pits.
const PECK_DEPTH: f32 = 0.01;

/// The lewis hole in the middle of the top: half-length and half-width.
const LEWIS: (f32, f32) = (0.09, 0.035);

/// A clamp cutting on the top: a channel from the joint edge, ending in a
/// socket the clamp's bent end dropped into. Half-width of the channel, where
/// the socket's middle sits in from the edge, and its half-extents.
const CLAMP_CHANNEL: f32 = 0.012;
const CLAMP_SOCKET_AT: f32 = 0.115;
const CLAMP_SOCKET: (f32, f32) = (0.02, 0.04);

/// Height at the bottom of the sockets: the lewis hole runs the full depth.
const LEWIS_HEIGHT: f32 = 0.0;
const CLAMP_HEIGHT: f32 = 0.3;

/// How much darker the bottom of a socket is than the stone round it.
const SOCKET_SHADE: f32 = 0.45;

/// The mason's letter: how tall, as a share of the face, how deep it is cut
/// and how dark its strokes are.
const MARK_SIZE: f32 = 0.24;
const MARK_HEIGHT: f32 = 0.5;
const MARK_SHADE: f32 = 0.6;

/// Moss: its colour, how coarse its patches are, and how deep a cut must be
/// before it takes (a height below the face, from a trace to full). It
/// grows only in the sockets and the letter's strokes, in patches, and never
/// hides more than `MOSS_COVER` of the dark under it, so a hole still reads
/// as a hole and the field and edges stay clean.
const MOSS: Colour = Colour::new(0.27, 0.36, 0.13, 1.0);
const MOSS_PATCHES: f32 = 9.0;
const MOSS_HOLLOW: (f32, f32) = (0.35, 0.6);
const MOSS_COVER: f32 = 0.7;

/// How many texels an edge is softened over.
const SOFT_TEXELS: f32 = 1.2;

/// The letters masons cut, and the texture cache's name for each face
/// marked with one.
const MARKS: [(char, &str); 24] = [
    ('Α', "ashlar-mark-alpha"),
    ('Β', "ashlar-mark-beta"),
    ('Γ', "ashlar-mark-gamma"),
    ('Δ', "ashlar-mark-delta"),
    ('Ε', "ashlar-mark-epsilon"),
    ('Ζ', "ashlar-mark-zeta"),
    ('Η', "ashlar-mark-eta"),
    ('Θ', "ashlar-mark-theta"),
    ('Ι', "ashlar-mark-iota"),
    ('Κ', "ashlar-mark-kappa"),
    ('Λ', "ashlar-mark-lambda"),
    ('Μ', "ashlar-mark-mu"),
    ('Ν', "ashlar-mark-nu"),
    ('Ξ', "ashlar-mark-xi"),
    ('Ο', "ashlar-mark-omicron"),
    ('Π', "ashlar-mark-pi"),
    ('Ρ', "ashlar-mark-rho"),
    ('Σ', "ashlar-mark-sigma"),
    ('Τ', "ashlar-mark-tau"),
    ('Υ', "ashlar-mark-upsilon"),
    ('Φ', "ashlar-mark-phi"),
    ('Χ', "ashlar-mark-chi"),
    ('Ψ', "ashlar-mark-psi"),
    ('Ω', "ashlar-mark-omega"),
];

/// A mason's mark: one Greek capital, a different one per block, so blocks
/// tell apart in a stack.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MasonMark(usize);

impl MasonMark {
    /// The mark that is the letter `letter`, if masons cut it.
    pub fn of(letter: char) -> Option<Self> {
        MARKS.iter().position(|(mark, _)| *mark == letter).map(Self)
    }

    /// A mark picked by `seed`, for a block whose author named none.
    pub fn picked(seed: u32) -> Self {
        Self(seed as usize % MARKS.len())
    }

    pub fn letter(self) -> char {
        MARKS[self.0].0
    }

    fn id(self) -> &'static str {
        MARKS[self.0].1
    }

    /// Every letter a mark can be, for a load error that lists them.
    pub fn letters() -> String {
        MARKS.iter().map(|(letter, _)| *letter).collect()
    }
}

/// Which face of the block is dressed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Face {
    /// A bed or a joint face: margin and field.
    Plain,
    /// The top: with the lewis hole and the clamp cuttings.
    Top,
    /// A side with the mason's letter in its field.
    Marked(MasonMark),
}

/// The dressing of one face, cut into the marble's texture.
#[derive(Clone, Copy, Debug)]
pub struct FaceDressing(pub Face);

impl FaceDressing {
    /// How far the stone is cut down at `(u, v)` by the work on every face,
    /// as a height (`1` the face itself), how much of the field is there, and
    /// how much of the step down into it.
    fn dressed(u: f32, v: f32) -> (f32, f32, f32) {
        let from_edge = u.min(1.0 - u).min(v).min(1.0 - v);
        let field = smoothstep(MARGIN, MARGIN + STEP, from_edge);
        let along = u * CLAW_ANGLE.cos() + v * CLAW_ANGLE.sin();
        let wander = fbm_2d_periodic(u * 12.0, v * 12.0, 2, 0.5, 2.0, 11, Some(12));
        let furrow = 0.5
            + 0.5 * (std::f32::consts::TAU * (along * CLAW_FURROWS + wander * CLAW_WANDER)).sin();
        let peck = fbm_2d_periodic(u * 48.0, v * 48.0, 2, 0.5, 2.0, 23, Some(48));
        let tooled = FIELD_HEIGHT - CLAW_DEPTH * furrow - PECK_DEPTH * peck;
        let step = 1.0 - (2.0 * field - 1.0).abs();
        (1.0 + (tooled - 1.0) * field, field, step)
    }

    /// How much of `(u, v)` the top's sockets cover, and the height at their
    /// bottom.
    fn sockets(u: f32, v: f32, soft: f32) -> [(f32, f32); 2] {
        let lewis = rect(u, v, (0.5, 0.5), LEWIS, soft);
        let clamp = [CLAMP_SOCKET_AT, 1.0 - CLAMP_SOCKET_AT]
            .map(|at| {
                let channel_reach = CLAMP_SOCKET_AT * 0.5;
                let channel_mid = if at < 0.5 {
                    channel_reach
                } else {
                    1.0 - channel_reach
                };
                let channel = rect(
                    u,
                    v,
                    (channel_mid, 0.5),
                    (channel_reach, CLAMP_CHANNEL),
                    soft,
                );
                channel.max(rect(u, v, (at, 0.5), CLAMP_SOCKET, soft))
            })
            .into_iter()
            .fold(0.0_f32, f32::max);
        [(lewis, LEWIS_HEIGHT), (clamp, CLAMP_HEIGHT)]
    }

    /// The letter's strokes, one coverage per texel, rows running up the
    /// face: the face lays its texture's `v` along its own up, so a letter
    /// set as type is would read upside down.
    fn letter(mark: MasonMark, size: u32) -> EngineResult<Vec<f32>> {
        let set = Engraving {
            id: mark.id(),
            lines: vec![EngravedLine {
                text: mark.letter().to_string(),
                centre: (0.5, 0.5),
                size: MARK_SIZE,
                align: Align::Centre,
            }],
            depth: DEPTH,
            fill: CutFill::Darkened(MARK_SHADE),
        };
        let mask = set.mask(size)?;
        let size = size as usize;
        Ok((0..size * size)
            .map(|i| mask[(size - 1 - i / size) * size + i % size])
            .collect())
    }
}

impl Carving for FaceDressing {
    fn id(&self) -> &'static str {
        match self.0 {
            Face::Plain => "ashlar-plain",
            Face::Top => "ashlar-top",
            Face::Marked(mark) => mark.id(),
        }
    }

    fn depth(&self) -> f32 {
        DEPTH
    }

    fn carve(&self, pixels: &mut [u8], size: u32) -> EngineResult<()> {
        let letter = match self.0 {
            Face::Marked(mark) => Some(Self::letter(mark, size)?),
            _ => None,
        };
        let soft = SOFT_TEXELS / size as f32;
        for (i, texel) in pixels.chunks_exact_mut(4).enumerate() {
            let (x, y) = (i as u32 % size, i as u32 / size);
            let (u, v) = (
                (x as f32 + 0.5) / size as f32,
                (y as f32 + 0.5) / size as f32,
            );

            let (mut height, field, step) = Self::dressed(u, v);
            let mut shade = (1.0 + (FIELD_SHADE - 1.0) * field) * (1.0 + (STEP_SHADE - 1.0) * step);
            let mut cut = |cover: f32, bottom: f32, dark: f32| {
                height += (height.min(bottom) - height) * cover;
                shade *= 1.0 + (dark - 1.0) * cover;
            };
            if self.0 == Face::Top {
                for (cover, bottom) in Self::sockets(u, v, soft) {
                    cut(cover, bottom, SOCKET_SHADE);
                }
            }
            if let Some(letter) = &letter {
                cut(letter[i], MARK_HEIGHT, MARK_SHADE);
            }

            let patches = fbm_2d_periodic(
                u * MOSS_PATCHES,
                v * MOSS_PATCHES,
                3,
                0.5,
                2.0,
                37,
                Some(MOSS_PATCHES as i32),
            );
            let moss = MOSS_COVER
                * smoothstep(MOSS_HOLLOW.0, MOSS_HOLLOW.1, 1.0 - height)
                * smoothstep(0.4, 0.6, patches);

            let stone = [0, 1, 2].map(|c| texel[c] as f32 / 255.0 * shade);
            let moss_colour = [MOSS.r, MOSS.g, MOSS.b];
            for c in 0..3 {
                let colour = stone[c] + (moss_colour[c] - stone[c]) * moss;
                texel[c] = (colour.clamp(0.0, 1.0) * 255.0).round() as u8;
            }
            let surface = texel[3] as f32 / 255.0;
            texel[3] = (surface.min(height).clamp(0.0, 1.0) * 255.0).round() as u8;
        }
        Ok(())
    }
}

fn smoothstep(edge0: f32, edge1: f32, x: f32) -> f32 {
    let t = ((x - edge0) / (edge1 - edge0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// How much of `(u, v)` an axis-aligned rectangle about `centre` of
/// `half` extents covers, its edges softened over `soft`.
fn rect(u: f32, v: f32, centre: (f32, f32), half: (f32, f32), soft: f32) -> f32 {
    let outside = ((u - centre.0).abs() - half.0).max((v - centre.1).abs() - half.1);
    smoothstep(soft, -soft, outside)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SIZE: u32 = 128;

    fn carved(face: Face) -> Vec<u8> {
        let mut pixels = vec![200; (SIZE * SIZE * 4) as usize];
        for texel in pixels.chunks_exact_mut(4) {
            texel[3] = 255;
        }
        FaceDressing(face).carve(&mut pixels, SIZE).expect("carves");
        pixels
    }

    fn height(pixels: &[u8], u: f32, v: f32) -> f32 {
        let (x, y) = ((u * SIZE as f32) as u32, (v * SIZE as f32) as u32);
        pixels[((y * SIZE + x) * 4 + 3) as usize] as f32 / 255.0
    }

    /// The margin is the face itself and the field is sunk below it: the
    /// band along the edge is what catches the light round the block.
    #[test]
    fn the_margin_stands_proud_of_the_field() {
        let face = carved(Face::Plain);
        assert!(height(&face, 0.03, 0.5) > 0.99);
        assert!(height(&face, 0.3, 0.6) < 0.92);
    }

    /// Only the top is cut for lifting: its lewis hole runs the full depth.
    #[test]
    fn only_the_top_has_a_lewis_hole() {
        assert!(height(&carved(Face::Top), 0.5, 0.5) < 0.05);
        assert!(height(&carved(Face::Plain), 0.5, 0.5) > 0.7);
    }

    /// A marked face has its letter cut below the field.
    #[test]
    fn a_marked_face_carries_its_letter() {
        let lowest = |pixels: &[u8]| pixels.chunks_exact(4).map(|t| t[3]).min().unwrap();
        let mark = MasonMark::of('Π').unwrap();
        assert!(lowest(&carved(Face::Marked(mark))) < lowest(&carved(Face::Plain)));
    }

    /// The cache tells faces apart by id: no two marks share one.
    #[test]
    fn every_mark_has_its_own_id() {
        for (i, (_, a)) in MARKS.iter().enumerate() {
            for (_, b) in &MARKS[i + 1..] {
                assert_ne!(a, b);
            }
        }
        assert_eq!(MasonMark::of('Ω').map(MasonMark::letter), Some('Ω'));
        assert_eq!(MasonMark::of('W'), None);
    }
}
