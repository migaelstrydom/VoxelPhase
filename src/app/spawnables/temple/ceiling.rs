//! The coffered ceiling: marble beams across the temple with slabs on them,
//! resting on the entablature in the hollow under the roof.
//!
//! ```text
//!   across the temple                      along it
//!        ╱▔ roof ▔▔▔▔                       joint          joint
//!     ╱▔ ________________                 ____▼______________▼____ slabs
//!   ╱  _|_slab__|__slab__                 ▔▔▔▔▔▔▔|beam|▔▔▔▔▔▔▔▔▔▔▔
//!     |sill|____beam_____                  ↑ coffers: lapis, a star in each
//!     | side beam |
//! ```
//!
//! A length of it is one piece: a beam, a slab on it for each gap between
//! the front columns, and a sill under each outer slab, which closes the
//! chink over the entablature. A length is described with its foot at y 0
//! and its beam along x at z 0.

use std::f32::consts::TAU;

use nalgebra::{UnitQuaternion, Vector2, Vector3};

use super::entablature::{PAINTED, RELIEF};
use super::layout::TempleLayout;
use super::paint::{LAPIS, OCHRE};
use super::piece::Stone;
use super::solid::Solid;
use crate::rendering::colour::Colour;

/// Lengths as shares of the columns' height: how deep a beam hangs under the
/// slabs, half its width, and how thick a slab is.
const BEAM_H: f32 = 0.022;
const BEAM_HALF: f32 = 0.034;
const SLAB_H: f32 = 0.016;
/// About how long a coffer is, and half the width of the rib between two.
const COFFER: f32 = 0.14;
const RIB: f32 = 0.013;
/// How much of the entablature's half thickness, from its inner face out to
/// the columns' axes, the ceiling lies on.
const BEARING: f32 = 0.7;
/// Half the gap between two lengths, and between two slabs, m: they are
/// drawn closed.
const GAP: f32 = 0.002;
/// The blow that cracks a beam, as a share of the one that cracks a squat
/// block of the length's mass: it is long and thin, and a part of it.
const BENDS: f32 = 0.4;
/// The most a beam's hull is longer than it is high, the physics taking none
/// past a hundred: a longer beam is several, end to end.
const SLENDEREST: f32 = 90.0;
/// How far a star's points are from its middle, as a share of half its
/// coffer, and how far it stands out of the ground, m.
const STAR: f32 = 0.55;
const STAR_PROUD: f32 = 0.008;
/// How much further out a five-pointed star's points are than the corners
/// between them, where its edges run straight from point to point.
const POINTED: f32 = 2.618_034;

/// A length of the ceiling: where its beam is along the temple, and how far
/// it reaches each way from there, m.
#[derive(Clone, Copy)]
pub(super) struct Length {
    pub beam: f32,
    pub reach: [f32; 2],
}

/// The lengths of the ceiling of the temple laid out as `lay`: a beam
/// between each two side columns that face each other, but for the corners',
/// and the joints midway.
pub(super) fn lengths(lay: &TempleLayout) -> Vec<Length> {
    let end = lay.half_l - lay.beam_depth;
    let inner = ((2.0 * lay.half_l / lay.spacing).round() as usize).saturating_sub(1);
    let beams = inner.max(1);
    let first = -0.5 * (beams - 1) as f32 * lay.spacing;
    (0..beams)
        .map(|i| {
            let beam = first + i as f32 * lay.spacing;
            let joint = 0.5 * lay.spacing;
            Length {
                beam,
                reach: [
                    if i == 0 { beam + end } else { joint },
                    if i + 1 == beams { end - beam } else { joint },
                ],
            }
        })
        .collect()
}

/// The stones of a length of the ceiling reaching `reach` each way along z.
pub(super) fn ceiling(lay: &TempleLayout, reach: [f32; 2]) -> Vec<Stone> {
    let ch = lay.col_height;
    let (under, top) = (BEAM_H * ch, (BEAM_H + SLAB_H) * ch);
    // To the entablature's inner face, and to where it bears on it.
    let inside = lay.half_w - lay.beam_depth;
    let out = inside + BEARING * lay.beam_depth;
    let [back, front] = [-reach[0], reach[1]];
    let block = |x: [f32; 2], y: [f32; 2], z: [f32; 2]| {
        Solid::block(
            Vector3::new(x[0], y[0], z[0]),
            Vector3::new(x[1], y[1], z[1]),
        )
    };
    let half = BEAM_HALF * ch;
    let hulls = (2.0 * out / (SLENDEREST * under)).ceil() as usize;
    let cut = |i: usize| (2.0 * i as f32 / hulls as f32 - 1.0) * out;
    let beam = (0..hulls).map(|i| {
        let solid = block([cut(i), cut(i + 1)], [0.0, under], [-half, half]);
        let stone = Stone::plain(&solid).cracking_at(BENDS);
        if i == 0 {
            stone
        } else {
            stone.joined()
        }
    });

    let slabs = lay.front_gaps();
    let width = 2.0 * inside / slabs as f32;
    let mut stones: Vec<_> = beam.collect();
    for i in 0..slabs {
        let seen = [i, i + 1].map(|edge| edge as f32 * width - inside);
        let (first, last) = (i == 0, i + 1 == slabs);
        let x = [
            if first { -out } else { seen[0] },
            if last { out } else { seen[1] },
        ];
        let hull = block(
            [x[0] + GAP, x[1] - GAP],
            [under, top],
            [back + GAP, front - GAP],
        );
        let drawn = block(x, [under + RELIEF, top], [back, front]);
        let slab = Stone::new(&hull).drawn(&drawn, Colour::WHITE);
        let fields = [[back, -half], [half, front]];
        let coffered = fields
            .into_iter()
            .fold(slab, |slab, z| coffers(slab, seen, z, under, ch));
        stones.push(coffered);
        let sill = |x: [f32; 2]| {
            let solid = |gap: f32| block(x, [0.0, under], [back + gap, front - gap]);
            Stone::new(&solid(GAP))
                .drawn(&solid(0.0), Colour::WHITE)
                .joined()
        };
        if first {
            stones.push(sill([-out, -inside]));
        }
        if last {
            stones.push(sill([inside, out]));
        }
    }
    stones
}

/// `slab` with coffers carved in its underside, at `under`, over `x` and `z`.
fn coffers(slab: Stone, x: [f32; 2], z: [f32; 2], under: f32, ch: f32) -> Stone {
    let rib = RIB * ch;
    let ground = under + RELIEF - PAINTED;
    let field = Solid::block(
        Vector3::new(x[0], ground, z[0]),
        Vector3::new(x[1], under + RELIEF, z[1]),
    );
    let edges = |[low, high]: [f32; 2]| -> Vec<f32> {
        let count = ((high - low) / (COFFER * ch)).round().max(1.0) as usize;
        let edge = |i: usize| low + (high - low) * i as f32 / count as f32;
        (0..=count).map(edge).collect()
    };
    let (across, along) = (edges(x), edges(z));

    // The ribs' sections, cut off where the slab ends.
    let section = |middle: f32, [low, high]: [f32; 2], face: f32| {
        let at = |out: f32, y: f32| Vector2::new((middle + out).clamp(low, high), y);
        [
            at(-rib, ground),
            at(rib, ground),
            at(0.6 * rib, face),
            at(-0.6 * rib, face),
        ]
    };
    let turned = |solid: Solid| {
        solid.turned(UnitQuaternion::from_axis_angle(
            &Vector3::y_axis(),
            -TAU / 4.0,
        ))
    };
    let lengthwise = across
        .iter()
        .map(|&middle| Solid::prism(&section(middle, x, under - RELIEF), z[0], z[1]));
    // A hair less deep, so that no two ribs share a face where they cross.
    let crosswise = along.iter().map(|&middle| {
        let section = section(middle, z, under - 0.9 * RELIEF);
        turned(Solid::prism(&section, -x[1], -x[0]))
    });
    let slab = lengthwise
        .chain(crosswise)
        .fold(slab.drawn(&field, LAPIS), |slab, rib| {
            slab.drawn(&rib, Colour::WHITE)
        });

    let cells = across.windows(2).flat_map(|x| {
        along.windows(2).map(move |z| {
            let middle = Vector3::new(0.5 * (x[0] + x[1]), ground, 0.5 * (z[0] + z[1]));
            let room = 0.5 * (x[1] - x[0]).min(z[1] - z[0]);
            (middle, STAR * room)
        })
    });
    cells.fold(slab, |slab, (middle, radius)| {
        star(radius)
            .into_iter()
            .fold(slab, |slab, ray| slab.drawn(&ray.moved(middle), OCHRE))
    })
}

/// A pentagram's outline facing down, its points `radius` from the origin: a
/// flat-faced ray to each.
fn star(radius: f32) -> [Solid; 5] {
    let at = |turn: f32, radius: f32| {
        let (sin, cos) = (turn * TAU / 10.0).sin_cos();
        Vector2::new(radius * sin, radius * cos)
    };
    let down = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), TAU / 4.0);
    [0.0, 2.0, 4.0, 6.0, 8.0].map(|ray| {
        let corners = [
            Vector2::zeros(),
            at(ray - 1.0, radius / POINTED),
            at(ray, radius),
            at(ray + 1.0, radius / POINTED),
        ];
        Solid::prism(&corners, 0.0, STAR_PROUD).turned(down)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::spawnables::temple::layout::ROOF_SLOPE;
    use crate::app::spawnables::temple::TempleDef;

    fn layout(front_columns: u32, side_columns: u32) -> TempleLayout {
        TempleLayout::from_def(&TempleDef {
            pos: (0.0, 0.0, 0.0),
            column_height: 5.0,
            front_columns,
            side_columns,
        })
    }

    /// Whatever the number of columns, the lengths meet each other and fill
    /// the room between the gables.
    #[test]
    fn its_lengths_fill_the_room_between_the_gables() {
        for side_columns in 2..10 {
            let lay = layout(4, side_columns);
            let end = lay.half_l - lay.beam_depth;
            let reached = lengths(&lay).iter().fold(-end, |from, length| {
                assert!((length.beam - length.reach[0] - from).abs() < 1e-4);
                length.beam + length.reach[1]
            });
            assert!((reached - end).abs() < 1e-4);
        }
    }

    /// Its outer edges are under the roof with room to spare.
    #[test]
    fn it_fits_under_the_roof() {
        let lay = layout(4, 5);
        let out = lay.half_w - (1.0 - BEARING) * lay.beam_depth;
        let roof = lay.pediment_h - ROOF_SLOPE * out;
        assert!(roof - (BEAM_H + SLAB_H) * lay.col_height > 0.02);
    }
}
