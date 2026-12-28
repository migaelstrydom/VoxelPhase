//! Relief: what is raised on, or pressed into, a form's surface.

use std::f32::consts::TAU;

use nalgebra::Vector3;

use crate::utils::noise::fbm_perlin_3d;

/// Something raised on, or pressed into, a form's surface.
#[derive(Clone, Copy, Debug)]
pub enum Relief {
    /// Soft swellings in every direction: fat, lumps, an uneven casting.
    Lumps {
        /// Swellings to the metre.
        frequency: f32,
        /// How far they stand out and sink in, m.
        depth: f32,
        seed: u32,
    },
    /// Ridges that run along `along`: folds of cloth, wrinkles of skin.
    Folds {
        /// The way the folds run.
        along: Vector3<f32>,
        /// Folds to the metre across them.
        frequency: f32,
        /// How far a fold stands out, m.
        depth: f32,
        seed: u32,
    },
    /// Close-set bumps with creases between: scales, pebbled hide.
    Scales {
        /// Width of a scale, m.
        size: f32,
        /// How deep the creases between them are, m.
        depth: f32,
    },
    /// Ridges in rings about a point, each rising gently outward and
    /// falling away at its outer edge: the growth lines of a shell.
    Rings {
        /// The point the rings are about.
        about: Vector3<f32>,
        /// From one ridge to the next, m.
        spacing: f32,
        /// How far the proudest ridge stands out, m.
        depth: f32,
        seed: u32,
    },
    /// Scales that overlap like the tiles of a roof, laid in rows round an
    /// axis with each one's free edge toward the tail: a fish's flank.
    Shingles {
        /// A point on the axis the rows run round.
        origin: Vector3<f32>,
        /// The way the axis runs, toward the tail: the way the free edges
        /// face.
        toward: Vector3<f32>,
        /// Scales in a row, all the way round the axis. They are as wide
        /// as that makes them, so narrower where the form is.
        around: u32,
        /// From one row to the next, m: as much of a scale as shows.
        row: f32,
        /// How far a scale's free edge stands off the scale it lies on, m.
        depth: f32,
    },
}

/// Of a ring of [`Relief::Rings`]: the share of its width over which it
/// falls away, how far the rings wander from round in ring widths, and how
/// many ring widths a wander is long.
const RING_FALL: f32 = 0.3;
const RING_WANDER: f32 = 0.8;
const RING_WANDER_LENGTH: f32 = 3.0;

/// How far a shingle reaches from its middle, along the axis in rows and
/// round it in scales: enough that the rows before it always cover its
/// head.
const SHINGLE_REACH: (f32, f32) = (1.3, 0.62);

/// The narrowest a shingle is laid, in rows: narrower than this (near the
/// axis, where the rows pinch) and the scales fade out.
const SHINGLE_NARROWEST: (f32, f32) = (0.4, 1.0);

impl Relief {
    /// How far the surface is raised at `p`, m.
    pub(super) fn raise(&self, p: Vector3<f32>) -> f32 {
        match *self {
            Relief::Lumps {
                frequency,
                depth,
                seed,
            } => {
                let at = p * frequency;
                depth * fbm_perlin_3d(at.x, at.y, at.z, 3, 0.5, seed)
            }
            Relief::Folds {
                along,
                frequency,
                depth,
                seed,
            } => {
                // Squeezed along the folds, so the noise's features run that
                // way; a fold is where the field crosses zero.
                let along = along.normalize();
                let across = p - along * p.dot(&along) * 0.85;
                let at = across * frequency;
                let field = fbm_perlin_3d(at.x, at.y, at.z, 2, 0.5, seed);
                // Rounded at its crest and in its trough: a fold with an
                // edge to it is a crack.
                let off = (field.abs() * 2.5).min(1.0);
                depth * (1.0 - 2.0 * off * off * (3.0 - 2.0 * off))
            }
            Relief::Scales { size, depth } => {
                // The crease is the edge of a cell: far from the nearest
                // cell's middle.
                let at = p / size;
                let cell = at.map(f32::floor);
                let mut nearest = f32::MAX;
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        for dz in -1..=1 {
                            let c = cell + Vector3::new(dx as f32, dy as f32, dz as f32);
                            let jitter = Vector3::new(hash(c, 1), hash(c, 2), hash(c, 3));
                            nearest = nearest.min((at - c - jitter).norm());
                        }
                    }
                }
                -depth * (nearest * 1.6).clamp(0.0, 1.0).powi(2)
            }
            Relief::Rings {
                about,
                spacing,
                depth,
                seed,
            } => {
                let at = p / (spacing * RING_WANDER_LENGTH);
                let wander = fbm_perlin_3d(at.x, at.y, at.z, 2, 0.5, seed);
                let ring = (p - about).norm() / spacing + RING_WANDER * wander;
                let within = ring - ring.floor();
                // Level with the form at both its edges, so a ring may stand
                // prouder than its neighbour without a step between them.
                let rise = (within / (1.0 - RING_FALL)).min(1.0);
                let fall = ((1.0 - within) / RING_FALL).min(1.0);
                let proud = 0.4 + 0.6 * hash(Vector3::new(ring.floor(), 0.0, 0.0), seed);
                depth * proud * rise * fall * fall * (3.0 - 2.0 * fall)
            }
            Relief::Shingles {
                origin,
                toward,
                around,
                row,
                depth,
            } => {
                let axis = toward.normalize();
                let from_origin = p - origin;
                let along = from_origin.dot(&axis);
                let out = from_origin - axis * along;
                // Any two directions square to the axis and each other
                // serve to measure the way round it.
                let spare = if axis.y.abs() < 0.9 {
                    Vector3::y()
                } else {
                    Vector3::x()
                };
                let side = axis.cross(&spare).normalize();
                let up = side.cross(&axis);
                let round = out.dot(&side).atan2(out.dot(&up)) / TAU * around as f32;
                let rows = along / row;

                // The scale on top is the one nearest the head that reaches
                // here: every other row is laid half a scale round.
                let first = (rows - SHINGLE_REACH.0).ceil() as i32;
                let last = (rows + SHINGLE_REACH.0).floor() as i32;
                let top = (first..=last).find_map(|at| {
                    let shift = 0.5 * at.rem_euclid(2) as f32;
                    let column = (round - shift).round();
                    let across = (round - shift - column) / SHINGLE_REACH.1;
                    let down = (rows - at as f32) / SHINGLE_REACH.0;
                    (across * across + down * down < 1.0).then_some((at, column, across, down))
                });
                let Some((at, column, across, down)) = top else {
                    return -0.5 * depth;
                };
                // A tile tipped up toward its free edge, a little domed
                // across, and no two quite alike.
                let tipped = (0.5 + 0.5 * down) * (0.8 + 0.2 * (1.0 - across * across));
                let own = 0.75 + 0.5 * hash(Vector3::new(at as f32, column, 0.0), 4);
                // Where the rows pinch toward the axis the scales give out.
                let width = TAU * out.norm() / around as f32 / row;
                let (none, whole) = SHINGLE_NARROWEST;
                let shown = ((width - none) / (whole - none)).clamp(0.0, 1.0);
                depth * shown * (tipped * own - 0.5)
            }
        }
    }

    /// The most the raising can change over a metre, m: how much steeper
    /// than a plain distance it can make the field.
    pub(super) fn steepness(&self) -> f32 {
        match *self {
            Relief::Lumps {
                frequency, depth, ..
            } => depth.abs() * frequency * 2.5,
            Relief::Folds {
                frequency, depth, ..
            } => depth.abs() * frequency * 12.5,
            Relief::Scales { size, depth } => depth.abs() / size * 3.2,
            // A ring falls away over a share of its width, and the wander
            // crowds the rings as much again.
            Relief::Rings { spacing, depth, .. } => {
                depth.abs() / spacing * (1.5 / RING_FALL) * (1.0 + RING_WANDER)
            }
            // A free edge is a step, which no slope bounds; what it can
            // move the surface by is already allowed for by its reach.
            Relief::Shingles { row, depth, .. } => depth.abs() / row * 2.0,
        }
    }

    /// The furthest it moves the surface either way, m.
    pub(super) fn reach(&self) -> f32 {
        match *self {
            Relief::Lumps { depth, .. }
            | Relief::Folds { depth, .. }
            | Relief::Scales { depth, .. }
            | Relief::Rings { depth, .. }
            | Relief::Shingles { depth, .. } => depth.abs(),
        }
    }
}

/// A number in 0..1 for a cell and a salt.
fn hash(cell: Vector3<f32>, salt: u32) -> f32 {
    let [x, y, z] = [cell.x, cell.y, cell.z].map(|c| c as i32 as u32);
    let mut h = x.wrapping_mul(73_856_093)
        ^ y.wrapping_mul(19_349_663)
        ^ z.wrapping_mul(83_492_791)
        ^ salt.wrapping_mul(0x9E37_79B1);
    h ^= h >> 15;
    h = h.wrapping_mul(0x2C1B_3C6D);
    h ^= h >> 12;
    (h >> 8) as f32 / (1u32 << 24) as f32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shingles_climb_toward_the_tail_and_drop_at_each_free_edge() {
        let (row, depth) = (0.02, 0.004);
        let shingles = Relief::Shingles {
            origin: Vector3::zeros(),
            toward: -Vector3::z(),
            around: 24,
            row,
            depth,
        };
        // Down a flank a tenth of a metre off the axis, in half-millimetre
        // steps: the surface climbs, and drops back about once a row.
        let at = |step: usize| shingles.raise(Vector3::new(0.1, 0.0, -0.0005 * step as f32));
        let (mut climbs, mut drops) = (0, 0);
        for step in 0..400 {
            let change = at(step + 1) - at(step);
            assert!(at(step).abs() <= depth);
            if change < -0.2 * depth {
                drops += 1;
            } else if change > 0.0 {
                climbs += 1;
            }
        }
        assert!((5..=12).contains(&drops), "{drops} free edges in ten rows");
        assert!(climbs > 300, "it climbed for only {climbs} steps of 400");
        // Hard by the axis, where a scale would be a sliver, there is none.
        assert_eq!(shingles.raise(Vector3::new(0.001, 0.0, -0.05)), 0.0);
    }
}
