//! The form of a mountain: a body, and spires that rise out of it and hang
//! from it.
//!
//! ```text
//!            ╱╲
//!       ╱╲  ╱  ╲       peaks: spires, each round an axis of its own,
//!      ╱  ╲╱    ╲ ╱╲          leaning a little, its foot sunk in the body
//!    ╭─────────────────╮
//!    ╰╮     Body      ╭╯  ← widest at the mountain's `at`
//!      ╲ ╱╲     ╱╲  ╱
//!       ╲╱  ╲  ╱  ╲╱      roots: the same turned down, if it floats
//!            ╲╱                  (standing in a sea it has none, and its
//!                                body goes on down under the water)
//! ```
//!
//! Each is one surface round an axis, cut into gullies by noise and meshed as
//! a [`Sheet`], so its triangles lie along its outline. They pass into each
//! other, and where they meet is a gully like the rest.

use std::f32::consts::{FRAC_PI_2, TAU};

use nalgebra::{Vector2, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};

use super::config::DistantMountain;
use crate::shape::Sheet;
use crate::utils::noise::perlin_3d;

/// Quads round the body, and from its foot to its crown.
const BODY_GRID: (u32, u32) = (44, 16);
/// Quads round a spire, and from its foot to its tip.
const SPIRE_GRID: (u32, u32) = (26, 14);

/// How high the body's crown rises over its widest part, of the mountain's
/// height.
const CROWN: f32 = 0.3;
/// How far down a floating mountain's body goes, and the longest of its
/// roots, of its radius.
const KEEL: f32 = 0.4;
const ROOT: f32 = 1.35;
/// How many roots it has.
const ROOTS: u32 = 4;
/// How the body rises and falls inland of its widest part: 0.5 is a dome's
/// round, 1 a cone's straight slope.
const SLOPE: f32 = 0.75;
/// How far up and down a floating mountain's brink wanders, of its radius,
/// and how many times it does so across one.
const WANDER: f32 = 0.55;
const WANDERS: f32 = 1.3;
/// How far under the sea a standing one's foot goes, m, and how much wider it
/// is there.
const FOOT: f32 = 12.0;
const FOOT_SPREAD: f32 = 0.2;

/// How deep gullies cut into a spire and into the body, of the radius there.
const SPIRE_GULLIES: f32 = 0.3;
const BODY_GULLIES: f32 = 0.26;

/// Step the slope of a surface is read over, of the unit square.
const SLOPE_STEP: f32 = 1e-3;

/// The turn from one spire to the next, which never lines three up.
const GOLDEN_TURN: f32 = 0.381_966;

/// What a mountain stands on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Footing {
    /// Nothing: it floats, roots hanging from it.
    Air,
    /// The bed of a sea, out of sight.
    Sea,
}

/// The surfaces of the mountain `asked` for, in a frame whose origin is its
/// `at`.
pub fn sheets(asked: &DistantMountain, footing: Footing) -> Vec<Sheet> {
    let mut rng = StdRng::seed_from_u64(u64::from(asked.seed));
    let peaks = Spire::cluster(asked.peaks, asked.height, asked.radius, &mut rng);
    let (roots, wander) = match footing {
        Footing::Air => {
            let depth = asked.radius * ROOT;
            let roots = Spire::cluster(ROOTS, -depth, asked.radius, &mut rng);
            (roots, WANDER)
        }
        Footing::Sea => (Vec::new(), 0.0),
    };
    let brink = Brink {
        radius: asked.radius,
        wander,
        seed: asked.seed,
    };
    let body = Body::of(asked, footing);
    let mut sheets = vec![round_sheet(BODY_GRID, move |turn, up| {
        brink.bend(body.point(turn, up))
    })];
    sheets.extend(peaks.into_iter().chain(roots).map(|spire| {
        round_sheet(SPIRE_GRID, move |turn, up| {
            brink.bend(spire.point(turn, up))
        })
    }));
    sheets
}

/// The line round a mountain where it is widest.
#[derive(Clone, Copy)]
struct Brink {
    radius: f32,
    /// How far up and down it wanders, of its radius.
    wander: f32,
    seed: u32,
}

impl Brink {
    /// `point` moved up or down with the brink: the whole form is bent as one,
    /// less the farther from the brink's height, and not at all a radius off
    /// it.
    fn bend(&self, point: Vector3<f32>) -> Vector3<f32> {
        let at = point / self.radius * WANDERS;
        let near = (1.0 - point.y.abs() / self.radius).max(0.0);
        let wave = perlin_3d(at.x, 0.5, at.z, self.seed);
        point + Vector3::y() * self.radius * self.wander * near * wave
    }
}

/// The body the spires stand on.
#[derive(Clone, Copy)]
struct Body {
    radius: f32,
    /// Height of its crown over its widest part, m.
    crown: f32,
    footing: Footing,
    seed: u32,
}

impl Body {
    fn of(asked: &DistantMountain, footing: Footing) -> Self {
        Self {
            radius: asked.radius,
            crown: asked.height * CROWN,
            footing,
            seed: asked.seed,
        }
    }

    /// Where its surface is, `turn` of the way round and `up` of the way from
    /// its foot to the middle of its crown.
    fn point(&self, turn: f32, up: f32) -> Vector3<f32> {
        let below = 1.0 - 2.0 * up;
        let (out, height) = if below > 0.0 {
            match self.footing {
                Footing::Air => {
                    let out = (below * FRAC_PI_2).cos();
                    (out, -self.radius * KEEL * (1.0 - out).powf(SLOPE))
                }
                Footing::Sea => (1.0 + FOOT_SPREAD * below, -FOOT * below),
            }
        } else {
            let out = (below * FRAC_PI_2).cos();
            (out, self.crown * (1.0 - out).powf(SLOPE))
        };
        let around = heading(turn);
        let out =
            self.radius * out * gullied(around, height / self.radius, BODY_GULLIES, self.seed);
        around * out + Vector3::y() * height
    }
}

/// A spire: a peak, or turned down, a root.
#[derive(Clone, Copy)]
struct Spire {
    /// Middle of its foot.
    foot: Vector3<f32>,
    /// Radius of its foot, m.
    radius: f32,
    /// From its foot up to its tip, m: below zero for a root.
    height: f32,
    /// How far its tip stands aside of its foot, m.
    lean: Vector3<f32>,
    seed: u32,
}

impl Spire {
    /// `count` spires on a body of `radius`: one of the whole `height` near
    /// its middle, and lesser ones round it.
    fn cluster(count: u32, height: f32, radius: f32, rng: &mut StdRng) -> Vec<Self> {
        let first = rng.gen_range(0.0..1.0);
        (0..count)
            .map(|nth| {
                let turn = first + nth as f32 * GOLDEN_TURN + rng.gen_range(-0.05..0.05);
                let (aside, share, breadth) = if nth == 0 {
                    (rng.gen_range(0.05..0.2), 1.0, 0.7)
                } else {
                    let share = rng.gen_range(0.38..0.78);
                    (rng.gen_range(0.4..0.55), share, 0.34 + 0.26 * share)
                };
                let foot = radius * breadth;
                Self {
                    foot: heading(turn) * radius * aside,
                    radius: foot,
                    height: height * share,
                    lean: heading(rng.gen_range(0.0..1.0)) * foot * rng.gen_range(0.1..0.45),
                    seed: rng.gen(),
                }
            })
            .collect()
    }

    /// Where its surface is, `turn` of the way round and `up` of the way from
    /// its lower end to its upper.
    fn point(&self, turn: f32, up: f32) -> Vector3<f32> {
        let along = if self.height < 0.0 { 1.0 - up } else { up };
        let left = 1.0 - along;
        // Blunt at the tip, and spreading to its foot.
        let slender = 0.62 * left.powf(0.65) + 0.38 * left.powf(2.5);
        let around = heading(turn);
        let height = self.height * along;
        let out =
            self.radius * slender * gullied(around, height / self.radius, SPIRE_GULLIES, self.seed);
        self.foot + self.lean * along * along + around * out + Vector3::y() * height
    }
}

/// The level direction `turn` of the way round.
fn heading(turn: f32) -> Vector3<f32> {
    let (sin, cos) = (turn * TAU).sin_cos();
    Vector3::new(cos, 0.0, sin)
}

/// What gullies leave of a radius of 1 towards `around`, `up` radii up: ribs
/// standing at about 1, and gullies `depth` deep between them that run down
/// more than round.
fn gullied(around: Vector3<f32>, up: f32, depth: f32, seed: u32) -> f32 {
    let rib = |across: f32, along: f32, seed: u32| {
        let at = around * across;
        1.0 - perlin_3d(at.x, up * along, at.z, seed).abs() * 2.0
    };
    let ribs = 0.75 * rib(1.1, 0.4, seed) + 0.25 * rib(2.3, 0.9, seed.wrapping_add(1));
    1.0 - depth * (1.0 - ribs)
}

/// A surface round an axis, `point(turn, up)`, as a sheet that closes on
/// itself.
fn round_sheet(
    (columns, rows): (u32, u32),
    point: impl Fn(f32, f32) -> Vector3<f32> + Send + Sync + 'static,
) -> Sheet {
    Sheet::new(columns, rows, move |at: Vector2<f32>| {
        let (turn, up) = (at.x, at.y);
        // Read a step in from an end drawn in to a point, where there is no
        // way round.
        let inside = up.clamp(2.0 * SLOPE_STEP, 1.0 - 2.0 * SLOPE_STEP);
        let round = point(turn + SLOPE_STEP, inside) - point(turn - SLOPE_STEP, inside);
        let rise = point(turn, inside + SLOPE_STEP) - point(turn, inside - SLOPE_STEP);
        let normal = rise.cross(&round).normalize();
        (point(turn, up), normal)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shape::Shape;

    fn asked(seed: u32) -> DistantMountain {
        DistantMountain {
            at: (0.0, 0.0, 0.0),
            radius: 30.0,
            height: 90.0,
            peaks: 4,
            seed,
        }
    }

    fn heights(asked: &DistantMountain, footing: Footing) -> (f32, f32) {
        sheets(asked, footing)
            .iter()
            .flat_map(|sheet| sheet.mesh().vertices)
            .fold((f32::MAX, f32::MIN), |(low, high), v| {
                (low.min(v.pos.y), high.max(v.pos.y))
            })
    }

    #[test]
    fn its_highest_peak_is_as_high_as_was_asked() {
        for seed in 0..20 {
            let (_, high) = heights(&asked(seed), Footing::Air);
            assert!((high - 90.0).abs() < 0.01, "{high}");
        }
    }

    #[test]
    fn it_reaches_under_a_sea_and_hangs_in_the_air() {
        let (low, _) = heights(&asked(1), Footing::Sea);
        assert!((low + FOOT).abs() < 0.01, "{low}");
        let (low, _) = heights(&asked(1), Footing::Air);
        assert!((low + 30.0 * ROOT).abs() < 0.01, "{low}");
    }

    /// The triangles of each surface close round a volume, but for a spire's
    /// foot, which is close to level with the origin and so adds little.
    #[test]
    fn every_surface_faces_outwards() {
        for sheet in sheets(&asked(3), Footing::Air) {
            let mesh = sheet.mesh();
            let volume: f32 = mesh
                .indices
                .chunks_exact(3)
                .map(|t| {
                    let [a, b, c] = [0, 1, 2].map(|i| mesh.vertices[t[i] as usize].pos);
                    a.dot(&b.cross(&c)) / 6.0
                })
                .sum();
            assert!(volume > 100.0, "{volume}");
        }
    }

    #[test]
    fn another_seed_is_another_mountain() {
        let points = |seed| sheets(&asked(seed), Footing::Air)[1].mesh().vertices[5].pos;
        assert_eq!(points(1), points(1));
        assert_ne!(points(1), points(2));
    }
}
