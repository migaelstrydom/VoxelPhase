//! The form of a mountain: a body, and spires that rise out of it and hang
//! from it.
//!
//! ```text
//!           ╱|   __
//!      ╱|  ╱ |  ╱  ╲      peaks: spires, each round an axis of its own that
//!     ╱ | ╱  ╲ ╱ ╱╲ |     bends over to one side, broad that way and thin
//!    ╱  ╲╱    ╳  | ╲|     across (`spire`), as the mountain's `Character` has
//!    ╰╮     Body  ╭╯      them
//!      ╲ ╱╲    ╱╲╱  ← widest at the mountain's `at`
//!       ╲╱ ╲  ╱
//!           ╲╱            roots: spires turned down, if it floats (standing in
//!                         a sea it has none, and its body goes on down under
//!                         the water)
//! ```
//!
//! Each is one surface round an axis, cut into gullies by noise and meshed as
//! a [`Sheet`], so its triangles lie along its outline. They pass into each
//! other, and where they meet is a gully like the rest.

use std::f32::consts::FRAC_PI_2;

use nalgebra::{Vector3, Vector4};
use rand::rngs::StdRng;
use rand::SeedableRng;

use super::character::Character;
use super::config::DistantMountain;
use super::round::{gullied, heading, round_sheet};
use super::spire::Spire;
use crate::model::Mesh;
use crate::rendering::colour::Colour;
use crate::shape::{Shape, Sheet};
use crate::utils::noise::perlin_3d;

/// Quads round the body, and from its foot to its crown.
const BODY_GRID: (u32, u32) = (44, 16);
/// Quads round a spire, and from its foot to its tip.
const SPIRE_GRID: (u32, u32) = (26, 16);

/// How wide the body is, of the mountain's radius: its spires make up the
/// rest.
const GIRTH: f32 = 1.0;
/// How high the body's crown rises over its widest part, of the mountain's
/// height.
const CROWN: f32 = 0.25;
/// How far down a floating mountain's body goes, and the longest of its
/// roots, of its radius.
const KEEL: f32 = 0.6;
const ROOT: f32 = 1.35;
/// How the body rises and falls inland of its widest part: 0.5 is a dome's
/// round, 1 a cone's straight slope.
const SLOPE: f32 = 0.52;
/// How far up and down a floating mountain's brink wanders, of its radius,
/// and how many times it does so across one.
const WANDER: f32 = 0.35;
const WANDERS: f32 = 1.3;
/// How far under the sea a standing one's foot goes, m, and how much wider it
/// is there.
const FOOT: f32 = 12.0;
const FOOT_SPREAD: f32 = 0.2;

/// How deep gullies cut into the body, of its radius.
const BODY_GULLIES: f32 = 0.26;

/// Their stone, linear: a deep blue, which the haze pales.
const STONE: Colour = Colour {
    r: 0.002,
    g: 0.085,
    b: 0.24,
    a: 1.0,
};
/// How light the stone is on the body, and at a spire's foot and tip. The haze
/// leaves little else to tell what stands before what: a pale tip shows against
/// the dark foot behind it.
const BODY_TONE: f32 = 0.8;
const FOOT_TONE: f32 = 0.35;
const TIP_TONE: f32 = 1.9;

/// What a mountain stands on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Footing {
    /// Nothing: it floats, roots hanging from it.
    Air,
    /// The bed of a sea, out of sight.
    Sea,
}

/// The meshes of the mountain `asked` for, in a frame whose origin is its `at`.
pub fn meshes(asked: &DistantMountain, footing: Footing) -> Vec<Mesh> {
    let mut rng = StdRng::seed_from_u64(u64::from(asked.seed));
    let character = Character::drawn(&mut rng);
    let peaks = character.peaks(asked.peaks, asked.height, asked.radius, &mut rng);
    let (roots, wander): (Vec<Spire>, f32) = match footing {
        Footing::Air => {
            let roots = Character::roots(asked.radius * ROOT, asked.radius, &mut rng);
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
    let mut meshes = vec![painted(
        &round_sheet(BODY_GRID, move |turn, up| brink.bend(body.point(turn, up))),
        |_| BODY_TONE,
    )];
    meshes.extend(peaks.into_iter().chain(roots).map(|spire| {
        painted(
            &round_sheet(SPIRE_GRID, move |turn, up| {
                brink.bend(spire.point(turn, up))
            }),
            |up| FOOT_TONE + (TIP_TONE - FOOT_TONE) * spire.from_foot(up),
        )
    }));
    meshes
}

/// The mesh of `sheet` in [`STONE`], `tone(up)` times as light `up` of the way
/// from its lower end to its upper.
fn painted(sheet: &Sheet, tone: impl Fn(f32) -> f32) -> Mesh {
    let mut mesh = sheet.mesh();
    for vertex in &mut mesh.vertices {
        let tone = tone(vertex.tex_coords.y);
        vertex.color = Vector4::new(STONE.r * tone, STONE.g * tone, STONE.b * tone, STONE.a);
    }
    mesh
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
            radius: asked.radius * GIRTH,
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

#[cfg(test)]
mod tests {
    use super::*;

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
        meshes(asked, footing)
            .into_iter()
            .flat_map(|mesh| mesh.vertices)
            .fold((f32::MAX, f32::MIN), |(low, high), v| {
                (low.min(v.pos.y), high.max(v.pos.y))
            })
    }

    /// But for the breadth of a spire where it bends over.
    #[test]
    fn its_highest_peak_is_about_as_high_as_was_asked() {
        for seed in 0..40 {
            let (_, high) = heights(&asked(seed), Footing::Air);
            assert!((80.0..105.0).contains(&high), "seed {seed}: {high}");
        }
    }

    #[test]
    fn it_reaches_under_a_sea_and_hangs_in_the_air() {
        let (low, _) = heights(&asked(1), Footing::Sea);
        assert!((low + FOOT).abs() < 0.01, "{low}");
        let (low, _) = heights(&asked(1), Footing::Air);
        assert!((low + 30.0 * ROOT).abs() < 6.0, "{low}");
    }

    /// The triangles of each surface close round a volume.
    #[test]
    fn every_surface_faces_outwards() {
        for mesh in meshes(&asked(3), Footing::Air) {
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
        let points = |seed| meshes(&asked(seed), Footing::Air)[1].vertices[200].pos;
        assert_eq!(points(1), points(1));
        assert_ne!(points(1), points(2));
    }
}
