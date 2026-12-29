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
//! other, and [`Joined`] rounds the corners where they meet.

use nalgebra::Vector4;
use rand::rngs::StdRng;
use rand::SeedableRng;
use rayon::prelude::*;

use super::body::{Body, Footing};
use super::brink::{Brink, WANDER};
use super::character::Character;
use super::config::DistantMountain;
use super::joined::{Joined, Settled};
use super::round::round_sheet;
use super::spire::Spire;
use crate::model::Mesh;
use crate::rendering::colour::Colour;
use crate::shape::{Shape, Sheet};

/// Quads round the body, and from its foot to its crown.
const BODY_GRID: (u32, u32) = (44, 16);
/// Quads round a spire, and from its foot to its tip.
const SPIRE_GRID: (u32, u32) = (26, 16);

/// How deep the longest root of a floating one goes, of its radius.
const ROOT: f32 = 1.35;

/// Their stone, linear: a deep blue, which the haze pales.
const STONE: Colour = Colour {
    r: 0.002,
    g: 0.085,
    b: 0.24,
    a: 1.0,
};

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
    let spires: Vec<Spire> = peaks.into_iter().chain(roots).collect();

    let mut sheets = vec![round_sheet(BODY_GRID, move |turn, up| {
        brink.bend(body.point(turn, up))
    })];
    sheets.extend(spires.iter().map(|&spire| {
        round_sheet(SPIRE_GRID, move |turn, up| {
            brink.bend(spire.point(turn, up))
        })
    }));
    let joined = Joined {
        body,
        spires,
        brink,
        radius: asked.radius,
    };
    sheets
        .par_iter()
        .map(|sheet| settled(sheet, &joined))
        .collect()
}

/// The mesh of `sheet`, a surface of the `joined` mountain, without its seams
/// and in [`STONE`].
fn settled(sheet: &Sheet, joined: &Joined) -> Mesh {
    let mut mesh = sheet.mesh();
    for vertex in &mut mesh.vertices {
        let Settled {
            point,
            normal,
            tone,
        } = joined.settle(vertex.pos, vertex.normal);
        vertex.pos = point;
        vertex.normal = normal;
        vertex.color = Vector4::new(STONE.r * tone, STONE.g * tone, STONE.b * tone, STONE.a);
    }
    mesh
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::distant_mountains::body::FOOT;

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
