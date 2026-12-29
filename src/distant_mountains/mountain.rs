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
//! other, and [`Joined`] rounds the corners where they meet. On a few of them
//! an [`Oddity`] grows.

use rand::rngs::StdRng;
use rand::SeedableRng;
use rayon::prelude::*;

use super::body::{Body, Footing};
use super::brink::{Brink, WANDER};
use super::character::Character;
use super::config::DistantMountain;
use super::joined::{Joined, Settled};
use super::oddity::Oddity;
use super::round::round_sheet;
use super::spire::Spire;
use super::stone::stone;
use crate::model::Mesh;
use crate::shape::{Shape, Sheet};

/// Quads round the body, and from its foot to its crown.
const BODY_GRID: (u32, u32) = (44, 16);
/// Quads round a spire, and from its foot to its tip.
const SPIRE_GRID: (u32, u32) = (26, 16);

/// How deep the longest root of a floating one goes, of its radius.
const ROOT: f32 = 1.35;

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
    let oddity = Oddity::drawn(&mut rng).map(|oddity| oddity.mesh(&joined, &mut rng));
    sheets
        .par_iter()
        .map(|sheet| settled(sheet, &joined))
        .chain(oddity)
        .collect()
}

/// The mesh of `sheet`, a surface of the `joined` mountain, without its seams
/// and in its stone's colour.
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
        vertex.color = stone(tone);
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

    /// The heights of every vertex of `meshes`.
    fn heights(meshes: &[Mesh]) -> impl Iterator<Item = f32> + '_ {
        meshes
            .iter()
            .flat_map(|mesh| &mesh.vertices)
            .map(|v| v.pos.y)
    }

    /// But for the breadth of a spire where it bends over, and what grows on it.
    #[test]
    fn its_highest_peak_is_about_as_high_as_was_asked() {
        for seed in 0..40 {
            let asked = asked(seed);
            let body_and_peaks = 1 + asked.peaks as usize;
            let high = heights(&meshes(&asked, Footing::Air)[..body_and_peaks]).fold(0.0, f32::max);
            assert!((80.0..105.0).contains(&high), "seed {seed}: {high}");
        }
    }

    #[test]
    fn it_reaches_under_a_sea_and_hangs_in_the_air() {
        let low = |footing| heights(&meshes(&asked(1), footing)).fold(0.0, f32::min);
        let at_sea = low(Footing::Sea);
        assert!((at_sea + FOOT).abs() < 0.01, "{at_sea}");
        let floating = low(Footing::Air);
        assert!((floating + 30.0 * ROOT).abs() < 6.0, "{floating}");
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
