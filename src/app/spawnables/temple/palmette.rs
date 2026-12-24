//! A palmette: the fan of petals on a small foot that ends a Greek roof's
//! tiles and crowns its corners.
//!
//! ```text
//!       ╲ │ ╱       petals: lying in the plate, standing out of both faces
//!     ╲  ╲│╱  ╱
//!      ───●───      heart
//!        ▐█▌        foot
//! ```
//!
//! One hull holds it: the outline round the petals' tips. The plate behind
//! them is that outline drawn in by no more than a collider may stray.

use std::f32::consts::{FRAC_1_SQRT_2, TAU};

use nalgebra::{Isometry3, UnitQuaternion, Vector2, Vector3};

use super::def::MARBLE_SLOT;
use super::entablature::RELIEF;
use super::paint::LAPIS;
use super::piece::bare;
use crate::app::spawnables::masonry::{Solid, Stone, BY_THE_METRE};
use crate::model::Detail;
use crate::rendering::colour::Colour;
use crate::shape::{ByDetail, Ellipsoid, Faceted, Ovoid, Shape};

/// Its petals, and how far round from upright the outermost lean, radians.
const PETALS: usize = 7;
const SPREAD: f32 = 1.5;
/// Shares of its height: half its width, how high its heart is and how big,
/// and half its thickness.
const HALF_WIDTH: f32 = 0.42;
const HEART: f32 = 0.27;
const HEART_R: f32 = 0.1;
const HALF_DEPTH: f32 = 0.06;
/// Half a petal's width, as a share of its length.
const PETAL_WIDTH: f32 = 0.21;
/// Segments round a petal, and sides to it from afar.
const ROUND: u32 = 10;
const ROUND_AFAR: usize = 8;

/// Its foot: half its width, and how far below the palmette's own zero its
/// corners toward -x and +x reach, m, where it is let into a slope.
#[derive(Clone, Copy)]
pub(super) struct Foot {
    pub half: f32,
    pub sunk: [f32; 2],
}

/// A palmette `height` tall on `foot`, facing along z both ways, stood `at`
/// in its piece's frame: petals of that colour on a lapis plate.
pub(super) fn palmette(height: f32, foot: Foot, petals: Colour, at: Isometry3<f32>) -> Stone {
    let heart = Vector2::new(0.0, HEART * height);
    let tips: Vec<_> = (0..PETALS).map(|petal| tip(petal) * height).collect();
    let depth = HALF_DEPTH * height;
    let stood = |solid: Solid| solid.turned(at.rotation).moved(at.translation.vector);
    // The outline through the tips, drawn in by `by` toward the heart.
    let plate = |by: f32| {
        let foot_corners = [
            Vector2::new(foot.half, -foot.sunk[1]),
            Vector2::new(-foot.half, -foot.sunk[0]),
        ];
        let rim = tips.iter().map(|tip| tip - (tip - heart).normalize() * by);
        let outline: Vec<_> = rim.chain(foot_corners).collect();
        stood(Solid::prism(&outline, by - depth, depth - by))
    };
    // At its rim it is drawn in two ways at once: toward the heart, and from
    // the face.
    let behind = (RELIEF * FRAC_1_SQRT_2).min(0.6 * depth);

    let stone = bare(&plate(0.0)).dressed(
        plate(behind).shape(BY_THE_METRE, LAPIS),
        Isometry3::identity(),
        MARBLE_SLOT,
    );
    let raised = |centre: Vector2<f32>, radii: Vector3<f32>, lean: f32| {
        let ellipsoid = Ellipsoid {
            centre: Vector3::new(centre.x, centre.y, 0.0),
            radii,
            turn: UnitQuaternion::from_axis_angle(&Vector3::z_axis(), lean),
        };
        petal(ellipsoid, depth - behind, petals)
    };
    let boss = HEART_R * height;
    let stone = stone.dressed(
        raised(heart, Vector3::new(boss, boss, depth), 0.0),
        at,
        MARBLE_SLOT,
    );
    tips.iter().fold(stone, |stone, tip| {
        let along = tip - heart;
        let half = 0.5 * along.norm();
        let radii = Vector3::new(2.0 * PETAL_WIDTH * half, half, depth);
        let lean = (-along.x).atan2(along.y);
        stone.dressed(raised(0.5 * (heart + tip), radii, lean), at, MARBLE_SLOT)
    })
}

/// A petal, or the heart: `ellipsoid`, turned about z, whose plate's faces are
/// `plate` out from its middle. Simplified, it would sink the centimetre into
/// the plate that hides it, and a gold palmette turn blue; so from afar it is
/// what stands out of the plate, as low pyramids.
fn petal(ellipsoid: Ellipsoid, plate: f32, colour: Colour) -> ByDetail {
    ByDetail::new(Detail::FINEST.coarser(), move |detail| {
        if detail == Detail::FINEST {
            Ovoid::new(ellipsoid, colour).segments(ROUND).mesh()
        } else {
            afar(&ellipsoid, plate).colour(colour).mesh()
        }
    })
}

/// The caps of `ellipsoid` that stand out of a plate whose faces are `plate`
/// from its middle, as pyramids over as much of the plate as they cover.
fn afar(ellipsoid: &Ellipsoid, plate: f32) -> Faceted {
    let radii = ellipsoid.radii;
    let step = TAU / ROUND_AFAR as f32;
    // A polygon of the area of the ellipse it stands for.
    let fuller = (step / step.sin()).sqrt();
    let share = fuller * (1.0 - (plate / radii.z).powi(2)).max(0.0).sqrt();
    let rim = |z: f32| {
        (0..ROUND_AFAR).map(move |i| {
            let (sin, cos) = (i as f32 * step).sin_cos();
            Vector3::new(share * radii.x * cos, share * radii.y * sin, z)
        })
    };
    let peaks = [plate, -plate].map(|z| Vector3::new(0.0, 0.0, radii.z.copysign(z)));
    let corners = rim(plate)
        .chain(rim(-plate))
        .chain(peaks)
        .map(|corner| ellipsoid.centre + ellipsoid.turn * corner)
        .collect();
    let n = ROUND_AFAR;
    let faces = (0..n)
        .map(|i| (i, (i + 1) % n))
        .flat_map(|(i, next)| {
            [
                vec![i, next, 2 * n],
                vec![n + next, n + i, 2 * n + 1],
                vec![n + i, n + next, next, i],
            ]
        })
        .collect();
    Faceted::new(corners, faces, BY_THE_METRE)
}

/// Where petal `petal` ends on a palmette one tall: on an ellipse, so that
/// the outline through them all is convex.
fn tip(petal: usize) -> Vector2<f32> {
    let round = (2.0 * petal as f32 / (PETALS - 1) as f32 - 1.0) * SPREAD;
    let rise = 1.0 - HEART;
    Vector2::new(HALF_WIDTH * round.sin(), HEART + rise * round.cos())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// From afar as much of a petal stands out of the plate as near to, and
    /// nothing of it has sunk behind it.
    #[test]
    fn a_petal_covers_as_much_of_its_plate_from_afar() {
        let radii = Vector3::new(0.08, 0.3, 0.05);
        let ellipsoid = Ellipsoid {
            centre: Vector3::zeros(),
            radii,
            turn: UnitQuaternion::identity(),
        };
        let plate = 0.036;
        let mesh = afar(&ellipsoid, plate).mesh();
        let mut covered = 0.0;
        for t in mesh.indices.chunks_exact(3) {
            let [a, b, c] = [0, 1, 2].map(|i| mesh.vertices[t[i] as usize].pos);
            let across = (b - a).cross(&(c - a));
            if a.z.min(b.z).min(c.z) > plate - 1e-5 {
                assert!(across.z > 0.0, "it faces out");
                covered += 0.5 * across.z;
            }
        }
        let cap = 0.5 * TAU * radii.x * radii.y * (1.0 - (plate / radii.z).powi(2));
        assert!((covered - cap).abs() < 0.01 * cap, "{covered} of {cap} m²");
    }
}
