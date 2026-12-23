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

use std::f32::consts::FRAC_1_SQRT_2;

use nalgebra::{Isometry3, UnitQuaternion, Vector2, Vector3};

use super::def::MARBLE_SLOT;
use super::entablature::RELIEF;
use super::paint::LAPIS;
use super::piece::{Stone, BY_THE_METRE};
use super::solid::Solid;
use crate::rendering::colour::Colour;
use crate::shape::{Ellipsoid, Ovoid};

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
/// Segments round a petal.
const ROUND: u32 = 10;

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

    let stone = Stone::new(&plate(0.0)).dressed(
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
        Ovoid::new(ellipsoid, petals).segments(ROUND)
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

/// Where petal `petal` ends on a palmette one tall: on an ellipse, so that
/// the outline through them all is convex.
fn tip(petal: usize) -> Vector2<f32> {
    let round = (2.0 * petal as f32 / (PETALS - 1) as f32 - 1.0) * SPREAD;
    let rise = 1.0 - HEART;
    Vector2::new(HALF_WIDTH * round.sin(), HEART + rise * round.cos())
}
