//! An oyster shell's dish cut into tiles flat enough to be a hull each: a
//! middle, and two rings of sectors round it.
//!
//! Seen from above, each cut stands upright: between two sectors through the
//! middle, and across a sector from one of its sides to the other.

use std::f32::consts::TAU;

use nalgebra::{Vector2, Vector3};

use super::outline;
use crate::collision::hull_split::Plane;
use crate::collision::Triangle;
use crate::fit::cut_triangles;

/// Sectors to a ring: few enough to be cheap, enough that a hull hardly
/// bridges the curve of the dish's side.
const SECTORS: usize = 16;
/// Where the rings are cut, as shares of the way out.
const CUTS: [f32; 2] = [0.42, 0.74];

/// The upright plane through `from` and `to`, seen from above, facing the
/// side on the left going from one to the other.
fn upright(from: Vector2<f32>, to: Vector2<f32>) -> Plane {
    let along = to - from;
    Plane::through(
        Vector3::new(from.x, 0.0, from.y),
        Vector3::new(-along.y, 0.0, along.x).normalize(),
    )
}

/// The look's `triangles` as the tiles'.
pub fn cut(triangles: &[Triangle]) -> Vec<Vec<Triangle>> {
    let corner = |i: usize| outline::at((i % SECTORS) as f32 / SECTORS as f32 * TAU);
    let mut middle = Vec::new();
    let mut rings = Vec::new();
    for i in 0..SECTORS {
        let (here, next) = (corner(i), corner(i + 1));
        let centre = Vector2::zeros();
        let (sector, _) = cut_triangles(triangles, &upright(centre, here));
        let (_, mut sector) = cut_triangles(&sector, &upright(centre, next));
        for share in CUTS.into_iter().rev() {
            let (within, beyond) = cut_triangles(&sector, &upright(here * share, next * share));
            rings.push(beyond);
            sector = within;
        }
        middle.extend(sector);
    }
    rings.push(middle);
    rings
}
