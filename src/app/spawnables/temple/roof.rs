//! The roof: two sloped panels leaning on each other at the ridge.

use nalgebra::Vector2;

use super::layout::{TempleLayout, ROOF_SLOPE};
use super::piece::Stone;
use super::solid::Solid;
use crate::rendering::colour::Colour;

/// Half the gap between the panels at the ridge, m: two that share a face
/// would start out in contact all along it. They are drawn closed.
const RIDGE_GAP: f32 = 0.002;

/// The panel on the `side` (1 or -1) of the ridge, with y 0 at the foot of
/// the gables and z along the ridge. It lies on the gables' slopes and
/// meets the other in an upright joint. It never cracks: it is far too thin
/// for its length to be cut as one hull.
pub(super) fn panel(lay: &TempleLayout, side: f32) -> Stone {
    let lean = (1.0 + ROOF_SLOPE * ROOF_SLOPE).sqrt();
    let eave = lay.eave_dist() + lay.roof_out;
    let under = |x: f32| lay.pediment_h - ROOF_SLOPE * x;
    let square = Vector2::new(ROOF_SLOPE, 1.0) / lean * lay.roof_t;
    let foot = Vector2::new(eave, under(eave));
    // Its solid, its upright face `from` the ridge.
    let half = lay.half_l + lay.beam_depth + lay.cornice_out + lay.roof_out;
    let solid = |from: f32| {
        let profile = [
            Vector2::new(from, under(from)),
            foot,
            foot + square,
            Vector2::new(from, under(from) + lay.roof_t * lean),
        ];
        Solid::prism(&profile.map(|p| Vector2::new(side * p.x, p.y)), -half, half)
    };
    Stone::new(&solid(RIDGE_GAP)).drawn(&solid(0.0), Colour::WHITE)
}
