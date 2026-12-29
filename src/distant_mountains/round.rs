//! What a mountain's surfaces share: each goes round an axis, and is cut into
//! gullies.

use std::f32::consts::TAU;

use nalgebra::{Vector2, Vector3};

use crate::shape::Sheet;
use crate::utils::noise::perlin_3d;

/// The level direction `turn` of the way round.
pub fn heading(turn: f32) -> Vector3<f32> {
    let (sin, cos) = (turn * TAU).sin_cos();
    Vector3::new(cos, 0.0, sin)
}

/// What gullies leave of a radius of 1 towards `around`, `up` radii up: ribs
/// standing at about 1, and gullies `depth` deep between them that run down
/// more than round.
pub fn gullied(around: Vector3<f32>, up: f32, depth: f32, seed: u32) -> f32 {
    let rib = |across: f32, along: f32, seed: u32| {
        let at = around * across;
        1.0 - perlin_3d(at.x, up * along, at.z, seed).abs() * 2.0
    };
    let ribs = 0.75 * rib(1.1, 0.4, seed) + 0.25 * rib(2.3, 0.9, seed.wrapping_add(1));
    1.0 - depth * (1.0 - ribs)
}

/// A surface round an axis, `point(turn, up)`, as a sheet that closes on
/// itself. Its slope is read over half a quad either way: read any closer, it
/// would be that of folds the quads are too large to show.
pub fn round_sheet(
    (columns, rows): (u32, u32),
    point: impl Fn(f32, f32) -> Vector3<f32> + Send + Sync + 'static,
) -> Sheet {
    let (turn_step, up_step) = (0.5 / columns as f32, 0.5 / rows as f32);
    Sheet::new(columns, rows, move |at: Vector2<f32>| {
        let (turn, up) = (at.x, at.y);
        // Read a step in from an end drawn in to a point, where there is no
        // way round.
        let inside = up.clamp(up_step, 1.0 - up_step);
        let round = point(turn + turn_step, inside) - point(turn - turn_step, inside);
        let rise = point(turn, inside + up_step) - point(turn, inside - up_step);
        let normal = rise.cross(&round).normalize();
        (point(turn, up), normal)
    })
}
