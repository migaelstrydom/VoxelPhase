//! An oyster shell's form: a dish on its outline, thick at the bottom and
//! rippling at the lip, its outside laid in overlapping layers.
//!
//! ```text
//!     lip ╲                         ╱ lip      ▲ HEIGHT
//!          ╲___      inside     ___╱           │
//!          ╲___‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾___╱  FLOOR    │
//!              ‾‾‾‾‾ outside ‾‾‾‾‾             0
//! ```
//!
//! It is sculpted lying open, on its bottom's middle, its beak to −X.

use std::f32::consts::{PI, TAU};

use nalgebra::{Vector2, Vector3};

use super::outline;
use super::paint;
use crate::sculpture::{Part, Sculpture, Slot};
use crate::shape::Sheet;
use crate::utils::math::smoothstep;

/// Its slots: the chalky outside, and the pearl.
const CHALK: Slot = Slot(0);
const PEARL: Slot = Slot(1);

/// How high its lip stands over its bottom, before it ripples, m.
pub const HEIGHT: f32 = 0.5;
/// How high the floor inside is over its bottom, m: over the water it
/// floats in with someone aboard.
pub const FLOOR: f32 = 0.16;
/// How thick its lip is, m, and how far that is rounded out.
const LIP: f32 = 0.045;
const LIP_ROUND: f32 = 0.018;
/// How far its lip ripples up and down, m.
const RIPPLE: f32 = 0.045;
/// How much its hinge stands over the floor round it, m, and how wide.
const HINGE: f32 = 0.05;
const HINGE_RADIUS: f32 = 0.2;
/// How the inside and the outside steepen on the way out: the outside later,
/// so that it is flat enough underneath to stand and round enough to rock.
const INSIDE_RISE: f32 = 3.0;
const OUTSIDE_RISE: f32 = 2.5;
/// How many layers its outside is laid in, and how far a layer's free edge
/// stands off the one it lies on, m.
const LAYERS: f32 = 11.0;
const LAYER_STEP: f32 = 0.022;
/// How far a layer's edge wanders, in layers.
const LAYER_WANDER: f32 = 0.45;
/// How far from the middle it wanders all of that, m.
const WANDER_FROM: f32 = 0.8;
/// How wide a layer is where none of its step shows, and where all does, m.
const CROWDED: f32 = 0.07;
const ROOMY: f32 = 0.15;
/// The share of a layer over which its free edge falls to the next: wider
/// than the quads it is drawn in, or it breaks up into teeth.
pub const LAYER_FALL: f32 = 0.32;

/// Quads round it, and out to its lip, on each side.
const ROUND: u32 = 176;
const OUTSIDE_ROWS: u32 = 72;
const INSIDE_ROWS: u32 = 24;
const LIP_ROWS: u32 = 4;

/// How many layers have been laid between the beak and the point `p` of the
/// outside, whole ones and the share of the one it is in.
fn layers(p: Vector2<f32>) -> f32 {
    // Round the middle every way out is near every other, so none wanders.
    let wander = LAYER_WANDER * (p.norm() / WANDER_FROM).min(1.0).powi(2);
    let round = p.y.atan2(p.x);
    outline::growth(p) * LAYERS + wander * outline::ripple(round + 2.3)
}

/// Where in its layer the point `p` of the outside is: 0 where it comes out
/// from under the one before, 1 at its free edge.
pub fn along_layer(p: Vector2<f32>) -> f32 {
    layers(p).rem_euclid(1.0)
}

/// How much of the layers shows at `p`, 0 to 1: where they crowd, round the
/// beak and along the sides, they are worn smooth, as steps too narrow for
/// the quads they are drawn in would break up into teeth.
pub fn shown(p: Vector2<f32>) -> f32 {
    const STEP: f32 = 0.01;
    let slope = |way: Vector2<f32>| (layers(p + way) - layers(p - way)) / (2.0 * STEP);
    let width = 1.0
        / Vector2::new(slope(Vector2::x() * STEP), slope(Vector2::y() * STEP))
            .norm()
            .max(1e-3);
    smoothstep(CROWDED, ROOMY, width)
}

/// How far the lip's ripple lifts the point `share` of the way out.
fn rippled(round: f32, share: f32) -> f32 {
    RIPPLE * outline::ripple(round) * share.powi(5)
}

/// The inside's point, `round` it and `share` of the way out.
fn inside(round: f32, share: f32) -> Vector3<f32> {
    let p = outline::at(round) * share;
    let hinge = HINGE * outline::at_beak(p, HINGE_RADIUS) * (1.0 - share.powi(8));
    let y = FLOOR + (HEIGHT - FLOOR) * share.powf(INSIDE_RISE) + rippled(round, share) + hinge;
    Vector3::new(p.x, y, p.y)
}

/// The outside's point, `round` it and `share` of the way out.
fn outside(round: f32, share: f32) -> Vector3<f32> {
    let p = outline::at(round) * share;
    let step = LAYER_STEP * shown(p);
    // None at the lip, which is the last layer's own edge.
    let eased = 1.0 - share.powi(24);
    let along = along_layer(p);
    let stands = (along / (1.0 - LAYER_FALL)).min((1.0 - along) / LAYER_FALL);
    let sunk = step * (1.0 - stands) * eased;
    let y = (HEIGHT - LIP) * share.powf(OUTSIDE_RISE) + rippled(round, share) + sunk;
    Vector3::new(p.x, y, p.y)
}

/// The lip's point, `over` it from the outside (0) to the inside (1).
fn lip(round: f32, over: f32) -> Vector3<f32> {
    let (from, to) = (outside(round, 1.0), inside(round, 1.0));
    let out = Vector3::new(from.x, 0.0, from.z).normalize();
    from.lerp(&to, 0.5 * (1.0 - (PI * over).cos())) + out * LIP_ROUND * (PI * over).sin()
}

/// The angle round it at `at` on a sheet, the same at both the edges that
/// meet.
fn round_at(at: Vector2<f32>) -> f32 {
    at.x.fract() * TAU
}

/// `surface` as a sheet's: with the normal that faces along `facing`'s side.
fn faced(
    surface: fn(f32, f32) -> Vector3<f32>,
    facing: fn(Vector3<f32>) -> Vector3<f32>,
) -> impl Fn(Vector2<f32>) -> (Vector3<f32>, Vector3<f32>) + Send + Sync {
    move |at| {
        const STEP: f32 = 0.004;
        let round = round_at(at);
        let point = surface(round, at.y);
        let toward = facing(point);
        let (near, far) = ((at.y - STEP).max(0.0), (at.y + STEP).min(1.0));
        let across = surface(round + STEP, at.y) - surface(round - STEP, at.y);
        let along = surface(round, far) - surface(round, near);
        let normal = across
            .cross(&along)
            .try_normalize(1e-9)
            .map_or(toward, |n| if n.dot(&toward) < 0.0 { -n } else { n });
        (point, normal)
    }
}

/// The whole shell.
pub fn sculpture() -> Sculpture {
    let laid = |sheet: Sheet, surface: fn(f32, f32) -> Vector3<f32>| {
        sheet.uv_by(move |at| paint::laid(surface(round_at(at), at.y)))
    };
    let below = Sheet::new(ROUND, OUTSIDE_ROWS, faced(outside, |_| -Vector3::y()));
    let above = Sheet::new(ROUND, INSIDE_ROWS, faced(inside, |_| Vector3::y()));
    let edge = Sheet::new(ROUND, LIP_ROWS, faced(lip, |p| Vector3::new(p.x, 0.0, p.z)));
    Sculpture::new().part(
        Part::new()
            .shape(laid(below, outside), CHALK)
            .shape(laid(edge, lip), CHALK)
            .shape(laid(above, inside), PEARL),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn its_wall_has_some_body_everywhere() {
        for i in 0..120 {
            let round = i as f32 / 120.0 * TAU;
            for j in 0..=40 {
                let share = j as f32 / 40.0;
                let thick = inside(round, share).y - outside(round, share).y;
                assert!(thick > 0.035, "{thick:.3} m thick {share} of the way out");
            }
        }
    }
}
