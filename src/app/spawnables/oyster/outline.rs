//! An oyster shell's outline seen from above, and how it grew.
//!
//! ```text
//!        −X  beak ◁───────────── broad lip  +X
//!   round: 0 at the broad lip, π at the beak, as an angle
//!   growth: 0 at the beak, 1 on the outline, whichever way is taken
//! ```

use std::f32::consts::{PI, TAU};
use std::sync::LazyLock;

use nalgebra::Vector2;

/// Half its length, along X, and half its width at its broadest, m.
const HALF_LENGTH: f32 = 1.3;
const HALF_WIDTH: f32 = 1.0;
/// How much narrower than its middle its beak's end is, as a share.
const TAPER: f32 = 0.3;
/// How far its middle is bent aside, m: no oyster is straight.
const BEND: f32 = 0.12;
/// How far its lip wanders in and out, as a share of the way out.
const RAGGED: f32 = 0.035;
/// Where it grew from.
const BEAK: Vector2<f32> = Vector2::new(-1.08, 0.03);
/// How many ways out from the beak the outline is looked up along.
const BEARINGS: usize = 1024;

/// How far the outline is from the beak, m, by bearing.
static FROM_BEAK: LazyLock<Vec<f32>> = LazyLock::new(|| {
    (0..BEARINGS)
        .map(|i| {
            let bearing = i as f32 / BEARINGS as f32 * TAU;
            let toward = Vector2::new(bearing.cos(), bearing.sin());
            let (mut inside, mut outside) = (0.0, 3.0 * HALF_LENGTH);
            for _ in 0..24 {
                let middle = 0.5 * (inside + outside);
                if share_out(BEAK + toward * middle) < 1.0 {
                    inside = middle;
                } else {
                    outside = middle;
                }
            }
            inside
        })
        .collect()
});

/// How the lip ripples `round` it, about −1 to 1, stilled at the beak.
pub fn ripple(round: f32) -> f32 {
    let waves = 0.5 * (7.0 * round + 0.4).sin()
        + 0.32 * (12.0 * round + 2.1).sin()
        + 0.18 * (19.0 * round + 4.0).sin();
    waves * (0.65 + 0.35 * round.cos())
}

/// The outline's point `round` it.
pub fn at(round: f32) -> Vector2<f32> {
    let (sin, cos) = round.sin_cos();
    let width = HALF_WIDTH * (1.0 - TAPER * 0.5 * (1.0 - cos));
    let bent = BEND * (cos * cos - 0.5);
    Vector2::new(
        HALF_LENGTH * cos,
        width * sin + bent * (0.3 + 0.7 * sin.abs()),
    ) * (1.0 + RAGGED * ripple(round + 0.9))
}

/// How far out `p` is, as a share of the way from the middle to the outline.
pub fn share_out(p: Vector2<f32>) -> f32 {
    let distance = p.norm();
    if distance < 1e-5 {
        return 0.0;
    }
    // The angle round that points the way `p` lies: near its own bearing,
    // closed in on by the bearing it gives.
    let bearing = p.y.atan2(p.x);
    let mut round = bearing;
    for _ in 0..12 {
        let reached = at(round);
        let off = (bearing - reached.y.atan2(reached.x) + PI).rem_euclid(TAU) - PI;
        round += 0.8 * off;
    }
    distance / at(round).norm()
}

/// How far from the beak `p` had grown: 0 there, 1 on the outline.
pub fn growth(p: Vector2<f32>) -> f32 {
    let (reach, out) = (reach(p), (p - BEAK).norm());
    out / reach
}

/// How far it is from the beak to the outline, m, on the way through `p`.
fn reach(p: Vector2<f32>) -> f32 {
    let out = p - BEAK;
    let along = (out.y.atan2(out.x) / TAU).rem_euclid(1.0) * BEARINGS as f32;
    let (low, share) = (along.floor(), along.fract());
    let near = FROM_BEAK[low as usize % BEARINGS];
    let far = FROM_BEAK[(low as usize + 1) % BEARINGS];
    near + (far - near) * share
}

/// How near the beak `p` is: 1 at it, falling to nothing over `radius`, m.
pub fn at_beak(p: Vector2<f32>, radius: f32) -> f32 {
    (-(p - BEAK).norm_squared() / (radius * radius)).exp()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_share_of_the_way_out_is_found_again() {
        for i in 0..48 {
            let round = i as f32 / 48.0 * TAU;
            for share in [0.2, 0.7, 1.0] {
                let found = share_out(at(round) * share);
                assert!((found - share).abs() < 0.01, "{found} for {share}");
            }
        }
    }

    #[test]
    fn it_has_grown_out_from_its_beak_to_its_lip() {
        for i in 0..48 {
            let lip = at(i as f32 / 48.0 * TAU);
            assert!((growth(lip) - 1.0).abs() < 0.02);
        }
        assert!(growth(BEAK) < 0.01);
    }
}
