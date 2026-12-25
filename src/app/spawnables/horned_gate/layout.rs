//! Where a horn's joints lie: on the line its weight takes to the ground.
//!
//! ```text
//!        crown          half its weight, and the horns' thrust on each other
//!       ╱─ joint 0
//!      ╱               each drum adds its weight, so the line steepens
//!     ╱── joint 1      downward; every joint lies square across it
//!    │
//!    ┴─── joint n      the plinth's top
//! ```
//!
//! An arch whose stones follow that line stands with no bond or friction to
//! help it. The thrust is the one that lands the horn on its plinth.

use nalgebra::Vector2;

/// Drums to a horn.
pub(super) const DRUMS: usize = 5;

/// The plinth's top, and how far out from the middle it stands, m.
pub(super) const PLINTH_TOP: f32 = 2.5;
pub(super) const PLINTH_OUT: f32 = 4.9;
/// Its radius on the ground, m.
pub(super) const PLINTH_RADIUS: f32 = 1.7;
/// The middle of the crown's joint with a horn, m.
const HEAD: Vector2<f32> = Vector2::new(0.8, 11.6);
/// A horn's radius at its head and at its foot, m.
const HEAD_RADIUS: f32 = 0.6;
const FOOT_RADIUS: f32 = 1.1;

/// What the crown's stones take up, m³.
pub(super) const CROWN: f32 = 7.3;

/// Rounds of working out the drums' weights from the line and the line from
/// the weights: a drum's weight hardly depends on its lean.
const ROUNDS: usize = 6;

/// A joint across a horn.
#[derive(Clone, Copy, Debug)]
pub(super) struct Joint {
    /// Its middle, in x and y.
    pub at: Vector2<f32>,
    /// The way the weight crosses it, downward: its normal.
    pub down: Vector2<f32>,
    /// The horn's radius there.
    pub radius: f32,
}

/// The joints of the horn on the +x side, from the crown down.
pub(super) struct GateLayout {
    pub joints: [Joint; DRUMS + 1],
}

impl GateLayout {
    pub fn new() -> Self {
        let rise = (HEAD.y - PLINTH_TOP) / DRUMS as f32;
        let radius =
            |joint: usize| HEAD_RADIUS + (FOOT_RADIUS - HEAD_RADIUS) * joint as f32 / DRUMS as f32;
        let mut outs = [0.0; DRUMS + 1];
        let mut loads = [0.0; DRUMS + 1];
        let mut thrust = 0.0;
        for _ in 0..ROUNDS {
            loads[0] = 0.5 * CROWN;
            for drum in 0..DRUMS {
                let length = rise.hypot(outs[drum + 1] - outs[drum]);
                loads[drum + 1] = loads[drum] + frustum(radius(drum), radius(drum + 1), length);
            }
            // A drum's weight joins the line half way down it.
            let lean = |drum: usize| 0.5 * rise * (1.0 / loads[drum] + 1.0 / loads[drum + 1]);
            thrust = (PLINTH_OUT - HEAD.x) / (0..DRUMS).map(lean).sum::<f32>();
            outs[0] = HEAD.x;
            for drum in 0..DRUMS {
                outs[drum + 1] = outs[drum] + thrust * lean(drum);
            }
        }
        let mut joints = std::array::from_fn(|joint| Joint {
            at: Vector2::new(outs[joint], HEAD.y - rise * joint as f32),
            down: Vector2::new(thrust, -loads[joint]).normalize(),
            radius: radius(joint),
        });
        // The plinth's top is level, and grips well past what leans on it.
        joints[DRUMS].down = -Vector2::y();
        Self { joints }
    }
}

/// The volume of a drum tapering between two octagons of these radii.
fn frustum(a: f32, b: f32, length: f32) -> f32 {
    let octagon = 2.0 * std::f32::consts::SQRT_2;
    octagon * length * (a * a + a * b + b * b) / 3.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_horn_lands_on_its_plinth_and_steepens_downward() {
        let joints = GateLayout::new().joints;
        assert!((joints[DRUMS].at - Vector2::new(PLINTH_OUT, PLINTH_TOP)).norm() < 1e-3);
        for pair in joints.windows(2) {
            assert!(pair[1].down.y < pair[0].down.y);
        }
    }
}
