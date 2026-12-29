//! The petals: each a rigid part on a hinge, on two springs, one that raises
//! it and one that sweeps it round.
//!
//! ```text
//!        from above, flying up the page          from the side
//!
//!               ╲ raised ╱                          ╱ folded: something is
//!            ╲               ╱                     ╱  near          ╱ raised
//!           ─╮    floor      ╭─  swept back       ●───── open ·····●
//!             ╲             ╱                    hinge
//!               │ streaming │
//! ```

use std::f32::consts::TAU;

use nalgebra::{UnitQuaternion, Vector3};

use super::rig::{Blow, Felt};
use crate::model::Transform;
use crate::utils::math::smoothstep;
use crate::utils::noise::scatter;

/// At cruising speed: how far a petal ahead is blown up, how far one abeam is
/// swept back, and how far one astern is pressed down, radians.
const RAISED: f32 = 0.42;
const SWEPT: f32 = 0.95;
const STREAMING: f32 = 0.24;
/// How far climbing at cruising speed presses every petal down, radians;
/// sinking raises them as far.
const CLIMBING: f32 = 0.3;

/// The spring a petal is on: how often it would swing by itself, times a
/// second, how much that differs from petal to petal, as a share, and its
/// damping ratio. Loose enough that a knock sets it shivering.
const FREQUENCY: f32 = 5.0;
const UNLIKE: f32 = 0.18;
const DAMPING: f32 = 0.13;
/// The longest step the springs are carried on by, s.
const LONGEST_STEP: f32 = 1.0 / 120.0;

/// How fast a blow of 1 m/s sets a petal beside it turning, rad/s, the most
/// any blow does, and how far off its strength is halved, m.
const KICK: f32 = 2.6;
const HARDEST_KICK: f32 = 9.0;
const KICK_REACH: f32 = 1.2;

/// How a petal flutters in the wind of its flight: how far, at cruising speed,
/// radians, and how often a second.
const FLUTTER: f32 = 0.035;
const FLUTTER_RATE: f32 = 2.3;

/// How near a petal's middle a foot presses it flat, m: wholly, and not at
/// all; and how high over its hinge whoever treads on it may stand.
const TROD: (f32, f32) = (0.25, 0.5);
const TREADING: std::ops::Range<f32> = 0.0..1.8;

/// How near something a petal is held off it, m, and the furthest it folds to
/// be, from level, radians: a little past upright.
const SHY: f32 = 0.04;
const FURTHEST_FOLDED: f32 = 1.75;

/// A petal, as it is open: a part of the model hinged at its root.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Petal {
    /// The model's part it is, made in its hinge's frame: +Z out along it, +Y
    /// up.
    pub part: usize,
    /// Where it is hinged, in the entity's frame.
    pub hinge: Vector3<f32>,
    /// The way it points, radians about the entity's up, from +Z toward +X.
    pub bearing: f32,
    /// How far its tip is from its hinge, m.
    pub length: f32,
    /// How far its tip is over level from its hinge, radians.
    pub rise: f32,
}

/// An angle on a spring.
#[derive(Debug, Clone, Copy, Default)]
struct Sprung {
    angle: f32,
    rate: f32,
}

/// Where a petal is.
#[derive(Debug, Clone, Copy, Default)]
struct Flexed {
    /// Turned up from where it is open.
    lift: Sprung,
    /// Turned about the entity's up from where it is open.
    sweep: Sprung,
}

/// The petals round a thistle.
#[derive(Debug, Clone)]
pub struct PetalRow {
    petals: Vec<Petal>,
    flexed: Vec<Flexed>,
}

impl Petal {
    /// Its axes at rest: out along it, and across it the way its bearing
    /// grows.
    fn axes(&self) -> (Vector3<f32>, Vector3<f32>) {
        let (sin, cos) = self.bearing.sin_cos();
        (Vector3::new(sin, 0.0, cos), Vector3::new(cos, 0.0, -sin))
    }

    /// How far it is lifted and swept in a wind of `air`, in the entity's
    /// frame, as a share of the wind at cruising speed.
    fn blown(&self, air: &Vector3<f32>) -> (f32, f32) {
        let (out, across) = self.axes();
        let (along, abeam) = (air.dot(&out), air.dot(&across));
        let lift = RAISED * (-along).max(0.0) - STREAMING * along.max(0.0) + CLIMBING * air.y;
        (lift, SWEPT * abeam)
    }

    /// How flat a foot at `foot` presses it, 0 to 1.
    fn trod(&self, foot: &Vector3<f32>) -> f32 {
        let off = foot - self.hinge;
        if !TREADING.contains(&off.y) {
            return 0.0;
        }
        let (out, _) = self.axes();
        let from_middle = off - out * (0.5 * self.length);
        1.0 - smoothstep(TROD.0, TROD.1, from_middle.xz().norm())
    }

    /// How far it must at least be lifted to reach no further out than `gap`.
    fn folded_within(&self, gap: f32) -> f32 {
        let room = ((gap - SHY) / self.length).clamp(-1.0, 1.0);
        room.acos().min(FURTHEST_FOLDED) - self.rise
    }
}

impl Sprung {
    /// Carried `dt` seconds on toward `target`, on a spring of `omega` rad/s.
    fn step(&mut self, target: f32, omega: f32, dt: f32) {
        let pull = (target - self.angle) * omega * omega;
        self.rate += (pull - 2.0 * DAMPING * omega * self.rate) * dt;
        self.angle += self.rate * dt;
    }
}

impl PetalRow {
    /// `petals`, open.
    pub fn new(petals: Vec<Petal>) -> Self {
        let flexed = vec![Flexed::default(); petals.len()];
        Self { petals, flexed }
    }

    /// Where each petal feels for what is in its way, in the entity's frame:
    /// from where, and the way, as far as its length. At the height of its
    /// tip, so that it opens out over a lawn level with its floor.
    pub fn feelers(&self) -> impl Iterator<Item = (Vector3<f32>, Vector3<f32>, f32)> + '_ {
        self.petals.iter().zip(&self.flexed).map(|(petal, flexed)| {
            let tip = petal.hinge + Vector3::y() * (petal.length * petal.rise.sin());
            let (sin, cos) = (petal.bearing + flexed.sweep.angle).sin_cos();
            (tip, Vector3::new(sin, 0.0, cos), petal.length + SHY)
        })
    }

    /// Carry them `dt` seconds on, feeling `felt`, in a wind of `air` (a share
    /// of that at cruising speed), `clock` seconds into their life.
    pub(super) fn advance(&mut self, dt: f32, felt: &Felt, air: &Vector3<f32>, clock: f32) {
        let steps = (dt / LONGEST_STEP).ceil().max(1.0);
        for (nth, (petal, flexed)) in self.petals.iter().zip(&mut self.flexed).enumerate() {
            let own = scatter(nth as u32, 41);
            let omega = TAU * FREQUENCY * (1.0 + UNLIKE * own);
            let (lift, sweep) = petal.blown(air);
            let flutter = FLUTTER * air.norm() * (TAU * (FLUTTER_RATE * clock + own)).sin();
            let trod = felt.trodden_at.map_or(0.0, |foot| petal.trod(&foot));
            let lift = (lift + flutter) * (1.0 - trod) - petal.rise * trod;

            let kick: f32 = felt.blows.iter().map(|blow| kick(petal, blow)).sum();
            flexed.lift.rate += kick.min(HARDEST_KICK);
            for _ in 0..steps as usize {
                flexed.lift.step(lift, omega, dt / steps);
                flexed.sweep.step(sweep, omega, dt / steps);
            }

            let gap = felt.gaps.get(nth).copied().flatten();
            if let Some(least) = gap.map(|gap| petal.folded_within(gap)) {
                if flexed.lift.angle < least {
                    flexed.lift = Sprung {
                        angle: least,
                        rate: flexed.lift.rate.max(0.0),
                    };
                }
            }
        }
    }

    /// Write each petal's pose into `poses`, a model's in part order.
    pub(super) fn pose(&self, poses: &mut [Transform]) {
        for (petal, flexed) in self.petals.iter().zip(&self.flexed) {
            if let Some(posed) = poses.get_mut(petal.part) {
                let sweep = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), flexed.sweep.angle);
                let lift = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), -flexed.lift.angle);
                posed.rotation = sweep * lift;
            }
        }
    }
}

/// How fast `blow` sets `petal` turning, rad/s.
fn kick(petal: &Petal, blow: &Blow) -> f32 {
    let off = (blow.at - petal.hinge).norm();
    KICK * blow.speed / (1.0 + (off / KICK_REACH).powi(2))
}

#[cfg(test)]
mod tests {
    use std::f32::consts::FRAC_PI_2;

    use super::*;

    /// A petal each way, 0.5 m long, 1.4 m out: ahead, abeam, astern.
    fn row() -> PetalRow {
        let petal = |part: usize, bearing: f32| Petal {
            part,
            hinge: Vector3::new(bearing.sin(), 0.0, bearing.cos()) * 1.4,
            bearing,
            length: 0.5,
            rise: 0.4,
        };
        PetalRow::new(vec![
            petal(0, 0.0),
            petal(1, FRAC_PI_2),
            petal(2, 2.0 * FRAC_PI_2),
        ])
    }

    /// Where the tip of each is, held in `air` for `seconds` feeling `felt`.
    fn tips(row: &mut PetalRow, felt: &Felt, air: Vector3<f32>, seconds: f32) -> Vec<Vector3<f32>> {
        const DT: f32 = 1.0 / 60.0;
        for frame in 0..(seconds / DT) as usize {
            row.advance(DT, felt, &air, frame as f32 * DT);
        }
        let mut poses = vec![Transform::default(); row.petals.len()];
        row.pose(&mut poses);
        row.petals
            .iter()
            .zip(&poses)
            .map(|(petal, pose)| {
                let tip = Vector3::new(0.0, petal.rise.sin(), petal.rise.cos()) * petal.length;
                let placed = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), petal.bearing);
                petal.hinge + placed * (pose.rotation * tip)
            })
            .collect()
    }

    #[test]
    fn flying_the_one_ahead_rises_and_the_one_abeam_is_swept_back() {
        let open = tips(&mut row(), &Felt::default(), Vector3::zeros(), 3.0);
        // Flying along +Z, the air comes back along −Z.
        let flying = tips(&mut row(), &Felt::default(), -Vector3::z(), 3.0);
        assert!(flying[0].y > open[0].y + 0.1, "{flying:?}");
        assert!(flying[1].z < -0.2, "{flying:?}");
        assert!(flying[2].y < open[2].y - 0.05, "{flying:?}");
        assert!(flying[2].z < -1.8, "{flying:?}");
    }

    #[test]
    fn a_blow_sets_them_shivering_and_it_dies_away() {
        let mut row = row();
        let still = tips(&mut row, &Felt::default(), Vector3::zeros(), 0.1);
        let felt = Felt {
            blows: vec![Blow {
                at: Vector3::zeros(),
                speed: 4.0,
            }],
            ..Felt::default()
        };
        let furthest = |row: &mut PetalRow, frames: usize| {
            (0..frames)
                .map(|_| tips(row, &Felt::default(), Vector3::zeros(), 0.02)[0])
                .map(|tip| (tip - still[0]).norm())
                .fold(0.0, f32::max)
        };
        row.advance(1.0 / 60.0, &felt, &Vector3::zeros(), 0.0);
        let shaken = furthest(&mut row, 20);
        assert!(shaken > 0.03, "it moved {shaken} m");
        furthest(&mut row, 120);
        let settled = furthest(&mut row, 20);
        assert!(settled < 0.003, "it still moves {settled} m");
    }

    #[test]
    fn one_with_something_in_its_way_folds_to_clear_it() {
        for gap in [0.4, 0.2, 0.0] {
            let felt = Felt {
                gaps: vec![Some(gap), None, None],
                ..Felt::default()
            };
            let tips = tips(&mut row(), &felt, Vector3::zeros(), 2.0);
            assert!(tips[0].z < 1.4 + gap, "{tips:?} in a gap of {gap}");
            assert!(tips[1].x > 1.8, "{tips:?}");
        }
    }

    #[test]
    fn one_under_a_foot_lies_flat() {
        let felt = Felt {
            trodden_at: Some(Vector3::new(0.0, 1.0, 1.65)),
            ..Felt::default()
        };
        let tips = tips(&mut row(), &felt, Vector3::zeros(), 2.0);
        assert!(tips[0].y.abs() < 0.01, "{tips:?}");
        assert!(tips[2].y > 0.15, "{tips:?}");
    }
}
