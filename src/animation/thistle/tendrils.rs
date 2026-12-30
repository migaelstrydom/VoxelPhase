//! A tendril: a stem that lies along the underside and points astern, and
//! beads strung on from its end, each turned after the one before it.
//!
//! ```text
//!   root ●━━━━━━━ stem ━━━━━━━●○○○○○∘∘∘∘╮
//!        middle of the        rim      ∘∘╯  curls at its tip, and curls up
//!        underside                          whole when it hangs still
//! ```
//!
//! With something close astern it winds itself up under the belly, flat, and
//! streams out again once that is behind.
//!
//! When its thistle turns back the stem swings round under it like the hand
//! of a clock and the beads come after, so that it lashes.

use std::f32::consts::{FRAC_2_PI, FRAC_PI_2, PI, TAU};
use std::ops::Range;

use nalgebra::{UnitQuaternion, Vector3};

use super::rig::Feeler;
use crate::model::{Model, Transform};
use crate::utils::math::smoothstep;

/// The share of cruising speed under which a tendril points on the way it
/// last did.
const MOVING: f32 = 0.12;
/// How long the stem takes to come round, and each bead to follow the one
/// before, s; and the fastest the stem turns, rad/s.
const STEM_LAG: f32 = 0.4;
const BEAD_LAG: f32 = 0.05;
const FASTEST_TURN: f32 = 4.5;
/// How long it takes to slacken or be drawn out, s.
const SLACKENING: f32 = 0.6;

/// How far it curls up from its first bead to its last, radians, drawn out
/// at cruising speed and hanging still.
const CURL: Range<f32> = 1.1..1.2 * TAU;
/// How the curl gathers toward the tip: 1 is evenly.
const GATHERED: f32 = 2.2;
/// How far its beads droop from level hanging still, and are drawn down by
/// climbing at cruising speed, radians.
const DROOP: f32 = 0.45;
const CLIMBING: f32 = 0.5;

/// The wave that runs down it: how far it turns a bead, radians, how often a
/// second, and how much of a wave lies along it.
const WAVE: f32 = 0.26;
const WAVE_RATE: f32 = 0.7;
const WAVES: f32 = 1.2;

/// How far off something its beads are kept, middle to surface, m; the most it
/// winds itself up, radians; and how long it takes to unwind, s.
const SHY: f32 = 0.13;
const TIGHTEST: f32 = 1.6 * TAU;
const UNWINDING: f32 = 0.35;

/// A tendril: a stem and the beads strung on from its end.
#[derive(Debug, Clone)]
pub struct Tendril {
    /// The model's part its stem is, made along +Z from its root.
    pub stem: usize,
    /// The parts its beads are, each made about its middle with its string
    /// along +Z, from the stem's end out.
    pub beads: Range<usize>,
    /// Where its stem grows from, in the entity's frame, and how long it is,
    /// m.
    pub root: Vector3<f32>,
    pub stem_length: f32,
    /// From each bead's middle to the last one's, the first's to the end of
    /// the stem, m.
    pub steps: Vec<f32>,
    /// How far to one side of straight astern it points, radians.
    pub fanned: f32,
    /// Which way it points: its stem, then each bead, radians about the
    /// entity's up, from +Z toward +X.
    bearings: Vec<f32>,
    /// How slack it hangs, 0 drawn out to 1 still.
    slack: f32,
    /// How far it is wound up under the belly, from its first bead to its
    /// last, radians.
    wound: f32,
}

impl Tendril {
    /// A tendril hanging still, pointing astern of a thistle that faces +Z.
    pub fn new(
        stem: usize,
        beads: Range<usize>,
        root: Vector3<f32>,
        stem_length: f32,
        steps: Vec<f32>,
        fanned: f32,
    ) -> Self {
        let bearings = vec![PI + fanned; beads.len() + 1];
        Self {
            stem,
            beads,
            root,
            stem_length,
            steps,
            fanned,
            bearings,
            slack: 1.0,
            wound: 0.0,
        }
    }

    /// Where it feels for what is in its way: out along its stem, as far as it
    /// reaches drawn out.
    pub fn feeler(&self) -> Feeler {
        Feeler {
            from: self.root,
            way: level(self.bearings[0]),
            length: self.stem_length + self.strung() + SHY,
        }
    }

    /// How far it is from the end of its stem to its last bead along it, m.
    fn strung(&self) -> f32 {
        self.steps.iter().sum()
    }

    /// How far it must be wound up, from its first bead to its last, to reach
    /// no further out than `room`, radians.
    ///
    /// A string wound evenly through an angle reaches as far as an arc of it
    /// does: its sine over it, up to a quarter turn, and one over it past that.
    fn wound_within(&self, room: f32) -> f32 {
        let share = (room - SHY - self.stem_length) / self.strung();
        if share > FRAC_2_PI {
            (6.0 * (1.0 - share).max(0.0)).sqrt()
        } else {
            (1.0 / share.max(1e-3)).min(TIGHTEST)
        }
    }

    /// Carry it `dt` seconds on in a wind of `air`, in the entity's frame, a
    /// share of that at cruising speed, with `room` before its feeler meets
    /// something, m, if it does.
    pub(super) fn advance(&mut self, dt: f32, air: &Vector3<f32>, room: Option<f32>) {
        let speed = air.xz().norm();
        let settle = |over: f32| 1.0 - (-dt / over).exp();
        self.slack += (1.0 - speed.min(1.0) - self.slack) * settle(SLACKENING);
        if speed > MOVING {
            let astern = air.x.atan2(air.z) + self.fanned;
            let turn = (short_way(astern - self.bearings[0]) * settle(STEM_LAG))
                .clamp(-FASTEST_TURN * dt, FASTEST_TURN * dt);
            self.bearings[0] += turn;
        }
        for bead in 1..self.bearings.len() {
            let before = self.bearings[bead - 1];
            self.bearings[bead] += (before - self.bearings[bead]) * settle(BEAD_LAG);
        }
        let wound = room.map_or(0.0, |room| self.wound_within(room));
        self.wound = wound.max(self.wound * (1.0 - settle(UNWINDING)));
    }

    /// Which way round it winds itself up: outward of the others.
    fn winds(&self) -> f32 {
        1.0_f32.copysign(self.fanned)
    }

    /// Where its beads' middles are, in the entity's frame, and the way the
    /// string runs through each, after the stem's own; `climb` is how fast it
    /// climbs, a share of cruising speed, and `clock` seconds its life so far.
    fn string(&self, climb: f32, clock: f32) -> Vec<(Vector3<f32>, Vector3<f32>)> {
        let beads = self.beads.len() as f32;
        // Wound up it lies flat.
        let free = 1.0 - smoothstep(0.0, FRAC_PI_2, self.wound);
        let curl = CURL.start + (CURL.end - CURL.start) * self.slack;
        let stem = level(self.bearings[0]);
        let mut at = self.root + stem * self.stem_length;
        let mut string = vec![(self.root, stem)];
        for (nth, (bearing, step)) in self.bearings[1..].iter().zip(&self.steps).enumerate() {
            let out = (nth + 1) as f32 / beads;
            let wave = WAVE * out * (TAU * (WAVE_RATE * clock - WAVES * out) + self.fanned).sin();
            let pitch = curl * out.powf(GATHERED) - DROOP * self.slack - CLIMBING * climb.max(0.0);
            let (rise, run) = (free * pitch).sin_cos();
            let way = level(bearing + free * wave + self.winds() * self.wound * out) * run
                + Vector3::y() * rise;
            at += way * *step;
            string.push((at, way));
        }
        string
    }

    /// Write its parts' poses into `poses`, those of `model` in part order.
    pub(super) fn pose(&self, model: &Model, climb: f32, clock: f32, poses: &mut [Transform]) {
        let parts = std::iter::once(self.stem).chain(self.beads.clone());
        for (part, (at, way)) in parts.zip(self.string(climb, clock)) {
            // Pitched, then turned: a bead has a top, and keeps it up.
            let level = way.x.hypot(way.z);
            let turn = UnitQuaternion::from_euler_angles(0.0, way.x.atan2(way.z), 0.0)
                * UnitQuaternion::from_euler_angles(-way.y.atan2(level), 0.0, 0.0);
            // A pose is from where its part was made.
            let made = &model.parts()[part].local_transform;
            let back = made.rotation.inverse();
            poses[part].translation = back * (at - made.translation);
            poses[part].rotation = back * turn;
        }
    }
}

/// The level way that points along `bearing`.
fn level(bearing: f32) -> Vector3<f32> {
    let (sin, cos) = bearing.sin_cos();
    Vector3::new(sin, 0.0, cos)
}

/// `turn`, the short way round.
fn short_way(turn: f32) -> f32 {
    (turn + PI).rem_euclid(TAU) - PI
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 1.0 / 60.0;

    fn tendril() -> Tendril {
        Tendril::new(0, 1..11, Vector3::zeros(), 1.3, vec![0.08; 10], 0.0)
    }

    fn tip(tendril: &Tendril) -> Vector3<f32> {
        tendril.string(0.0, 0.0).last().unwrap().0
    }

    #[test]
    fn it_streams_astern_and_curls_up_as_it_hangs() {
        let mut tendril = tendril();
        for _ in 0..240 {
            tendril.advance(DT, &-Vector3::z(), None);
        }
        let drawn_out = tip(&tendril);
        assert!(drawn_out.z < -1.9, "{drawn_out:?}");
        for _ in 0..240 {
            tendril.advance(DT, &Vector3::zeros(), None);
        }
        let hanging = tip(&tendril);
        assert!(hanging.z > drawn_out.z + 0.2, "{hanging:?}");
    }

    #[test]
    fn turned_back_it_comes_round_with_its_tip_behind_its_stem() {
        let mut tendril = tendril();
        for _ in 0..240 {
            tendril.advance(DT, &-Vector3::z(), None);
        }
        for _ in 0..20 {
            tendril.advance(DT, &Vector3::new(0.1, 0.0, 1.0), None);
        }
        let turned = |bearing: f32| short_way(bearing - PI).abs();
        let (stem, last) = (tendril.bearings[0], *tendril.bearings.last().unwrap());
        assert!(turned(stem) > turned(last) + 0.3, "{stem} {last}");
        for _ in 0..240 {
            tendril.advance(DT, &Vector3::new(0.1, 0.0, 1.0), None);
        }
        assert!(tip(&tendril).z > 1.9, "{:?}", tip(&tendril));
    }

    /// However close what is astern of it, none of it reaches that, and it
    /// streams out again after.
    #[test]
    fn it_winds_itself_up_short_of_what_is_close_astern() {
        for room in [1.55, 1.7, 1.9, 2.1] {
            let mut tendril = tendril();
            tendril.advance(DT, &-Vector3::z(), Some(room));
            let string = tendril.string(0.0, 0.0);
            let furthest = string.iter().map(|(at, _)| -at.z).fold(0.0, f32::max);
            assert!(furthest < room - 0.05, "it reaches {furthest} of {room}");
            for _ in 0..240 {
                tendril.advance(DT, &-Vector3::z(), None);
            }
            assert!(tip(&tendril).z < -1.9, "{:?}", tip(&tendril));
        }
    }
}
