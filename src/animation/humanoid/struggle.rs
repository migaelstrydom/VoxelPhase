//! Struggling against something that has hold of the figure and hauls it
//! along.
//!
//! Laid over whatever the body does on its feet or in the water: the torso
//! is dragged forward by where it is held, the hips and the head hang back
//! from the pull, the hands push at what holds it, and each tug throws the
//! torso back. It comes on as the hold does and eases off when it ends.

use std::f32::consts::TAU;

use nalgebra::{Point3, Vector2, Vector3};

use crate::animation::pose::{HandsPose, PoseFragment};
use crate::character::Dragged;

/// How fast it comes on and eases off, 1/s.
const RATE: f32 = 12.0;

/// The least of it still drawn, as a share.
const LEAST: f32 = 0.01;

/// How far the torso is dragged forward, and how far a tug throws it back
/// from there, radians.
const DRAGGED: f32 = 0.3;
const TUG: f32 = 0.7;

/// How fast a tug's throw dies away, 1/s.
const TUG_DECAY: f32 = 7.0;

/// How far the head hangs back on the torso, radians.
const HEAD: f32 = 0.35;

/// How far the hips sink and hang back to brace the legs, m.
const SINK: f32 = 0.06;
const HANG_BACK: f32 = 0.08;

/// Where each hand pushes: this far to its own side of where the figure is
/// held and this far over it, m, and how far and how often it wrenches at it.
const HANDS_APART: f32 = 0.11;
const HANDS_OVER: f32 = 0.04;
const WRENCH: f32 = 0.035;
const WRENCH_RATE: f32 = 2.6;

/// A struggle under way, or easing off.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Struggle {
    /// Where the figure is held.
    by: Point3<f32>,
    /// Seconds since its last tug.
    since_tug: f32,
    /// Seconds it has gone on.
    clock: f32,
    /// How far it has come on, from 0 to 1.
    strength: f32,
}

impl Struggle {
    /// The struggle `dt` after `before`, held as `dragged` says: `None` once
    /// nothing holds the figure and it has eased off.
    pub fn advanced(before: Option<Self>, dragged: Option<&Dragged>, dt: f32) -> Option<Self> {
        let blend = 1.0 - (-RATE * dt).exp();
        let strength = before.map_or(0.0, |struggle| struggle.strength);
        let clock = before.map_or(0.0, |struggle| struggle.clock) + dt;
        match dragged {
            Some(dragged) => Some(Self {
                by: dragged.by,
                since_tug: dragged.since_tug,
                clock,
                strength: strength + (1.0 - strength) * blend,
            }),
            None => before
                .map(|struggle| Self {
                    since_tug: struggle.since_tug + dt,
                    clock,
                    strength: strength * (1.0 - blend),
                    ..struggle
                })
                .filter(|struggle| struggle.strength > LEAST),
        }
    }

    /// `fragment` of a figure facing `facing` (level, unit length), with
    /// this laid over it.
    pub fn applied_to(&self, fragment: PoseFragment, facing: Vector3<f32>) -> PoseFragment {
        let pitch = DRAGGED - TUG * (-TUG_DECAY * self.since_tug).exp();
        let right = facing.cross(&Vector3::y());
        let push = |hand: Point3<f32>, side: Vector3<f32>, turn: f32| {
            let wrench = (TAU * (WRENCH_RATE * self.clock + turn)).sin() * WRENCH;
            let at = self.by + side * HANDS_APART + Vector3::y() * (HANDS_OVER + wrench);
            hand + (at - hand) * self.strength
        };
        PoseFragment {
            hands: fragment.hands.map(|hands| HandsPose {
                left: push(hands.left, -right, 0.0),
                right: push(hands.right, right, 0.5),
            }),
            pelvis_offset: Some(
                fragment.pelvis_offset.unwrap_or_else(Vector3::zeros)
                    - (Vector3::y() * SINK + facing * HANG_BACK) * self.strength,
            ),
            head_tilt: Some(
                fragment.head_tilt.unwrap_or_else(Vector2::zeros)
                    - Vector2::x() * (HEAD * self.strength),
            ),
            torso_pitch: Some(fragment.torso_pitch.unwrap_or(0.0) + pitch * self.strength),
            ..fragment
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 1.0 / 60.0;

    fn held(since_tug: f32) -> Dragged {
        Dragged {
            by: Point3::new(0.0, 0.7, 0.2),
            since_tug,
        }
    }

    fn standing() -> PoseFragment {
        PoseFragment {
            hands: Some(HandsPose {
                left: Point3::new(-0.2, 0.3, 0.0),
                right: Point3::new(0.2, 0.3, 0.0),
            }),
            ..PoseFragment::default()
        }
    }

    /// Held for a while, it is bent towards what holds it with its hands on
    /// it, and thrown back at a tug.
    #[test]
    fn it_has_its_hands_on_what_holds_it_and_is_thrown_back_at_a_tug() {
        let struggle = |since_tug: f32| {
            (0..60)
                .fold(None, |before, _| {
                    Struggle::advanced(before, Some(&held(since_tug)), DT)
                })
                .unwrap()
                .applied_to(standing(), Vector3::z())
        };
        let (calm, tugging) = (struggle(5.0), struggle(0.0));
        let hands = calm.hands.unwrap();
        for hand in [hands.left, hands.right] {
            assert!((hand - held(0.0).by).norm() < 0.2, "{hand}");
        }
        assert!(calm.torso_pitch.unwrap() > 0.2);
        assert!(tugging.torso_pitch.unwrap() < -0.2);
    }

    /// Let go, it eases off and is over.
    #[test]
    fn it_ends_when_the_figure_is_let_go() {
        let mut struggle = Struggle::advanced(None, Some(&held(0.0)), 0.5);
        assert!(struggle.is_some());
        for _ in 0..60 {
            struggle = Struggle::advanced(struggle, None, DT);
        }
        assert_eq!(struggle, None);
    }
}
