//! The line its arm lies along, from the deep to the tip.
//!
//! ```text
//!   looming                          holding
//!        ╭──╮                          ╭────╮
//!        ╰╮ │  curled at the tip      ╱      ╲   over the water
//!           │  and swaying           │     ≡●≡  wound round its quarry
//!   ~~~~~~~~│~~~~~~~~~~~~~~      ~~~~│~~~~~≡●≡~~~
//!           │ root, in the deep      │ root
//! ```
//!
//! A strike passes from the one to the other, the tip ahead of the rest.

use std::f32::consts::{PI, TAU};

use nalgebra::{Point3, Vector3};

use super::rig::{girth_at, ARM_LENGTH};
use crate::utils::math::smoothstep;

/// Knots along the arm: close enough together to wind round a swimmer
/// without corners.
const KNOTS: usize = 128;

/// How far under the sea its root lies, m, with the arm risen, and how much
/// further with it sunk: all of it under then.
const ROOT_DEPTH: f32 = 8.0;
const SINKS: f32 = 10.0;

/// How far over its quarry it arches, m.
const ARCH: f32 = 5.0;

/// The share of the arm wound round its quarry, and how often it goes round.
const WOUND: f32 = 0.27;
const TURNS: f32 = 1.8;
/// Half the thickness of who it winds round, m, and how far over and under
/// their middle it does.
const WAIST: f32 = 0.18;
const WOUND_FROM: f32 = 0.28;
const WOUND_TO: f32 = -0.38;

/// How far its tip curls over, radians, and the share of the arm that does.
const CURL: f32 = 1.3 * PI;
const CURLED: f32 = 0.35;
/// How far its sway bends it, radians, and how often a second.
const SWAY: f32 = 0.28;
const SWAY_RATE: f32 = 0.35;

/// How far the tip is ahead of the root in a strike, as a share of it.
const TIP_LEADS: f32 = 0.5;

/// A point of the arm.
#[derive(Debug, Clone, Copy)]
pub struct Knot {
    pub at: Point3<f32>,
    /// The side its suckers are on, unit length; square to the arm.
    pub inward: Vector3<f32>,
}

/// Where the arm is to lie.
#[derive(Debug, Clone, Copy)]
pub struct Reach {
    /// Where it comes up, at the sea's level.
    pub mouth: Point3<f32>,
    /// Whom it is after, or the way to them.
    pub quarry: Point3<f32>,
    /// How far it has risen, 0 to 1.
    pub risen: f32,
    /// How far its strike has come, 0 to 1: at 1 it is wound round them.
    pub struck: f32,
    /// Seconds, for its sway.
    pub clock: f32,
}

/// The axes an arm bends in.
#[derive(Debug, Clone, Copy)]
struct Axes {
    /// Level, toward its quarry.
    ahead: Vector3<f32>,
    /// Level, square to that.
    side: Vector3<f32>,
}

impl Reach {
    /// The arm's knots, root to tip, evenly spaced along it.
    pub fn centreline(&self) -> Vec<Knot> {
        let to_quarry = self.quarry - self.mouth;
        let ahead = Vector3::new(to_quarry.x, 0.0, to_quarry.z)
            .try_normalize(1e-4)
            .unwrap_or_else(Vector3::x);
        let axes = Axes {
            ahead,
            side: ahead.cross(&Vector3::y()),
        };
        let looming = self.looming(axes);
        if self.struck <= 0.0 {
            return squared(looming);
        }
        let holding = self.holding(axes);
        let knots = looming.into_iter().zip(holding).enumerate();
        squared(
            knots
                .map(|(index, (from, to))| {
                    let lag = TIP_LEADS * (1.0 - along(index));
                    let share = smoothstep(lag, lag + 1.0 - TIP_LEADS, self.struck);
                    Knot {
                        at: from.at + (to.at - from.at) * share,
                        inward: from.inward.lerp(&to.inward, share),
                    }
                })
                .collect(),
        )
    }

    /// Where its root is.
    fn root(&self) -> Point3<f32> {
        self.mouth - Vector3::y() * (ROOT_DEPTH + SINKS * (1.0 - smoothstep(0.0, 1.0, self.risen)))
    }

    /// Up out of the water, its tip curled toward its quarry, swaying.
    fn looming(&self, axes: Axes) -> Vec<Knot> {
        let mut at = self.root();
        let step = ARM_LENGTH / (KNOTS - 1) as f32;
        (0..KNOTS)
            .map(|index| {
                let s = along(index);
                let wave = TAU * (SWAY_RATE * self.clock - s);
                let lean = SWAY * s * wave.sin() + CURL * smoothstep(1.0 - CURLED, 1.0, s).powi(2)
                    - 0.5 * SWAY * (PI * s).sin();
                let aside = SWAY * s * (0.7 * wave).cos();
                let knot = Knot {
                    at,
                    inward: axes.ahead * lean.cos() - Vector3::y() * lean.sin(),
                };
                let up = Vector3::y() * lean.cos() + axes.ahead * lean.sin();
                at += (up * aside.cos() + axes.side * aside.sin()) * step;
                knot
            })
            .collect()
    }

    /// Arched over the water and wound round its quarry.
    fn holding(&self, axes: Axes) -> Vec<Knot> {
        let wound = |share: f32| {
            let angle = share * TURNS * TAU;
            let out = axes.side * angle.cos() + axes.ahead * angle.sin();
            let clear = WAIST + girth_at(1.0 - WOUND * (1.0 - share));
            let up = WOUND_FROM + (WOUND_TO - WOUND_FROM) * share;
            Knot {
                at: self.quarry + out * clear + Vector3::y() * up,
                inward: -out,
            }
        };
        let root = self.root();
        let first = wound(0.0).at;
        let arch = Arch([
            root,
            Point3::new(root.x, self.quarry.y + ARCH, root.z),
            first - axes.ahead * 2.2 + Vector3::y() * 1.8,
            first,
        ]);
        let reaches = arch.evenly();
        (0..KNOTS)
            .map(|index| {
                let s = along(index);
                let share = (s - (1.0 - WOUND)) / WOUND;
                if share >= 0.0 {
                    return wound(share);
                }
                let (at, way) = reaches(s / (1.0 - WOUND));
                // The hollow of the arch, turning to face its quarry as it
                // comes to them.
                let hollow = axes.ahead * way.y - Vector3::y() * way.dot(&axes.ahead);
                let turned = smoothstep(0.75, 1.0, s / (1.0 - WOUND));
                Knot {
                    at,
                    inward: hollow.lerp(&-axes.side, turned),
                }
            })
            .collect()
    }
}

/// How far along the arm a knot is, 0 at the root to 1 at the tip.
fn along(index: usize) -> f32 {
    index as f32 / (KNOTS - 1) as f32
}

/// The way the arm runs at each knot, unit length.
pub fn tangents(knots: &[Knot]) -> Vec<Vector3<f32>> {
    (0..knots.len())
        .map(|index| {
            let after = knots[(index + 1).min(knots.len() - 1)].at;
            let before = knots[index.saturating_sub(1)].at;
            (after - before)
                .try_normalize(1e-6)
                .unwrap_or_else(Vector3::y)
        })
        .collect()
}

/// `knots` with each one's suckers square to the arm there.
fn squared(mut knots: Vec<Knot>) -> Vec<Knot> {
    let ways = tangents(&knots);
    let mut last = Vector3::x();
    for (knot, way) in knots.iter_mut().zip(ways) {
        let square = |v: Vector3<f32>| (v - way * v.dot(&way)).try_normalize(1e-3);
        // Where it faces along the arm it faces as the knot before does.
        knot.inward = square(knot.inward)
            .or_else(|| square(last))
            .unwrap_or_else(|| way.cross(&Vector3::new(0.3, 0.5, 0.8)).normalize());
        last = knot.inward;
    }
    knots
}

/// A cubic Bézier curve, by its four points.
struct Arch([Point3<f32>; 4]);

impl Arch {
    /// Pieces its length is measured in.
    const PIECES: usize = 64;

    fn at(&self, t: f32) -> Point3<f32> {
        let [a, b, c, d] = self.0.map(|point| point.coords);
        let u = 1.0 - t;
        Point3::from(
            a * (u * u * u) + b * (3.0 * u * u * t) + c * (3.0 * u * t * t) + d * (t * t * t),
        )
    }

    /// The point a share of its length along it, and the way it runs there.
    fn evenly(&self) -> impl Fn(f32) -> (Point3<f32>, Vector3<f32>) {
        let points: Vec<Point3<f32>> = (0..=Self::PIECES)
            .map(|piece| self.at(piece as f32 / Self::PIECES as f32))
            .collect();
        let mut walked = vec![0.0];
        for pair in points.windows(2) {
            walked.push(walked[walked.len() - 1] + (pair[1] - pair[0]).norm());
        }
        move |share| {
            let length = share.clamp(0.0, 1.0) * walked[Self::PIECES];
            let piece = walked[1..Self::PIECES].partition_point(|&end| end < length);
            let run = points[piece + 1] - points[piece];
            let into = (length - walked[piece]) / (walked[piece + 1] - walked[piece]).max(1e-6);
            (
                points[piece] + run * into,
                run.try_normalize(1e-6).unwrap_or_else(Vector3::y),
            )
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn reach(risen: f32, struck: f32, clock: f32) -> Reach {
        Reach {
            mouth: Point3::new(0.0, 0.0, 6.0),
            quarry: Point3::new(1.0, -0.3, 0.0),
            risen,
            struck,
            clock,
        }
    }

    #[test]
    fn sunk_it_is_all_under_and_risen_it_stands_over_the_water() {
        for tenth in 0..40 {
            let clock = 0.1 * tenth as f32;
            let top = |risen| {
                let knots = reach(risen, 0.0, clock).centreline();
                knots.iter().map(|knot| knot.at.y).fold(f32::MIN, f32::max)
            };
            assert!(top(0.0) < -1.0, "sunk, it reaches {} m", top(0.0));
            assert!(top(1.0) > 3.0, "risen, it reaches {} m", top(1.0));
        }
    }

    #[test]
    fn holding_it_goes_round_its_quarry_suckers_in() {
        let reach = reach(1.0, 1.0, 0.0);
        let knots = reach.centreline();
        let wound = &knots[(KNOTS as f32 * (1.0 - 0.8 * WOUND)) as usize..KNOTS - 1];
        for knot in wound {
            let out = knot.at - reach.quarry;
            let out = Vector3::new(out.x, 0.0, out.z);
            assert!((WAIST..0.6).contains(&out.norm()), "{} m off", out.norm());
            assert!(knot.inward.dot(&out.normalize()) < -0.9);
        }
    }

    /// No two knots lie far apart however far its strike has come, and its
    /// suckers stay square to it.
    #[test]
    fn it_stays_in_one_piece_through_its_strike() {
        for tenth in 0..=10 {
            let knots = reach(1.0, 0.1 * tenth as f32, 2.0).centreline();
            for pair in knots.windows(2) {
                let apart = (pair[1].at - pair[0].at).norm();
                assert!(apart < 3.0 * ARM_LENGTH / KNOTS as f32, "{apart} m apart");
            }
            for (knot, way) in knots.iter().zip(tangents(&knots)) {
                assert!(knot.inward.dot(&way).abs() < 1e-3);
            }
        }
    }
}
