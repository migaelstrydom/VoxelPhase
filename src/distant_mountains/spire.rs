//! A spire: one surface round an axis that bends over to one side.
//!
//! ```text
//!   upright      hunched       curled
//!      │            ╭─          ╭─╮
//!      │           ╱           │  ╵     its axis: a straight `stem`, then an
//!      │          │            │        arc that turns over by `bend`
//!
//!   broad the way it bends, and `thin` across it: a blade
//! ```

use std::f32::consts::{FRAC_PI_2, TAU};

use nalgebra::Vector3;

use super::round::gullied;

/// How deep gullies cut into a spire, of its radius there.
const GULLIES: f32 = 0.3;

/// How its rows crowd up to its tip, so that a blunt one is round: 1 spaces
/// them evenly.
const CROWDING: f32 = 1.7;

/// The way a spire is cut.
#[derive(Clone, Copy, Debug)]
pub struct Cut {
    /// How thick it is across the way it bends, of its breadth that way: 1 is
    /// round.
    pub thin: f32,
    /// How much of its axis is straight, from the foot, 0 to 1.
    pub stem: f32,
    /// How far the rest of its axis turns over from upright by the tip, radians.
    pub bend: f32,
    /// How it narrows to its tip: 0.5 is a blunt, round end, 1 a point.
    pub taper: f32,
    /// How much its foot spreads, 0 to 1.
    pub spread: f32,
}

/// How far up its foot is rounded in to its axis, so that no spire is open
/// below, or flat where its foot stands out of the body.
const CLOSED: f32 = 0.13;

/// A peak, or turned down, a root.
#[derive(Clone, Copy, Debug)]
pub struct Spire {
    /// Middle of its foot.
    pub foot: Vector3<f32>,
    /// Half its breadth at the foot, m.
    pub radius: f32,
    /// How high its axis reaches over its foot, m: below zero for a root.
    pub height: f32,
    /// The level direction it bends over to.
    pub toward: Vector3<f32>,
    pub cut: Cut,
    pub seed: u32,
}

impl Spire {
    /// How far from its foot is `up` of the way from its lower end to its
    /// upper, of its length.
    pub fn from_foot(&self, up: f32) -> f32 {
        if self.height < 0.0 {
            1.0 - up
        } else {
            up
        }
    }

    /// Where its surface is, `turn` of the way round and `up` of the way from
    /// its lower end to its upper.
    pub fn point(&self, turn: f32, up: f32) -> Vector3<f32> {
        let from_foot = self.from_foot(up);
        let left = (1.0 - from_foot).powf(CROWDING);
        let along = 1.0 - left;
        let rising = Vector3::y() * self.height.signum();
        let Cut {
            thin,
            stem,
            bend,
            taper,
            spread,
        } = self.cut;

        // The axis, as long as takes its highest point to the height.
        let arc = (1.0 - stem) / bend;
        let length = self.height.abs() / (stem + arc * bend.min(FRAC_PI_2).sin());
        let (sin, cos) = ((along - stem).max(0.0) / arc).sin_cos();
        let axis =
            (rising * (along.min(stem) + arc * sin) + self.toward * arc * (1.0 - cos)) * length;

        // Its section there, square to the axis.
        let broad = self.toward * cos - rising * sin;
        let across = Vector3::y().cross(&self.toward);
        let narrowed = (1.0 - spread) * left.powf(taper) + spread * left.powi(3);
        let (round_sin, round_cos) = (turn * TAU).sin_cos();
        let around = Vector3::new(round_cos, 0.0, round_sin);
        let out = self.radius
            * narrowed
            * (from_foot / CLOSED).min(1.0).sqrt()
            * gullied(around, length * along / self.radius, GULLIES, self.seed);
        // Handed as `heading` is, whichever way the spire is bent.
        self.foot + axis + (broad * round_cos - across * round_sin * thin) * out
    }
}
