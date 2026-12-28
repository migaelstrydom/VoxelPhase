//! A region of space, and the distances something can be at over it: what
//! tells which of a form's lumps make a difference there, without asking
//! them at every point.

use nalgebra::Vector3;

use crate::utils::sdf::smooth_min;

/// The share of the lengths a distance is worked from by which rounding can
/// put it out, with much to spare.
const ROUNDING: f32 = 1.0e-5;

/// A ball of space.
#[derive(Clone, Copy, Debug)]
pub(super) struct Region {
    pub centre: Vector3<f32>,
    pub radius: f32,
}

impl Region {
    /// The ball round a cube `side` to a side, about `centre`.
    pub fn round_cube(centre: Vector3<f32>, side: f32) -> Self {
        Self {
            centre,
            radius: 0.5 * 3.0f32.sqrt() * side,
        }
    }

    /// It and everything within `by` metres of it.
    pub fn widened(self, by: f32) -> Self {
        Self {
            radius: self.radius + by,
            ..self
        }
    }
}

/// The distances something is at over a region: none is less than `low` or
/// more than `high`.
#[derive(Clone, Copy, Debug)]
pub(super) struct Span {
    pub low: f32,
    pub high: f32,
}

impl Span {
    /// Of what is nowhere: a form with no lumps.
    pub const NOWHERE: Self = Self {
        low: f32::MAX,
        high: f32::MAX,
    };

    /// Widened for the rounding of distances worked from lengths of up to
    /// `size` metres.
    pub fn rounded(self, size: f32) -> Self {
        Self {
            low: self.low - ROUNDING * (size + self.low.abs()),
            high: self.high + ROUNDING * (size + self.high.abs()),
        }
    }

    /// Widened by `by` metres both ways.
    pub fn widened(self, by: f32) -> Self {
        Self {
            low: self.low - by,
            high: self.high + by,
        }
    }

    /// Of what is pressed onto this over `blend` metres.
    pub fn joined(self, other: Self, blend: f32) -> Self {
        Self {
            low: smooth_min(self.low, other.low, blend),
            high: smooth_min(self.high, other.high, blend),
        }
    }

    /// Whether joining `other` to this over `blend` metres changes nothing
    /// anywhere in the region: a smooth union further than its blend from
    /// one solid is the other.
    pub fn hides(self, other: Self, blend: f32) -> bool {
        other.low >= self.high + blend.max(0.0)
    }

    /// Of a shell `thickness` deep under the surface this is of.
    pub fn hollowed(self, thickness: f32) -> Self {
        let shell = |d: f32| d.max(-(d + thickness));
        // The middle of the wall is as deep as a shell goes.
        let middle = -0.5 * thickness;
        let (low, high) = (shell(self.low), shell(self.high));
        Self {
            low: if self.low <= middle && middle <= self.high {
                middle
            } else {
                low.min(high)
            },
            high: low.max(high),
        }
    }

    /// Of everything outside what this is of.
    pub fn inverted(self) -> Self {
        Self {
            low: -self.high,
            high: -self.low,
        }
    }

    /// Of what is in both.
    pub fn intersected(self, other: Self) -> Self {
        Self {
            low: self.low.max(other.low),
            high: self.high.max(other.high),
        }
    }

    /// Whether the region is all inside what this is of, or all outside:
    /// `None` if its surface may pass through.
    pub fn solid(self) -> Option<bool> {
        if self.high < 0.0 {
            Some(true)
        } else if self.low > 0.0 {
            Some(false)
        } else {
            None
        }
    }
}
