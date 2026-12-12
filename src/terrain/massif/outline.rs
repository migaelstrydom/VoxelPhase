//! `Outline`: where a part of a massif stands, seen from above.

use super::super::landform::{signed_distance_to_outline, warp};

/// Times the control polygon's corners are cut: each pass doubles the
/// points, and four leave a curve no lattice step can tell from smooth.
const SMOOTHING_PASSES: u32 = 4;

/// A closed curve in plan (x, z), as a signed distance: negative inside.
///
/// Authored as a few control points. Smoothed, the curve is the polygon's
/// corners cut away until round: it touches the middle of every side and
/// passes inside every corner, so a square of points is a rounded square and
/// a triangle a rounded triangle. Unsmoothed, it is the polygon itself.
/// Either way `warp` then moves it in and out by smooth noise, so a curve
/// drawn with a few points does not look drawn.
pub struct Outline {
    /// The curve as a fine polygon, in order around it.
    points: Vec<(f32, f32)>,
    /// How far noise moves the curve in and out, m.
    warp: f32,
    /// Seed of the warp's noise.
    seed: u32,
    /// Plan bounds of the curve, warp included: `(min, max)`.
    bounds: ((f32, f32), (f32, f32)),
}

impl Outline {
    /// The outline through `control` points, or `None` for fewer than three.
    pub fn new(control: &[(f32, f32)], smooth: bool, warp: f32, seed: u32) -> Option<Self> {
        if control.len() < 3 {
            return None;
        }
        let mut points = control.to_vec();
        if smooth {
            for _ in 0..SMOOTHING_PASSES {
                points = cut_corners(&points);
            }
        }
        let warp = warp.max(0.0);
        let mut min = (f32::INFINITY, f32::INFINITY);
        let mut max = (f32::NEG_INFINITY, f32::NEG_INFINITY);
        for &(x, z) in &points {
            min = (min.0.min(x - warp), min.1.min(z - warp));
            max = (max.0.max(x + warp), max.1.max(z + warp));
        }
        Some(Self {
            points,
            warp,
            seed,
            bounds: (min, max),
        })
    }

    /// Signed distance from (x, z) to the curve in plan: negative inside.
    pub fn distance(&self, x: f32, z: f32) -> f32 {
        let (wx, wz) = warp(x, z, self.warp, self.seed);
        -signed_distance_to_outline(wx, wz, &self.points)
    }

    /// Plan bounds of the curve, `(min, max)`.
    pub fn bounds(&self) -> ((f32, f32), (f32, f32)) {
        self.bounds
    }
}

/// One pass of Chaikin's corner cutting over a closed polygon: each side
/// replaced by the points a quarter and three quarters along it.
fn cut_corners(points: &[(f32, f32)]) -> Vec<(f32, f32)> {
    let n = points.len();
    let mut cut = Vec::with_capacity(n * 2);
    for i in 0..n {
        let (a, b) = (points[i], points[(i + 1) % n]);
        cut.push((a.0 * 0.75 + b.0 * 0.25, a.1 * 0.75 + b.1 * 0.25));
        cut.push((a.0 * 0.25 + b.0 * 0.75, a.1 * 0.25 + b.1 * 0.75));
    }
    cut
}

#[cfg(test)]
mod tests {
    use super::*;

    const SQUARE: [(f32, f32); 4] = [(-4.0, -4.0), (4.0, -4.0), (4.0, 4.0), (-4.0, 4.0)];

    #[test]
    fn a_smoothed_outline_touches_each_side_at_its_middle_and_rounds_the_corners() {
        let outline = Outline::new(&SQUARE, true, 0.0, 0).unwrap();
        assert!(outline.distance(4.0, 0.0).abs() < 0.01, "side's middle");
        assert!(outline.distance(0.0, 0.0) < -3.9, "inside");
        // The corner is cut: its point lies outside the curve.
        assert!(outline.distance(3.9, 3.9) > 0.5);
    }

    #[test]
    fn an_unsmoothed_outline_is_the_polygon() {
        let outline = Outline::new(&SQUARE, false, 0.0, 0).unwrap();
        assert!(outline.distance(3.9, 3.9) < 0.0);
        assert!((outline.distance(5.0, 0.0) - 1.0).abs() < 1e-5);
    }
}
