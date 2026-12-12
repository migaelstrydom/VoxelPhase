//! `Sloped`: a solid leaned along a ramp, every height rising with it.

use nalgebra::{Point3, Vector2};

use crate::collision::AABB;

use super::super::field::Field;

/// A ramp in plan: heights as authored up to `from`, rising by `rise`
/// between `from` and `to`, risen beyond.
///
/// ```text
///   from          to
///    │ ╱‾‾‾‾‾‾‾‾‾‾│‾‾‾‾‾  + rise
///  ──┘            │
///   as authored
/// ```
///
/// The ramp runs across the whole plan: every point on the line through
/// `from` square to the ramp is at the authored heights, every point on the
/// one through `to` is `rise` higher.
#[derive(Clone, Copy, Debug)]
pub struct Ramp {
    /// Where the rise starts, (x, z).
    from: Vector2<f32>,
    /// From `from` to where the rise ends, divided by its length squared: a
    /// point's share of the way along is its offset from `from` dotted with
    /// this.
    along: Vector2<f32>,
    /// How far heights rise from `from` to `to`, m; below zero they fall.
    rise: f32,
    /// The ramp's steepness, rise over run.
    grade: f32,
}

impl Ramp {
    /// The ramp from `from` to `to`, or `None` if they are the same point.
    pub fn new(from: (f32, f32), to: (f32, f32), rise: f32) -> Option<Self> {
        let from = Vector2::new(from.0, from.1);
        let run = Vector2::new(to.0, to.1) - from;
        let length = run.norm();
        if length <= f32::EPSILON {
            return None;
        }
        Some(Self {
            from,
            along: run / (length * length),
            rise,
            grade: rise.abs() / length,
        })
    }

    /// How far heights rise from `from` to `to`, m.
    pub fn rise(&self) -> f32 {
        self.rise
    }

    /// How far heights have risen over (x, z), m.
    pub fn lift(&self, x: f32, z: f32) -> f32 {
        let share = (Vector2::new(x, z) - self.from).dot(&self.along);
        self.rise * share.clamp(0.0, 1.0)
    }
}

/// Another solid with every height lifted by a [`Ramp`]: its top leans and
/// stays exact, its walls stay upright, and its belly leans with its top.
pub struct Sloped<F> {
    /// The solid leaned.
    inner: F,
    /// What lifts it.
    ramp: Ramp,
    /// The most leaning stretches a distance, by which every distance is
    /// divided so that none overstates how far the surface is.
    stretch: f32,
}

impl<F: Field> Sloped<F> {
    pub fn new(inner: F, ramp: Ramp) -> Self {
        // The largest singular value of the shear (x, y) → (x, y − grade·x).
        let g = ramp.grade;
        let stretch = 0.5 * (g + (g * g + 4.0).sqrt());
        Self {
            inner,
            ramp,
            stretch,
        }
    }
}

impl<F: Field> Field for Sloped<F> {
    fn distance(&self, p: Point3<f32>) -> f32 {
        let lift = self.ramp.lift(p.x, p.z);
        self.inner.distance(Point3::new(p.x, p.y - lift, p.z)) / self.stretch
    }

    fn bounds(&self, voxel_size: f32) -> AABB {
        let b = self.inner.bounds(voxel_size);
        let rise = self.ramp.rise;
        AABB::new(
            Point3::new(b.min.x, b.min.y + rise.min(0.0), b.min.z),
            Point3::new(b.max.x, b.max.y + rise.max(0.0), b.max.z),
        )
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector3;

    use super::*;

    /// Ground with a level top at 0.
    struct Ground;

    impl Field for Ground {
        fn distance(&self, p: Point3<f32>) -> f32 {
            p.y
        }

        fn bounds(&self, _voxel_size: f32) -> AABB {
            AABB::new(Point3::new(-8.0, -8.0, -8.0), Point3::new(8.0, 0.0, 8.0))
        }
    }

    fn ramp() -> Sloped<Ground> {
        Sloped::new(Ground, Ramp::new((0.0, 0.0), (4.0, 0.0), 2.0).unwrap())
    }

    #[test]
    fn the_top_holds_rises_and_holds() {
        let sloped = ramp();
        for (x, height) in [
            (-3.0, 0.0),
            (0.0, 0.0),
            (1.0, 0.5),
            (3.0, 1.5),
            (4.0, 2.0),
            (7.0, 2.0),
        ] {
            for z in [-5.0, 0.0, 5.0] {
                assert!(
                    sloped.distance(Point3::new(x, height, z)).abs() < 1e-6,
                    "x {x}"
                );
                assert!(sloped.distance(Point3::new(x, height - 0.1, z)) < 0.0);
                assert!(sloped.distance(Point3::new(x, height + 0.1, z)) > 0.0);
            }
        }
    }

    #[test]
    fn no_distance_overstates_how_far_the_surface_is() {
        let sloped = ramp();
        let h = 0.01;
        for i in -20..=40 {
            for j in -20..=40 {
                let p = Point3::new(i as f32 * 0.2 - 2.0, j as f32 * 0.1 - 1.0, 0.3);
                for e in [Vector3::x(), Vector3::y(), Vector3::z()] {
                    let rate = (sloped.distance(p + e * h) - sloped.distance(p)).abs() / h;
                    assert!(rate <= 1.001, "changes {rate} per metre at {p:?}");
                }
            }
        }
    }

    #[test]
    fn its_bounds_rise_with_it() {
        let b = ramp().bounds(0.0);
        assert_eq!(b.max.y, 2.0);
        assert_eq!(b.min.y, -8.0);
    }

    #[test]
    fn a_ramp_with_no_run_is_none() {
        assert!(Ramp::new((1.0, 1.0), (1.0, 1.0), 2.0).is_none());
    }
}
