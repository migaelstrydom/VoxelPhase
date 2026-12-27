//! The gauge itself: one definition of what "fits" means.

use std::sync::atomic::{AtomicU32, Ordering};

use nalgebra::Point3;
use rayon::prelude::*;

use super::collided::{Collided, SurfacePoint};
use super::drawn::Drawn;
use super::fitter::Tolerance;
use crate::baked::{Reader, Words};

/// How far what collides strays from what is drawn, each way.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fit {
    /// How far the collider stands outside what is drawn, at its worst, m:
    /// how high over the drawn surface something rests on it.
    pub proud: f32,
    /// How far what is drawn stands outside its collider, at its worst, m:
    /// how deep something sinks into the drawn surface.
    pub sunk: f32,
    /// The point of the collider's surface that is `proud`; the origin if
    /// none is.
    pub worst_proud: Point3<f32>,
    /// The point of the drawn surface that is `sunk`; the origin if none
    /// is.
    pub worst_sunk: Point3<f32>,
}

impl Words for Fit {
    fn write(&self, out: &mut Vec<u32>) {
        self.proud.write(out);
        self.sunk.write(out);
        self.worst_proud.write(out);
        self.worst_sunk.write(out);
    }

    fn read(from: &mut Reader) -> Option<Self> {
        Some(Self {
            proud: f32::read(from)?,
            sunk: f32::read(from)?,
            worst_proud: Point3::read(from)?,
            worst_sunk: Point3::read(from)?,
        })
    }
}

/// How well `collided` fits `drawn`, both surfaces sampled every `spacing`,
/// which must be above zero.
pub fn gauge(drawn: &Drawn, collided: &dyn Collided, spacing: f32) -> Fit {
    gauge_where(drawn, collided, spacing, |_| true)
}

/// [`gauge`] over the points `counts` keeps: for a thing standing part
/// buried, the points in the open.
pub fn gauge_where(
    drawn: &Drawn,
    collided: &dyn Collided,
    spacing: f32,
    counts: impl Fn(Point3<f32>) -> bool + Sync,
) -> Fit {
    check_spacing(spacing);
    let (proud, worst_proud) = proud_where(drawn, collided, spacing, &counts, f32::INFINITY);
    let (sunk, worst_sunk) = sunk_where(drawn, collided, spacing, &counts, f32::INFINITY);
    Fit {
        proud,
        sunk,
        worst_proud,
        worst_sunk,
    }
}

/// [`gauge`], if `collided` strays from `drawn` no further than `tolerance`;
/// `None` if it does, found without measuring how far.
pub fn gauge_within(
    drawn: &Drawn,
    collided: &dyn Collided,
    spacing: f32,
    tolerance: Tolerance,
) -> Option<Fit> {
    check_spacing(spacing);
    let all = |_| true;
    let (proud, worst_proud) = proud_where(drawn, collided, spacing, all, tolerance.proud);
    if proud > tolerance.proud {
        return None;
    }
    let (sunk, worst_sunk) = sunk_where(drawn, collided, spacing, all, tolerance.sunk);
    (sunk <= tolerance.sunk).then_some(Fit {
        proud,
        sunk,
        worst_proud,
        worst_sunk,
    })
}

/// The proud half of [`gauge`] alone: how far `collided` stands outside
/// what is `drawn` at its worst, and where.
pub fn proud(drawn: &Drawn, collided: &dyn Collided, spacing: f32) -> (f32, Point3<f32>) {
    check_spacing(spacing);
    proud_where(drawn, collided, spacing, |_| true, f32::INFINITY)
}

/// How far `collided` stands outside what is `drawn` over the points
/// `counts` keeps, and where: its worst, or anything past `limit`.
fn proud_where(
    drawn: &Drawn,
    collided: &dyn Collided,
    spacing: f32,
    counts: impl Fn(Point3<f32>) -> bool + Sync,
    limit: f32,
) -> (f32, Point3<f32>) {
    let outside = |p, enough| drawn.outside_past(p, enough);
    farthest(&collided.surface(spacing), counts, outside, limit)
}

/// How far what is `drawn` stands outside `collided`, likewise.
fn sunk_where(
    drawn: &Drawn,
    collided: &dyn Collided,
    spacing: f32,
    counts: impl Fn(Point3<f32>) -> bool + Sync,
    limit: f32,
) -> (f32, Point3<f32>) {
    let outside = |p, enough| collided.outside_past(p, enough);
    farthest(&drawn.surface(spacing), counts, outside, limit)
}

/// Panics unless `spacing` is above zero: sampled every nothing, a surface
/// is points without end, and they fill the memory.
fn check_spacing(spacing: f32) {
    assert!(
        spacing > 0.0 && spacing.is_finite(),
        "a surface is gauged at points a distance above zero apart, not {spacing} m"
    );
}

/// The farthest outside any of `points` that `counts` is and where, by
/// `outside`, which is told the farthest found so far: it need be exact
/// only past that. Once one is past `limit` no more are asked after.
fn farthest(
    points: &[SurfacePoint],
    counts: impl Fn(Point3<f32>) -> bool + Sync,
    outside: impl Fn(Point3<f32>, f32) -> f32 + Sync,
    limit: f32,
) -> (f32, Point3<f32>) {
    // A distance's bits order as the distance does, as none kept is negative.
    let found = AtomicU32::new(0.0f32.to_bits());
    points
        .par_iter()
        .map(|point| {
            let enough = f32::from_bits(found.load(Ordering::Relaxed));
            if enough > limit {
                return (0.0, Point3::origin());
            }
            let distance = outside(point.at, enough);
            // Only a point that would be the farthest is asked whether it
            // counts: few are.
            if distance > enough && counts(point.at) {
                found.fetch_max(distance.to_bits(), Ordering::Relaxed);
                (distance, point.at)
            } else {
                (0.0, Point3::origin())
            }
        })
        .reduce(
            || (0.0, Point3::origin()),
            |a, b| if b.0 > a.0 { b } else { a },
        )
}

#[cfg(test)]
mod tests {
    use nalgebra::{Isometry3, Vector3};

    use super::*;
    use crate::collision::ConvexShape;
    use crate::fit::triangles::tests::box_triangles;
    use crate::fit::{Shapes, Triangles};

    const SPACING: f32 = 0.02;

    fn unit_box_drawn() -> Drawn {
        Drawn::new(box_triangles(Point3::origin(), Point3::new(1.0, 1.0, 1.0)))
    }

    fn box_collider(centre: [f32; 3], half_extents: [f32; 3]) -> Shapes {
        Shapes::new([(
            Isometry3::translation(centre[0], centre[1], centre[2]),
            ConvexShape::Box {
                half_extents: Vector3::from(half_extents),
            },
        )])
    }

    #[test]
    fn a_box_fits_the_box_it_is_drawn_as() {
        let fit = gauge(
            &unit_box_drawn(),
            &box_collider([0.5; 3], [0.5; 3]),
            SPACING,
        );
        assert!(fit.proud < 1e-5 && fit.sunk < 1e-5, "{fit:?}");
    }

    #[test]
    #[should_panic(expected = "above zero apart")]
    fn a_spacing_of_zero_is_refused() {
        gauge(&unit_box_drawn(), &box_collider([0.5; 3], [0.5; 3]), 0.0);
    }

    #[test]
    fn within_a_tolerance_it_is_gauged_as_ever_and_past_it_not_at_all() {
        let drawn = unit_box_drawn();
        // 4 cm proud all round, and 5 cm sunk all round.
        for half in [0.54, 0.45] {
            let collider = box_collider([0.5; 3], [half; 3]);
            let fit = gauge(&drawn, &collider, SPACING);
            let tolerance = |by: f32| Tolerance {
                proud: fit.proud + by,
                sunk: fit.sunk + by,
            };
            let within = gauge_within(&drawn, &collider, SPACING, tolerance(0.0))
                .expect("it strays no further than it does");
            assert_eq!((within.proud, within.sunk), (fit.proud, fit.sunk));
            let past = gauge_within(&drawn, &collider, SPACING, tolerance(-0.001));
            assert!(past.is_none(), "{past:?}");
        }
    }

    #[test]
    fn a_hull_bridging_an_opening_is_proud_by_half_the_opening() {
        let mut posts = box_triangles(Point3::origin(), Point3::new(1.0, 1.0, 1.0));
        posts.extend(box_triangles(
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(3.0, 1.0, 1.0),
        ));
        let bridge = box_collider([1.5, 0.5, 0.5], [1.5, 0.5, 0.5]);
        let fit = gauge(&Drawn::new(posts), &bridge, SPACING);
        assert!((fit.proud - 0.5).abs() < SPACING, "{fit:?}");
        assert!((fit.worst_proud.x - 1.5).abs() < SPACING, "{fit:?}");
        assert!(fit.sunk < 1e-5, "{fit:?}");
    }

    #[test]
    fn a_mesh_shifted_is_proud_and_sunk_by_the_shift() {
        let shifted = Triangles::new(box_triangles(
            Point3::new(0.03, 0.0, 0.0),
            Point3::new(1.03, 1.0, 1.0),
        ));
        let fit = gauge(&unit_box_drawn(), &shifted, SPACING);
        assert!((fit.proud - 0.03).abs() < 1e-5, "{fit:?}");
        assert!((fit.sunk - 0.03).abs() < 1e-5, "{fit:?}");
    }

    #[test]
    fn a_collider_stood_in_leaves_the_drawn_corners_sunk() {
        let fit = gauge(
            &unit_box_drawn(),
            &box_collider([0.5; 3], [0.49; 3]),
            SPACING,
        );
        assert_eq!(fit.proud, 0.0, "{fit:?}");
        assert!((fit.sunk - 0.01 * 3.0f32.sqrt()).abs() < 1e-5, "{fit:?}");
    }

    #[test]
    fn only_the_points_that_count_are_gauged() {
        // Stood in by a centimetre all round, and judged above mid-height:
        // the corners that count are the top four.
        let stood_in = box_collider([0.5; 3], [0.49; 3]);
        let fit = gauge_where(&unit_box_drawn(), &stood_in, SPACING, |p| p.y > 0.5);
        assert!((fit.sunk - 0.01 * 3.0f32.sqrt()).abs() < 1e-5, "{fit:?}");
        assert!(fit.worst_sunk.y > 0.5, "{fit:?}");
        let nowhere = gauge_where(&unit_box_drawn(), &stood_in, SPACING, |_| false);
        assert_eq!((nowhere.proud, nowhere.sunk), (0.0, 0.0));
    }

    #[test]
    fn a_ball_in_the_box_drawn_leaves_its_corners_sunk() {
        let ball = Shapes::new([(
            Isometry3::translation(0.5, 0.5, 0.5),
            ConvexShape::Sphere { radius: 0.5 },
        )]);
        let fit = gauge(&unit_box_drawn(), &ball, SPACING);
        assert!(fit.proud < 1e-5, "{fit:?}");
        assert!((fit.sunk - (0.75f32.sqrt() - 0.5)).abs() < 1e-5, "{fit:?}");
    }

    #[test]
    fn a_rod_through_a_drawn_post_is_proud_at_its_ends() {
        // A capsule as tall as the post and as wide: its round ends stay
        // inside, its shaft bulges out of the flat sides.
        let post = Drawn::new(box_triangles(
            Point3::new(-0.25, 0.0, -0.25),
            Point3::new(0.25, 3.0, 0.25),
        ));
        let rod = Shapes::new([(
            Isometry3::translation(0.0, 1.5, 0.0),
            ConvexShape::Capsule {
                half_height: 1.5,
                radius: 0.25 * 2.0f32.sqrt(),
            },
        )]);
        let fit = gauge(&post, &rod, SPACING);
        let bulge = 0.25 * 2.0f32.sqrt() - 0.25;
        assert!((fit.proud - bulge).abs() < 2e-3, "{fit:?}");
    }
}
