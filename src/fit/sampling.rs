//! Points spread over a triangle.

use nalgebra::{Point3, Vector3};

use super::collided::SurfacePoint;

/// The most points a surface is sampled at, over a gigabyte of them: many
/// times what the largest thing drawn takes at the finest tolerance anything
/// is fitted to.
const MOST_POINTS: f64 = 5.0e7;

/// Panics rather than let `more` points, a surface's `spacing` apart, join
/// those `taken` where that would fill the memory, as a tolerance of
/// hundredths of a millimetre asks for.
pub(super) fn admit(taken: &[SurfacePoint], more: f64, spacing: f32) {
    assert!(
        taken.len() as f64 + more <= MOST_POINTS,
        "a surface sampled every {spacing} m takes more than {MOST_POINTS} points: \
         ask for a coarser tolerance or spacing"
    );
}

/// Appends points of the triangle `a`, `b`, `c` no more than `spacing`
/// apart, its corners and points along its edges among them, all facing
/// along `normal`.
///
/// They lie in rows alongside its shortest edge, each with as many as its own
/// length asks for: a long thin triangle, as a fluted column is drawn in,
/// takes points for its length and not for its length squared.
///
/// Panics if that is too many points to [`admit`].
pub(super) fn triangle_points(
    [a, b, c]: [Point3<f32>; 3],
    normal: Vector3<f32>,
    spacing: f32,
    out: &mut Vec<SurfacePoint>,
) {
    let (shortest, [tip, b, c]) = [[a, b, c], [b, c, a], [c, a, b]]
        .map(|[tip, b, c]| ((c - b).norm(), [tip, b, c]))
        .into_iter()
        .min_by(|one, other| one.0.total_cmp(&other.0))
        .expect("three edges");
    let (along_b, along_c) = (b - tip, c - tip);
    let steps = |length: f32| (length / spacing).ceil().max(1.0) as usize;
    let rows = steps(along_b.norm().max(along_c.norm()));
    admit(out, 0.5 * rows as f64 * steps(shortest) as f64, spacing);
    out.push(SurfacePoint { at: tip, normal });
    for row in 1..=rows {
        let down = row as f32 / rows as f32;
        let (from, to) = (tip + along_b * down, tip + along_c * down);
        let across = steps((to - from).norm());
        out.extend((0..=across).map(|step| SurfacePoint {
            at: from + (to - from) * (step as f32 / across as f32),
            normal,
        }));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SPACING: f32 = 0.25;

    fn points(corners: [Point3<f32>; 3]) -> Vec<Point3<f32>> {
        let mut points = Vec::new();
        triangle_points(corners, Vector3::y(), SPACING, &mut points);
        points.into_iter().map(|point| point.at).collect()
    }

    #[test]
    fn a_triangle_is_covered_to_the_spacing_with_its_corners() {
        let corners = [
            Point3::origin(),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.0, 0.0, 1.0),
        ];
        let points = points(corners);
        for corner in corners {
            assert!(points.iter().any(|p| (p - corner).norm() < 1e-6));
        }
        // Wherever in it one looks, a point is within the spacing.
        for i in 0..=40 {
            for j in 0..=40 - i {
                let at = Point3::new(i as f32 / 40.0, 0.0, j as f32 / 40.0);
                let nearest = points.iter().map(|p| (p - at).norm()).fold(1.0, f32::min);
                assert!(nearest <= SPACING, "{nearest} from {at}");
            }
        }
    }

    /// Refused before a point of it is made.
    #[test]
    #[should_panic(expected = "ask for a coarser tolerance")]
    fn a_surface_is_not_sampled_till_the_memory_is_full() {
        let corners = [
            Point3::origin(),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.0, 0.0, 1.0),
        ];
        triangle_points(corners, Vector3::y(), 5.0e-6, &mut Vec::new());
    }

    #[test]
    fn a_long_thin_triangle_takes_points_for_its_length_alone() {
        let corners = [
            Point3::origin(),
            Point3::new(100.0, 0.0, 0.0),
            Point3::new(100.0, 0.0, 0.01),
        ];
        // 400 rows of two, and the tip; whichever corner is named first.
        for turn in 0..3 {
            let [a, b, c] = [0, 1, 2].map(|i| corners[(i + turn) % 3]);
            let count = points([a, b, c]).len();
            assert!((800..=805).contains(&count), "{count} points");
        }
    }
}
