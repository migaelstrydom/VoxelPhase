//! Points spread over a triangle.

use nalgebra::{Point3, Vector3};

use super::collided::SurfacePoint;

/// Appends points of the triangle `a`, `b`, `c` no more than `spacing`
/// apart, its corners and points along its edges among them, all facing
/// along `normal`.
pub(super) fn triangle_points(
    [a, b, c]: [Point3<f32>; 3],
    normal: Vector3<f32>,
    spacing: f32,
    out: &mut Vec<SurfacePoint>,
) {
    let (ab, ac) = (b - a, c - a);
    let longest = ab.norm().max(ac.norm()).max((c - b).norm());
    let steps = (longest / spacing).ceil().max(1.0) as usize;
    for i in 0..=steps {
        for j in 0..=steps - i {
            let at = a + ab * (i as f32 / steps as f32) + ac * (j as f32 / steps as f32);
            out.push(SurfacePoint { at, normal });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_triangle_is_covered_to_the_spacing_with_its_corners() {
        let corners = [
            Point3::origin(),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.0, 0.0, 1.0),
        ];
        let mut points = Vec::new();
        triangle_points(corners, Vector3::y(), 0.25, &mut points);
        // The longest edge, √2 m, takes six steps: 7 + 6 + … + 1 points.
        assert_eq!(points.len(), 28);
        for corner in corners {
            assert!(points.iter().any(|p| (p.at - corner).norm() < 1e-6));
        }
    }
}
