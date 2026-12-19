//! Closing the hole a cut leaves with a wall of triangles between the
//! hole's own corners.

use nalgebra::{Point3, Vector3};
use rustc_hash::FxHashMap;

use super::cells::edges;
use crate::model::cap;

/// How much better shaped two triangles must be with their shared edge
/// turned for it to be turned, as a factor.
const BETTER: f32 = 1.001;

/// Triangles over the hole whose directed edges are `rim`, all but in a plane
/// facing `normal`, wound to face along it. They run along every edge of the
/// rim once and use its corners alone, so what they close is closed.
pub(super) fn close(
    rim: &[(u32, u32)],
    corners: &[Point3<f32>],
    normal: Vector3<f32>,
) -> Vec<[u32; 3]> {
    let at = |corner: u32| corners[corner as usize].coords;
    let place = |p: Vector3<f32>| [p.x, p.y, p.z].map(f32::to_bits);
    let named: FxHashMap<[u32; 3], u32> = rim
        .iter()
        .map(|&(from, _)| (place(at(from)), from))
        .collect();
    let outline: Vec<[Vector3<f32>; 2]> = rim.iter().map(|&(a, b)| [at(a), at(b)]).collect();
    let (positions, indices) = cap(&outline, normal);
    let mut wall: Vec<[u32; 3]> = indices
        .chunks_exact(3)
        .filter_map(|c| {
            let [a, b, c] = [c[0], c[1], c[2]].map(|i| named.get(&place(positions[i as usize])));
            Some([*a?, *b?, *c?])
        })
        .collect();
    well_shaped(&mut wall, corners, normal);
    wall
}

/// Turns the edges shared by two triangles of `wall` wherever that leaves
/// the worse shaped of the two better. An outline's corners often lie in a
/// line, and cut off one at a time they leave triangles with no area, which
/// touch nothing and so would open the wall.
fn well_shaped(wall: &mut [[u32; 3]], corners: &[Point3<f32>], normal: Vector3<f32>) {
    let shape = |[a, b, c]: [u32; 3]| {
        let [a, b, c] = [a, b, c].map(|corner| corners[corner as usize]);
        let longest = (b - a)
            .norm_squared()
            .max((c - b).norm_squared())
            .max((a - c).norm_squared());
        (b - a).cross(&(c - a)).dot(&normal) / longest.max(f32::MIN_POSITIVE)
    };
    // A run of corners in a line comes right one corner a pass, from its end.
    for _ in 0..wall.len() {
        let along: FxHashMap<(u32, u32), usize> = wall
            .iter()
            .enumerate()
            .flat_map(|(index, &triangle)| edges(triangle).map(|edge| (edge, index)))
            .collect();
        let mut turned = vec![false; wall.len()];
        let mut settled = true;
        for index in 0..wall.len() {
            for k in 0..3 {
                let [a, b, c] = [0, 1, 2].map(|i| wall[index][(k + i) % 3]);
                let Some(&other) = along.get(&(b, a)) else {
                    continue;
                };
                if turned[index] || turned[other] {
                    continue;
                }
                let Some(&d) = wall[other].iter().find(|&&d| d != a && d != b) else {
                    continue;
                };
                let (one, two) = ([a, d, c], [d, b, c]);
                let now = shape(wall[index]).min(shape(wall[other]));
                let then = shape(one).min(shape(two));
                if d != c && then > 0.0 && then > now * BETTER {
                    (wall[index], wall[other]) = (one, two);
                    (turned[index], turned[other]) = (true, true);
                    settled = false;
                }
            }
        }
        if settled {
            return;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::cells::open_edges;
    use super::*;

    /// A square with a run of corners along each side, as a cut through a
    /// flat face leaves.
    #[test]
    fn a_hole_with_corners_in_a_line_is_closed_by_triangles_that_all_have_area() {
        let sides = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)];
        let corners: Vec<Point3<f32>> = (0..4)
            .flat_map(|side| {
                let ((ax, ay), (bx, by)) = (sides[side], sides[(side + 1) % 4]);
                [0.0, 0.13, 0.4, 0.71]
                    .map(|t| Point3::new(ax + (bx - ax) * t, ay + (by - ay) * t, 0.0))
            })
            .collect();
        let count = corners.len() as u32;
        let rim: Vec<(u32, u32)> = (0..count).map(|k| (k, (k + 1) % count)).collect();
        let wall = close(&rim, &corners, Vector3::z());
        let doubled = |[a, b, c]: [u32; 3]| {
            let [a, b, c] = [a, b, c].map(|corner| corners[corner as usize]);
            (b - a).cross(&(c - a)).z
        };
        let mut open = open_edges(&wall);
        open.sort_unstable();
        assert_eq!(open, rim, "its edge is the rim");
        for &triangle in &wall {
            assert!(doubled(triangle) > 1e-3, "{triangle:?}");
        }
        let area: f32 = wall.iter().map(|&triangle| doubled(triangle)).sum();
        assert!((area - 2.0).abs() < 1e-5);
    }
}
