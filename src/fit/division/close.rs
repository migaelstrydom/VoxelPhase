//! Closing the hole a cut leaves with a wall of triangles between the
//! hole's own corners.

use nalgebra::{Point3, Vector3};
use rustc_hash::FxHashMap;

use super::cells::{edges, open_edges};
use crate::model::cap_outlines;

/// How much better shaped two triangles must be with their shared edge
/// turned for it to be turned, as a factor.
const BETTER: f32 = 1.001;

/// The hole a cut left could not be closed: the triangles laid over it do not
/// run along every edge of its rim.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Unclosed;

/// Triangles over the hole whose directed edges are `rim`, all but in a plane
/// facing `normal`, wound to face along it. They run along every edge of the
/// rim once and use its corners alone, so what they close is closed.
pub(super) fn close(
    rim: &[(u32, u32)],
    corners: &[Point3<f32>],
    normal: Vector3<f32>,
) -> Result<Vec<[u32; 3]>, Unclosed> {
    let rings = rings(rim);
    let outlines = rings
        .iter()
        .map(|ring| {
            ring.iter()
                .map(|&corner| corners[corner as usize].coords)
                .collect()
        })
        .collect();
    let (_, indices) = cap_outlines(outlines, normal);
    let named: Vec<u32> = rings.into_iter().flatten().collect();
    let mut wall: Vec<[u32; 3]> = indices
        .chunks_exact(3)
        .map(|c| [c[0], c[1], c[2]].map(|i| named[i as usize]))
        .collect();
    well_shaped(&mut wall, corners, normal);
    let sorted = |mut edges: Vec<(u32, u32)>| {
        edges.sort_unstable();
        edges
    };
    if sorted(open_edges(&wall)) == sorted(rim.to_vec()) {
        Ok(wall)
    } else {
        Err(Unclosed)
    }
}

/// The directed edges `rim` chained into loops by their corners, each loop
/// its corners in order. Corners are told apart by name, not by where they
/// are: a cut can leave two at the very same place. A loop through a corner
/// where loops touch goes on by whichever edge out of it is left; if that
/// was the wrong one, what is laid over it does not close the rim and
/// `close` says so.
fn rings(rim: &[(u32, u32)]) -> Vec<Vec<u32>> {
    let mut out_of: FxHashMap<u32, Vec<u32>> = FxHashMap::default();
    for &(from, to) in rim.iter().rev() {
        out_of.entry(from).or_default().push(to);
    }
    let mut rings = Vec::new();
    for &(start, _) in rim {
        let mut ring = Vec::new();
        let mut at = start;
        while let Some(to) = out_of.get_mut(&at).and_then(Vec::pop) {
            ring.push(at);
            at = to;
            if at == start {
                break;
            }
        }
        if at != start {
            ring.push(at);
        }
        if ring.len() >= 3 {
            rings.push(ring);
        }
    }
    rings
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
        let wall = close(&rim, &corners, Vector3::z()).expect("a square is closed");
        let doubled = |[a, b, c]: [u32; 3]| {
            let [a, b, c] = [a, b, c].map(|corner| corners[corner as usize]);
            (b - a).cross(&(c - a)).z
        };
        for &triangle in &wall {
            assert!(doubled(triangle) > 1e-3, "{triangle:?}");
        }
        let area: f32 = wall.iter().map(|&triangle| doubled(triangle)).sum();
        assert!((area - 2.0).abs() < 1e-5);
    }

    /// A cut can split two edges at the very same place, leaving a rim that
    /// runs from one corner to another lying on it.
    #[test]
    fn a_hole_with_two_corners_in_one_place_is_closed_along_both() {
        let corners = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (1.0, 1.0)]
            .map(|(x, y)| Point3::new(x, y, 0.0));
        let rim = [(0, 1), (1, 2), (2, 4), (4, 3), (3, 0)];
        let wall = close(&rim, &corners, Vector3::z()).expect("the square is closed");
        assert!(wall
            .iter()
            .flat_map(|&triangle| edges(triangle))
            .any(|edge| edge == (2, 4)));
    }

    /// A rim with one edge missing is no hole that can be closed.
    #[test]
    fn a_hole_whose_rim_does_not_meet_itself_is_told_of() {
        let corners =
            [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)].map(|(x, y)| Point3::new(x, y, 0.0));
        let rim = [(0, 1), (1, 2), (2, 3)];
        assert_eq!(close(&rim, &corners, Vector3::z()), Err(Unclosed));
    }
}
