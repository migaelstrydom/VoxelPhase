//! Points a rounding error apart made one. Where a round shape's sheet meets
//! itself, its two edges are worked out from angles a whole turn apart and
//! can differ in the last bit. Nobody sees that; but to the simplifier they
//! would be two borders, each moved its own way, and the seam a crack.

use nalgebra::Vector3;
use rustc_hash::FxHashMap;

/// How near two points are one, in the extent of them all: some tens of
/// rounding errors.
const HAIR: f32 = 2e-6;

/// How many hairs wide the cells are that points are looked up by.
const CELL: f32 = 16.0;

/// `points`, each that is within a hair of an earlier one moved onto it.
pub(crate) fn closed(points: &[Vector3<f32>]) -> Vec<Vector3<f32>> {
    let (low, high) = points.iter().fold(
        (Vector3::repeat(f32::MAX), Vector3::repeat(f32::MIN)),
        |(low, high), p| (low.inf(p), high.sup(p)),
    );
    let hair = ((high - low).max() * HAIR).max(f32::MIN_POSITIVE);
    let cell = |value: f32| (value / (hair * CELL)).floor() as i32;
    let mut cells: FxHashMap<[i32; 3], Vec<Vector3<f32>>> = FxHashMap::default();
    points
        .iter()
        .map(|&point| {
            let from_low = point - low;
            let [xs, ys, zs] =
                [0, 1, 2].map(|i| cell(from_low[i] - hair)..=cell(from_low[i] + hair));
            let near = xs
                .flat_map(|x| ys.clone().map(move |y| (x, y)))
                .flat_map(|(x, y)| zs.clone().map(move |z| [x, y, z]))
                .find_map(|key| {
                    let kept = cells.get(&key)?;
                    kept.iter().find(|kept| (*kept - point).norm() <= hair)
                });
            if let Some(&near) = near {
                return near;
            }
            cells
                .entry([0, 1, 2].map(|i| cell(from_low[i])))
                .or_default()
                .push(point);
            point
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn points_a_rounding_error_apart_become_one_and_others_stay() {
        let at = Vector3::new(1.0, 0.3, -0.7);
        let points = [
            Vector3::zeros(),
            at,
            at + Vector3::new(1.2e-7, 0.0, -6e-8),
            at + Vector3::new(1e-4, 0.0, 0.0),
        ];
        let closed = closed(&points);
        assert_eq!(closed[2], at);
        assert_eq!(
            [closed[0], closed[1], closed[3]],
            [points[0], at, points[3]]
        );
    }
}
