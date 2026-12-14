//! Triangles binned in a grid: how far a point lies from the nearest, and
//! how many a ray crosses.
//!
//! The cells are about the size of the triangles' edges. A point looks
//! outward from its own cell, shell by shell, until no farther shell could
//! hold anything nearer: a far point costs only itself. A ray walks the
//! cells it passes through.

use nalgebra::{Point3, Vector3};
use rustc_hash::FxHashMap;

use super::ray_triangle::ray_triangle;
use super::sphere_triangle::closest_point_on_triangle;
use super::triangle::Triangle;

/// Triangles binned by the cells of a grid their bounds touch.
pub struct TriangleBins {
    triangles: Vec<Triangle>,
    cell: f32,
    bins: FxHashMap<[i32; 3], Vec<u32>>,
    /// The corners of the box round every triangle.
    low: Vector3<f32>,
    high: Vector3<f32>,
}

impl TriangleBins {
    /// Cells twice as wide as the triangles' mean edge, so a cell holds a
    /// few triangles and a long one lies in several.
    pub fn new(triangles: Vec<Triangle>) -> Self {
        let edges: f32 = triangles
            .iter()
            .map(|t| (t.v1 - t.v0).norm() + (t.v2 - t.v1).norm() + (t.v0 - t.v2).norm())
            .sum();
        let mean_edge = edges / (3 * triangles.len()).max(1) as f32;
        let cell = (mean_edge * 2.0).max(1e-6);
        let mut bins: FxHashMap<[i32; 3], Vec<u32>> = FxHashMap::default();
        let mut low = Vector3::repeat(f32::MAX);
        let mut high = Vector3::repeat(f32::MIN);
        for (index, t) in triangles.iter().enumerate() {
            let t_low = t.v0.coords.inf(&t.v1.coords).inf(&t.v2.coords);
            let t_high = t.v0.coords.sup(&t.v1.coords).sup(&t.v2.coords);
            low = low.inf(&t_low);
            high = high.sup(&t_high);
            for key in cells_between(t_low, t_high, cell) {
                bins.entry(key).or_default().push(index as u32);
            }
        }
        Self {
            triangles,
            cell,
            bins,
            low,
            high,
        }
    }

    /// The triangles binned.
    pub fn triangles(&self) -> &[Triangle] {
        &self.triangles
    }

    /// How far `point` lies from the nearest triangle, up to `reach`: the
    /// cells round its own looked in shell by shell, until the nearest
    /// found is nearer than any farther shell could be, or no farther than
    /// `enough`, past which the caller does not care how near it is.
    pub fn distance(&self, point: Vector3<f32>, reach: f32, enough: f32) -> f32 {
        if self.triangles.is_empty() {
            return reach;
        }
        let home = [0, 1, 2].map(|i| (point[i] / self.cell).floor() as i32);
        // No shell past the one that takes in every triangle.
        let outside = (point - point.sup(&self.low).inf(&self.high)).norm();
        let span = ((self.high - self.low).max() + outside) / self.cell;
        // Counted in floats, as an unbounded reach is infinitely many cells.
        let last = span.min(reach / self.cell).ceil() as i32 + 1;
        let mut nearest = reach;
        for shell in 0..=last {
            for key in shell_cells(home, shell) {
                for &index in self.bins.get(&key).into_iter().flatten() {
                    let closest =
                        closest_point_on_triangle(point.into(), &self.triangles[index as usize]);
                    nearest = nearest.min((closest.coords - point).norm());
                }
            }
            // Anything in a farther shell is at least this far.
            if nearest <= enough.max(shell as f32 * self.cell) {
                break;
            }
        }
        nearest
    }

    /// How many of the triangles a ray from `origin` along `direction`
    /// crosses, from either side.
    pub fn crossings(&self, origin: Point3<f32>, direction: Vector3<f32>) -> usize {
        let Some((enter, leave)) = self.span_within(origin, direction) else {
            return 0;
        };
        // A cell early and a cell late, so rounding at the box's faces
        // never skips the cells that touch them.
        let pad = self.cell / direction.norm();
        let (enter, leave) = ((enter - pad).max(0.0), leave + pad);
        let start = origin.coords + direction * enter;
        let mut cell = [0, 1, 2].map(|i| (start[i] / self.cell).floor() as i32);
        let step = [0, 1, 2].map(|i| if direction[i] > 0.0 { 1 } else { -1 });
        // Where along the ray it next leaves its cell by each axis, and how
        // far along the ray one cell is by that axis.
        let mut next = [0, 1, 2].map(|i| {
            if direction[i] == 0.0 {
                return f32::INFINITY;
            }
            let face = (cell[i] + i32::from(step[i] > 0)) as f32 * self.cell;
            (face - origin[i]) / direction[i]
        });
        let stride = [0, 1, 2].map(|i| self.cell / direction[i].abs());

        let mut met: Vec<u32> = Vec::new();
        loop {
            met.extend(self.bins.get(&cell).into_iter().flatten());
            let axis = (0..3)
                .min_by(|&a, &b| next[a].total_cmp(&next[b]))
                .expect("three axes");
            if next[axis] > leave {
                break;
            }
            cell[axis] += step[axis];
            next[axis] += stride[axis];
        }
        // A triangle lying in several cells was met in each.
        met.sort_unstable();
        met.dedup();
        met.into_iter()
            .filter(|&index| {
                let triangle = &self.triangles[index as usize];
                ray_triangle(origin, direction, triangle, f32::INFINITY).is_some()
            })
            .count()
    }

    /// The stretch of a ray, as multiples of `direction` from `origin`,
    /// inside the box round every triangle: `None` if it misses the box.
    fn span_within(&self, origin: Point3<f32>, direction: Vector3<f32>) -> Option<(f32, f32)> {
        let (mut enter, mut leave) = (0.0f32, f32::INFINITY);
        for axis in 0..3 {
            if direction[axis] == 0.0 {
                if origin[axis] < self.low[axis] || origin[axis] > self.high[axis] {
                    return None;
                }
                continue;
            }
            let a = (self.low[axis] - origin[axis]) / direction[axis];
            let b = (self.high[axis] - origin[axis]) / direction[axis];
            enter = enter.max(a.min(b));
            leave = leave.min(a.max(b));
        }
        (enter <= leave).then_some((enter, leave))
    }
}

/// The cells `shell` cells from `home` along some axis, and no farther
/// along any: the surface of a cube of cells round it.
fn shell_cells(home: [i32; 3], shell: i32) -> impl Iterator<Item = [i32; 3]> {
    let range = -shell..=shell;
    range.clone().flat_map(move |x| {
        let range = -shell..=shell;
        range.clone().flat_map(move |y| {
            (-shell..=shell).filter_map(move |z| {
                (x.abs() == shell || y.abs() == shell || z.abs() == shell).then_some([
                    home[0] + x,
                    home[1] + y,
                    home[2] + z,
                ])
            })
        })
    })
}

/// The cells of side `cell` that the box from `low` to `high` touches.
fn cells_between(
    low: Vector3<f32>,
    high: Vector3<f32>,
    cell: f32,
) -> impl Iterator<Item = [i32; 3]> {
    let [lx, ly, lz] = [0, 1, 2].map(|i| (low[i] / cell).floor() as i32);
    let [hx, hy, hz] = [0, 1, 2].map(|i| (high[i] / cell).floor() as i32);
    (lx..=hx).flat_map(move |x| (ly..=hy).flat_map(move |y| (lz..=hz).map(move |z| [x, y, z])))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A unit cube's twelve triangles, its low corner at the origin.
    fn cube() -> Vec<Triangle> {
        let corner =
            |i: usize| Point3::new((i & 1) as f32, ((i >> 1) & 1) as f32, ((i >> 2) & 1) as f32);
        let quads = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        quads
            .iter()
            .flat_map(|q| {
                let [a, b, c, d] = q.map(corner);
                [Triangle::new(a, b, c), Triangle::new(a, c, d)]
            })
            .collect()
    }

    const SKEW: Vector3<f32> = Vector3::new(0.53, 0.71, 0.46);

    #[test]
    fn a_ray_from_inside_a_cube_crosses_it_once() {
        let bins = TriangleBins::new(cube());
        assert_eq!(bins.crossings(Point3::new(0.3, 0.4, 0.6), SKEW), 1);
        assert_eq!(bins.crossings(Point3::new(0.3, 0.4, 0.6), -SKEW), 1);
    }

    #[test]
    fn a_ray_from_outside_crosses_a_cube_twice_or_misses_it() {
        let bins = TriangleBins::new(cube());
        assert_eq!(bins.crossings(Point3::new(-0.2, -0.3, -0.1), SKEW), 2);
        assert_eq!(bins.crossings(Point3::new(-0.2, -0.3, -0.1), -SKEW), 0);
        assert_eq!(bins.crossings(Point3::new(5.0, 0.5, 0.5), Vector3::y()), 0);
    }

    #[test]
    fn a_point_is_as_far_from_a_cube_as_from_its_nearest_face() {
        let bins = TriangleBins::new(cube());
        let far = bins.distance(Vector3::new(0.5, 1.75, 0.5), f32::INFINITY, 0.0);
        assert!((far - 0.75).abs() < 1e-6, "{far}");
        let within = bins.distance(Vector3::new(0.5, 0.9, 0.5), f32::INFINITY, 0.0);
        assert!((within - 0.1).abs() < 1e-6, "{within}");
    }
}
