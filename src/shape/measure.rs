//! How far one mesh strays from another, measured: what a sculpture's
//! coarser levels are judged by.
//!
//! ```text
//!   samples of A (vertices, edge and triangle middles) ──▶ nearest triangle of B
//!   samples of B                                       ──▶ nearest triangle of A
//!                                     the farthest of either ──▶ the deviation
//! ```
//!
//! After a change to what it answers, raise `baked::VERSION`.
//!
//! The triangles searched are binned in a grid of cells about the size of
//! their edges, and each sample looks outward from its own cell, shell by
//! shell, until no farther shell could hold anything nearer: a far sample
//! costs only itself.

use std::sync::atomic::{AtomicU32, Ordering};

use nalgebra::{Point3, Vector3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;

use crate::collision::sphere_triangle::closest_point_on_triangle;
use crate::collision::triangle::Triangle;
use crate::model::Mesh;

/// How near a point is as good as on a mesh, in the cells it is binned in,
/// which are about two triangles wide.
const ON_IT: f32 = 0.05;

/// The farthest any point of `a` lies from `b`, or any point of `b` from
/// `a`, m, up to `reach`.
pub fn deviation_between(a: &Mesh, b: &Mesh, reach: f32) -> f32 {
    let (a_from_b, b_from_a) = rayon::join(
        || farthest(&samples(a), &TriangleBins::new(b), reach),
        || farthest(&samples(b), &TriangleBins::new(a), reach),
    );
    a_from_b.max(b_from_a)
}

/// A mesh made ready to measure others against, binned and sampled once:
/// a sculpture's finest, which each of its coarser levels is measured
/// against in turn.
pub struct MeasuredAgainst {
    bins: TriangleBins,
    samples: Vec<Vector3<f32>>,
}

impl MeasuredAgainst {
    pub fn new(mesh: &Mesh) -> Self {
        let (bins, samples) = rayon::join(|| TriangleBins::new(mesh), || samples(mesh));
        Self { bins, samples }
    }

    /// The nearest of this mesh to `point`, or what is as good as on it:
    /// which of its triangles, counted as its indices have them, and where.
    pub fn nearest(&self, point: Vector3<f32>) -> Option<(usize, Vector3<f32>)> {
        let on_it = self.bins.cell * ON_IT;
        self.bins.nearest(point, f32::INFINITY, on_it).1
    }

    /// How far `other` strays from this mesh, m: the farthest any point of
    /// either lies from the other.
    pub fn deviation_of(&self, other: &Mesh) -> f32 {
        let (other_from_this, this_from_other) = rayon::join(
            || farthest(&samples(other), &self.bins, f32::INFINITY),
            || farthest(&self.samples, &TriangleBins::new(other), f32::INFINITY),
        );
        other_from_this.max(this_from_other)
    }
}

/// The farthest any of `samples` lies from the triangles in `bins`, up to
/// `reach`.
///
/// Only the farthest matters, so a sample stops looking once it finds
/// anything nearer than the farthest yet found, shared between threads:
/// most stop in their own cell.
fn farthest(samples: &[Vector3<f32>], bins: &TriangleBins, reach: f32) -> f32 {
    // A distance's bits order as the distance does, as it is never negative.
    let farthest = AtomicU32::new(0.0f32.to_bits());
    samples.par_iter().for_each(|&point| {
        let enough = f32::from_bits(farthest.load(Ordering::Relaxed));
        let distance = bins.distance(point, reach, enough);
        if distance > enough {
            farthest.fetch_max(distance.to_bits(), Ordering::Relaxed);
        }
    });
    f32::from_bits(farthest.into_inner())
}

/// Every vertex of `mesh`, and the middle of every edge and triangle.
fn samples(mesh: &Mesh) -> Vec<Vector3<f32>> {
    let mut points: Vec<Vector3<f32>> = mesh.vertices.iter().map(|v| v.pos).collect();
    for triangle in mesh.indices.chunks_exact(3) {
        let [a, b, c] = [0, 1, 2].map(|i| mesh.vertices[triangle[i] as usize].pos);
        points.extend([
            (a + b) * 0.5,
            (b + c) * 0.5,
            (c + a) * 0.5,
            (a + b + c) / 3.0,
        ]);
    }
    points
}

/// A mesh's triangles binned by the cells of a grid their bounds touch.
struct TriangleBins {
    triangles: Vec<Triangle>,
    cell: f32,
    bins: FxHashMap<[i32; 3], Vec<u32>>,
    /// The corners of the box round every triangle.
    low: Vector3<f32>,
    high: Vector3<f32>,
}

impl TriangleBins {
    /// Cells twice as wide as its triangles' mean edge, so a cell holds a
    /// few triangles and a long one lies in several.
    fn new(mesh: &Mesh) -> Self {
        let triangles: Vec<Triangle> = mesh
            .indices
            .chunks_exact(3)
            .map(|t| {
                let [v0, v1, v2] =
                    [0, 1, 2].map(|i| Point3::from(mesh.vertices[t[i] as usize].pos));
                Triangle::new(v0, v1, v2)
            })
            .collect();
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

    /// How far `point` lies from the nearest triangle, up to `reach`, or
    /// some triangle no farther than `enough`.
    fn distance(&self, point: Vector3<f32>, reach: f32, enough: f32) -> f32 {
        self.nearest(point, reach, enough).0
    }

    /// How far `point` lies from the nearest triangle, up to `reach`, with
    /// that triangle and where on it: the cells round its own looked in
    /// shell by shell, until the nearest found is nearer than any farther
    /// shell could be, or no farther than `enough`, past which the caller
    /// does not care how near it is.
    fn nearest(
        &self,
        point: Vector3<f32>,
        reach: f32,
        enough: f32,
    ) -> (f32, Option<(usize, Vector3<f32>)>) {
        let mut nearest = (reach, None);
        if self.triangles.is_empty() {
            return nearest;
        }
        let home = [0, 1, 2].map(|i| (point[i] / self.cell).floor() as i32);
        // No shell past the one that takes in every triangle.
        let outside = (point - point.sup(&self.low).inf(&self.high)).norm();
        let span = ((self.high - self.low).max() + outside) / self.cell;
        // Counted in floats, as an unbounded reach is infinitely many cells.
        let last = span.min(reach / self.cell).ceil() as i32 + 1;
        for shell in 0..=last {
            for key in shell_cells(home, shell) {
                for &index in self.bins.get(&key).into_iter().flatten() {
                    let closest =
                        closest_point_on_triangle(point.into(), &self.triangles[index as usize])
                            .coords;
                    let distance = (closest - point).norm();
                    if distance < nearest.0 {
                        nearest = (distance, Some((index as usize, closest)));
                    }
                }
            }
            // Anything in a farther shell is at least this far.
            if nearest.0 <= enough.max(shell as f32 * self.cell) {
                break;
            }
        }
        nearest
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
    use nalgebra::Vector2;

    use super::*;
    use crate::rendering::vertex::Vertex;

    fn square(height: f32) -> Mesh {
        let vertex = |x: f32, z: f32| Vertex {
            pos: Vector3::new(x, height, z),
            color: nalgebra::Vector4::repeat(1.0),
            tex_coords: Vector2::zeros(),
            normal: Vector3::y(),
            ao: 1.0,
        };
        Mesh::new(
            vec![
                vertex(0.0, 0.0),
                vertex(1.0, 0.0),
                vertex(1.0, 1.0),
                vertex(0.0, 1.0),
            ],
            vec![0, 2, 1, 0, 3, 2],
        )
    }

    #[test]
    fn two_parallel_squares_are_as_far_apart_as_their_gap() {
        let measured = deviation_between(&square(0.0), &square(0.01), 0.1);
        assert!((measured - 0.01).abs() < 1e-6, "{measured}");
    }

    #[test]
    fn what_lies_beyond_reach_counts_as_reach() {
        assert_eq!(deviation_between(&square(0.0), &square(1.0), 0.1), 0.1);
    }

    #[test]
    fn an_unbounded_measure_finds_how_far_a_mesh_lies() {
        let strays = MeasuredAgainst::new(&square(0.0)).deviation_of(&square(0.25));
        assert!((strays - 0.25).abs() < 1e-5, "{strays}");
    }
}
