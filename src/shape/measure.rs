//! How far one mesh strays from another, measured rather than declared:
//! the check behind every shape's and every sculpture's deviation.
//!
//! ```text
//!   samples of A (vertices, edge and triangle middles) ──▶ nearest triangle of B
//!   samples of B                                       ──▶ nearest triangle of A
//!                                     the farthest of either ──▶ the deviation
//! ```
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
#[cfg(test)]
use crate::model::Detail;
use crate::model::Mesh;

#[cfg(test)]
use super::meshing::Shape;

/// The farthest any point of `a` lies from `b`, or any point of `b` from
/// `a`, m, up to `reach`.
pub fn deviation_between(a: &Mesh, b: &Mesh, reach: f32) -> f32 {
    farthest_from(a, b, reach).max(farthest_from(b, a, reach))
}

/// How far `coarse` strays from `finest`, m, measured: for a shape too
/// freely drawn to bound by a formula.
pub fn measured_deviation(coarse: &Mesh, finest: &Mesh) -> f32 {
    deviation_between(coarse, finest, f32::INFINITY)
}

/// The farthest any sample of `from` lies from `to`, up to `reach`.
///
/// Only the farthest matters, so a sample stops looking once it finds
/// anything nearer than the farthest yet found, shared between threads:
/// most stop in their own cell.
fn farthest_from(from: &Mesh, to: &Mesh, reach: f32) -> f32 {
    let bins = TriangleBins::new(to);
    // A distance's bits order as the distance does, as it is never negative.
    let farthest = AtomicU32::new(0.0f32.to_bits());
    samples(from).par_iter().for_each(|&point| {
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
                Triangle { v0, v1, v2 }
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

    /// How far `point` lies from the nearest triangle, up to `reach`: the
    /// cells round its own looked in shell by shell, until the nearest
    /// found is nearer than any farther shell could be, or no farther than
    /// `enough`, past which the caller does not care how near it is.
    fn distance(&self, point: Vector3<f32>, reach: f32, enough: f32) -> f32 {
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

/// Asserts what every shape owes: at each detail down to its coarsest, its
/// mesh strays from its finest by no more than it declares, comes in as
/// many pieces, and has fewer triangles than at the detail before.
#[cfg(test)]
pub(crate) fn assert_honest(shape: &dyn Shape) {
    let finest = shape.mesh(Detail::FINEST);
    assert!(!finest.indices.is_empty(), "nothing at the finest");
    assert_eq!(shape.deviation(Detail::FINEST), 0.0);
    let pieces = finest.pieces();
    let euler = finest.euler_characteristic();
    let mut triangles = finest.indices.len();
    for detail in shape.coarsest().up_to().skip(1) {
        let mesh = shape.mesh(detail);
        let declared = shape.deviation(detail);
        assert!(
            declared.is_finite(),
            "at {detail:?}: declares {declared} m, which bounds nothing"
        );
        let measured = deviation_between(&mesh, &finest, declared * 2.0 + 1e-3);
        assert!(
            measured <= declared * 1.001 + 1e-6,
            "at {detail:?}: strays {measured} m, declared {declared} m"
        );
        assert_eq!(mesh.pieces(), pieces, "at {detail:?}: comes apart");
        let strays = (mesh.euler_characteristic() - euler).abs();
        assert!(
            strays <= shape.topology_slack(),
            "at {detail:?}: Euler characteristic {} against {euler}: worn through",
            mesh.euler_characteristic()
        );
        assert!(
            mesh.indices.len() < triangles,
            "at {detail:?}: no cheaper than the detail before"
        );
        triangles = mesh.indices.len();
    }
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
        let strays = measured_deviation(&square(0.25), &square(0.0));
        assert!((strays - 0.25).abs() < 1e-5, "{strays}");
    }
}
