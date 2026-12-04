//! How far one mesh strays from another, measured rather than declared:
//! the check behind every shape's and every sculpture's deviation.
//!
//! ```text
//!   samples of A (vertices, edge and triangle middles) ──▶ nearest triangle of B
//!   samples of B                                       ──▶ nearest triangle of A
//!                                     the farthest of either ──▶ the deviation
//! ```
//!
//! The triangles searched are binned in a grid, and only those within
//! `reach` of a sample are looked at: anything farther counts as `reach`.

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
/// freely drawn to bound by a formula, whose meshes are cheap. `estimate`
/// is where to start looking; the reach doubles until the measure falls
/// inside it.
pub fn measured_deviation(coarse: &Mesh, finest: &Mesh, estimate: f32) -> f32 {
    let mut reach = estimate.max(1e-4) * 2.0;
    loop {
        let measured = deviation_between(coarse, finest, reach);
        if measured < reach {
            return measured;
        }
        reach *= 2.0;
    }
}

/// The farthest any sample of `from` lies from `to`, up to `reach`.
fn farthest_from(from: &Mesh, to: &Mesh, reach: f32) -> f32 {
    let bins = TriangleBins::new(to, reach);
    samples(from)
        .par_iter()
        .map(|&point| bins.distance(point, reach))
        .reduce(|| 0.0, f32::max)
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
}

impl TriangleBins {
    /// Cells at least `reach` wide, and no narrower than a quarter of the
    /// longest edge, so a big flat face fills few of them.
    fn new(mesh: &Mesh, reach: f32) -> Self {
        let triangles: Vec<Triangle> = mesh
            .indices
            .chunks_exact(3)
            .map(|t| {
                let [v0, v1, v2] =
                    [0, 1, 2].map(|i| Point3::from(mesh.vertices[t[i] as usize].pos));
                Triangle { v0, v1, v2 }
            })
            .collect();
        let longest = triangles
            .iter()
            .flat_map(|t| {
                [
                    (t.v1 - t.v0).norm(),
                    (t.v2 - t.v1).norm(),
                    (t.v0 - t.v2).norm(),
                ]
            })
            .fold(0.0f32, f32::max);
        let cell = reach.max(longest * 0.25).max(1e-6);
        let mut bins: FxHashMap<[i32; 3], Vec<u32>> = FxHashMap::default();
        for (index, t) in triangles.iter().enumerate() {
            let low = t.v0.coords.inf(&t.v1.coords).inf(&t.v2.coords);
            let high = t.v0.coords.sup(&t.v1.coords).sup(&t.v2.coords);
            for key in cells_between(low, high, cell) {
                bins.entry(key).or_default().push(index as u32);
            }
        }
        Self {
            triangles,
            cell,
            bins,
        }
    }

    /// How far `point` lies from the nearest triangle, up to `reach`.
    fn distance(&self, point: Vector3<f32>, reach: f32) -> f32 {
        let around = Vector3::repeat(reach);
        let mut nearest = reach;
        for key in cells_between(point - around, point + around, self.cell) {
            for &index in self.bins.get(&key).into_iter().flatten() {
                let closest =
                    closest_point_on_triangle(point.into(), &self.triangles[index as usize]);
                nearest = nearest.min((closest.coords - point).norm());
            }
        }
        nearest
    }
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
}
