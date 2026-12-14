//! How far one mesh strays from another, measured: what a sculpture's
//! coarser levels are judged by.
//!
//! ```text
//!   samples of A (vertices, edge and triangle middles) ──▶ nearest triangle of B
//!   samples of B                                       ──▶ nearest triangle of A
//!                                     the farthest of either ──▶ the deviation
//! ```
//!
//! The triangles searched are binned in a grid
//! ([`TriangleBins`](crate::collision::triangle_bins::TriangleBins)), so a
//! far sample costs only itself.

use std::sync::atomic::{AtomicU32, Ordering};

use nalgebra::{Point3, Vector3};
use rayon::prelude::*;

use crate::collision::triangle::Triangle;
use crate::collision::triangle_bins::TriangleBins;
use crate::model::Mesh;

/// The farthest any point of `a` lies from `b`, or any point of `b` from
/// `a`, m, up to `reach`.
pub fn deviation_between(a: &Mesh, b: &Mesh, reach: f32) -> f32 {
    let (a_from_b, b_from_a) = rayon::join(
        || farthest(&samples(a), &TriangleBins::new(triangles_of(b)), reach),
        || farthest(&samples(b), &TriangleBins::new(triangles_of(a)), reach),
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
        let (bins, samples) =
            rayon::join(|| TriangleBins::new(triangles_of(mesh)), || samples(mesh));
        Self { bins, samples }
    }

    /// How far `other` strays from this mesh, m: the farthest any point of
    /// either lies from the other.
    pub fn deviation_of(&self, other: &Mesh) -> f32 {
        let (other_from_this, this_from_other) = rayon::join(
            || farthest(&samples(other), &self.bins, f32::INFINITY),
            || {
                farthest(
                    &self.samples,
                    &TriangleBins::new(triangles_of(other)),
                    f32::INFINITY,
                )
            },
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

/// `mesh`'s triangles.
fn triangles_of(mesh: &Mesh) -> Vec<Triangle> {
    mesh.indices
        .chunks_exact(3)
        .map(|t| {
            let [v0, v1, v2] = [0, 1, 2].map(|i| Point3::from(mesh.vertices[t[i] as usize].pos));
            Triangle { v0, v1, v2 }
        })
        .collect()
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
