//! A mesh, and every operation on one: joining, splitting, re-shading, and
//! the checks that say whether it holds together.

use std::collections::HashMap;

use nalgebra::Vector3;
use rustc_hash::FxHashSet;
use serde::{Deserialize, Serialize};

use crate::rendering::vertex::Vertex;

/// Grid that vertices sharing a position are welded on when normals are
/// rebuilt, m: a sphere's seam and poles repeat vertices.
const WELD_GRID: f32 = 1e-5;

/// Triangles over vertices, in no material: what a shape makes, before a
/// model puts it in one.
#[derive(Clone, Default, Serialize, Deserialize)]
pub struct Mesh {
    pub vertices: Vec<Vertex>,
    /// Three to a triangle, wound counter-clockwise seen from outside.
    pub indices: Vec<u32>,
}

impl Mesh {
    pub fn new(vertices: Vec<Vertex>, indices: Vec<u32>) -> Self {
        Self { vertices, indices }
    }

    /// Add `more`'s triangles to its own.
    pub fn append(&mut self, more: Mesh) {
        let first = self.vertices.len() as u32;
        self.vertices.extend(more.vertices);
        self.indices
            .extend(more.indices.into_iter().map(|index| index + first));
    }

    /// Rebuild its normals from its triangles, after its vertices have
    /// moved by less than turns a face over: each the area-weighted sum of
    /// the faces round it, summed across vertices that share a position, so
    /// a seam does not show.
    pub fn rebuild_normals(&mut self) {
        let key = |p: Vector3<f32>| {
            (
                (p.x / WELD_GRID).round() as i64,
                (p.y / WELD_GRID).round() as i64,
                (p.z / WELD_GRID).round() as i64,
            )
        };
        let mut sums: HashMap<(i64, i64, i64), Vector3<f32>> = HashMap::new();
        for triangle in self.indices.chunks_exact(3) {
            let [a, b, c] = [0, 1, 2].map(|i| self.vertices[triangle[i] as usize].pos);
            let face = (b - a).cross(&(c - a));
            for p in [a, b, c] {
                *sums.entry(key(p)).or_insert_with(Vector3::zeros) += face;
            }
        }
        for vertex in &mut self.vertices {
            if let Some(sum) = sums
                .get(&key(vertex.pos))
                .and_then(|s| s.try_normalize(1e-12))
            {
                // The outward side is whichever the normal before faced:
                // generators wind their triangles either way.
                vertex.normal = if sum.dot(&vertex.normal) < 0.0 {
                    -sum
                } else {
                    sum
                };
            }
        }
    }

    /// How many pieces its triangles make: sets that share no vertex with
    /// one another.
    pub fn pieces(&self) -> usize {
        let mut parent: Vec<u32> = (0..self.vertices.len() as u32).collect();
        fn root(parent: &mut [u32], mut v: u32) -> u32 {
            while parent[v as usize] != v {
                parent[v as usize] = parent[parent[v as usize] as usize];
                v = parent[v as usize];
            }
            v
        }
        for triangle in self.indices.chunks_exact(3) {
            let first = root(&mut parent, triangle[0]);
            for &corner in &triangle[1..] {
                let other = root(&mut parent, corner);
                parent[other as usize] = first;
            }
        }
        let roots: FxHashSet<u32> = self.indices.iter().map(|&v| root(&mut parent, v)).collect();
        roots.len()
    }

    /// Without the pieces whose bounds are less than `least` metres across
    /// (corner to corner): specks a surface cut from a grid leaves where a
    /// form is thinner than its cells, which no coarser grid can hold.
    /// Their vertices stay, unused.
    pub fn without_specks(mut self, least: f32) -> Self {
        let mut parent: Vec<u32> = (0..self.vertices.len() as u32).collect();
        fn root(parent: &mut [u32], mut v: u32) -> u32 {
            while parent[v as usize] != v {
                parent[v as usize] = parent[parent[v as usize] as usize];
                v = parent[v as usize];
            }
            v
        }
        for triangle in self.indices.chunks_exact(3) {
            let first = root(&mut parent, triangle[0]);
            for &corner in &triangle[1..] {
                let other = root(&mut parent, corner);
                parent[other as usize] = first;
            }
        }
        let mut bounds: HashMap<u32, (Vector3<f32>, Vector3<f32>)> = HashMap::new();
        for &v in &self.indices {
            let pos = self.vertices[v as usize].pos;
            let (low, high) = bounds.entry(root(&mut parent, v)).or_insert((pos, pos));
            *low = low.inf(&pos);
            *high = high.sup(&pos);
        }
        let kept: Vec<u32> = self
            .indices
            .chunks_exact(3)
            .filter(|triangle| {
                let (low, high) = bounds[&root(&mut parent, triangle[0])];
                (high - low).norm() >= least
            })
            .flatten()
            .copied()
            .collect();
        self.indices = kept;
        self
    }

    /// Vertices less edges plus triangles, counting only the vertices its
    /// triangles use: 2 for each closed surface, less 2 for each hole
    /// through one. A coarser make of the same form that differs from it
    /// has broken apart, merged, or worn through somewhere.
    pub fn euler_characteristic(&self) -> i64 {
        let mut used = vec![false; self.vertices.len()];
        let mut edges = FxHashSet::default();
        for triangle in self.indices.chunks_exact(3) {
            for (a, b) in [(0, 1), (1, 2), (2, 0)] {
                let (a, b) = (triangle[a], triangle[b]);
                used[a as usize] = true;
                edges.insert((a.min(b), a.max(b)));
            }
        }
        let vertices = used.iter().filter(|&&used| used).count() as i64;
        vertices - edges.len() as i64 + (self.indices.len() / 3) as i64
    }

    /// Take out the triangles whose middle `take` picks, as a mesh of their
    /// own, leaving the rest. Each keeps only the vertices its triangles
    /// use.
    pub fn split_off(&mut self, take: impl Fn(Vector3<f32>) -> bool) -> Mesh {
        let (taken, kept): (Vec<&[u32]>, Vec<&[u32]>) =
            self.indices.chunks_exact(3).partition(|triangle| {
                let middle = triangle
                    .iter()
                    .map(|index| self.vertices[*index as usize].pos)
                    .sum::<Vector3<f32>>()
                    / 3.0;
                take(middle)
            });
        let taken = self.gathered(&taken);
        *self = self.gathered(&kept);
        taken
    }

    /// A mesh of just these triangles of this one.
    fn gathered(&self, triangles: &[&[u32]]) -> Mesh {
        let mut renumbered = vec![u32::MAX; self.vertices.len()];
        let mut vertices = Vec::new();
        let mut indices = Vec::with_capacity(triangles.len() * 3);
        for index in triangles.iter().flat_map(|triangle| triangle.iter()) {
            let slot = &mut renumbered[*index as usize];
            if *slot == u32::MAX {
                *slot = vertices.len() as u32;
                vertices.push(self.vertices[*index as usize]);
            }
            indices.push(*slot);
        }
        Mesh::new(vertices, indices)
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{Vector2, Vector4};

    use super::*;

    fn vertex(x: f32, z: f32, normal: Vector3<f32>) -> Vertex {
        Vertex {
            pos: Vector3::new(x, 0.0, z),
            color: Vector4::repeat(1.0),
            tex_coords: Vector2::zeros(),
            normal,
            ao: 1.0,
        }
    }

    #[test]
    fn a_speck_is_dropped_and_a_piece_kept() {
        let up = Vector3::y();
        let mesh = Mesh::new(
            vec![
                vertex(0.0, 0.0, up),
                vertex(1.0, 0.0, up),
                vertex(0.0, 1.0, up),
                vertex(5.0, 0.0, up),
                vertex(5.01, 0.0, up),
                vertex(5.0, 0.01, up),
            ],
            vec![0, 1, 2, 3, 4, 5],
        )
        .without_specks(0.1);
        assert_eq!(mesh.indices, vec![0, 1, 2]);
    }

    /// One triangle of a flat square, its corners with `normal`.
    fn half_square(far: bool, normal: Vector3<f32>) -> Mesh {
        let corners = if far {
            [(1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
        } else {
            [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0)]
        };
        Mesh::new(
            corners.iter().map(|&(x, z)| vertex(x, z, normal)).collect(),
            vec![0, 2, 1],
        )
    }

    #[test]
    fn an_appended_mesh_keeps_its_triangles_on_its_own_vertices() {
        let mut mesh = half_square(false, Vector3::y());
        mesh.append(half_square(true, Vector3::y()));
        assert_eq!(mesh.vertices.len(), 6);
        assert_eq!(mesh.indices, vec![0, 2, 1, 3, 5, 4]);
        assert_eq!(mesh.pieces(), 2);
    }

    #[test]
    fn rebuilt_normals_face_the_way_the_old_ones_did_across_a_seam() {
        let tilted = Vector3::new(0.3, 1.0, 0.0).normalize();
        let mut mesh = half_square(false, tilted);
        mesh.append(half_square(true, tilted));
        mesh.rebuild_normals();
        for vertex in &mesh.vertices {
            assert!((vertex.normal - Vector3::y()).norm() < 1e-6);
        }

        let mut flipped = half_square(false, -Vector3::y());
        flipped.rebuild_normals();
        assert!(flipped
            .vertices
            .iter()
            .all(|vertex| (vertex.normal + Vector3::y()).norm() < 1e-6));
    }
}
