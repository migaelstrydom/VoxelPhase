//! Meshes to simplify in tests, and what to measure of what is left: its
//! Euler characteristic, its open edges and its pieces, all by position.

use std::collections::HashMap;
use std::f32::consts::{PI, TAU};

use crate::simplify::Mesh;

#[derive(Clone, Debug)]
pub(crate) struct TestMesh {
    pub positions: Vec<[f32; 3]>,
    pub attributes: Vec<f32>,
    pub indices: Vec<u32>,
}

impl TestMesh {
    pub fn new(positions: Vec<[f32; 3]>, indices: Vec<u32>) -> Self {
        Self {
            positions,
            attributes: Vec::new(),
            indices,
        }
    }

    pub fn view(&self) -> Mesh<'_> {
        Mesh {
            positions: &self.positions,
            attributes: &self.attributes,
            indices: &self.indices,
        }
    }

    pub fn with_indices(&self, indices: Vec<u32>) -> Self {
        Self {
            indices,
            ..self.clone()
        }
    }

    /// This and `other` moved by `offset`, as one mesh.
    pub fn beside(&self, other: &Self, offset: [f32; 3]) -> Self {
        let base = self.positions.len() as u32;
        let mut both = self.clone();
        both.positions.extend(
            other
                .positions
                .iter()
                .map(|p| [0, 1, 2].map(|i| p[i] + offset[i])),
        );
        both.attributes.extend(&other.attributes);
        both.indices.extend(other.indices.iter().map(|i| i + base));
        both
    }

    /// How many vertices share their position with another.
    pub fn seam_vertices(&self) -> usize {
        let mut at: HashMap<[u32; 3], usize> = HashMap::new();
        for p in &self.positions {
            *at.entry(p.map(f32::to_bits)).or_default() += 1;
        }
        at.values().filter(|&&n| n > 1).sum()
    }
}

/// A unit square of `n` × `n` quads in x and z, raised by `height(x, z)`,
/// with one attribute, `attribute(x, z)`.
pub(crate) fn grid(
    n: u32,
    height: impl Fn(f32, f32) -> f32,
    attribute: impl Fn(f32, f32) -> f32,
) -> TestMesh {
    let mut mesh = TestMesh::new(Vec::new(), Vec::new());
    for row in 0..=n {
        for column in 0..=n {
            let (x, z) = (column as f32 / n as f32, row as f32 / n as f32);
            mesh.positions.push([x, height(x, z), z]);
            mesh.attributes.push(attribute(x, z));
        }
    }
    for row in 0..n {
        for column in 0..n {
            let a = row * (n + 1) + column;
            let (b, c, d) = (a + 1, a + n + 1, a + n + 2);
            mesh.indices.extend([a, c, b, b, c, d]);
        }
    }
    mesh
}

/// A unit sphere of `segments` round and `rings` from pole to pole, one
/// vertex at each point.
pub(crate) fn sphere(segments: u32, rings: u32) -> TestMesh {
    let mut mesh = TestMesh::new(vec![[0.0, 1.0, 0.0], [0.0, -1.0, 0.0]], Vec::new());
    for ring in 1..rings {
        let polar = PI * ring as f32 / rings as f32;
        for segment in 0..segments {
            let around = TAU * segment as f32 / segments as f32;
            mesh.positions.push([
                polar.sin() * around.cos(),
                polar.cos(),
                polar.sin() * around.sin(),
            ]);
        }
    }
    let at = |ring: u32, segment: u32| 2 + (ring - 1) * segments + segment % segments;
    for segment in 0..segments {
        mesh.indices.extend([0, at(1, segment + 1), at(1, segment)]);
        mesh.indices
            .extend([1, at(rings - 1, segment), at(rings - 1, segment + 1)]);
        for ring in 1..rings - 1 {
            let (a, b) = (at(ring, segment), at(ring, segment + 1));
            let (c, d) = (at(ring + 1, segment), at(ring + 1, segment + 1));
            mesh.indices.extend([a, b, c, b, d, c]);
        }
    }
    mesh
}

/// A unit sphere as [`sphere`], with texture coordinates: its seam's
/// vertices doubled, one with u at zero and one at one.
pub(crate) fn sphere_with_seam(segments: u32, rings: u32) -> TestMesh {
    let mut mesh = TestMesh::new(Vec::new(), Vec::new());
    for ring in 0..=rings {
        let polar = PI * ring as f32 / rings as f32;
        for segment in 0..=segments {
            let around = TAU * (segment % segments) as f32 / segments as f32;
            let pole = ring == 0 || ring == rings;
            mesh.positions.push(if pole {
                [0.0, polar.cos(), 0.0]
            } else {
                [
                    polar.sin() * around.cos(),
                    polar.cos(),
                    polar.sin() * around.sin(),
                ]
            });
            let u = if pole {
                0.5
            } else {
                segment as f32 / segments as f32
            };
            mesh.attributes.extend([u, ring as f32 / rings as f32]);
        }
    }
    let at = |ring: u32, segment: u32| ring * (segments + 1) + segment;
    for ring in 0..rings {
        for segment in 0..segments {
            let (a, b) = (at(ring, segment), at(ring, segment + 1));
            let (c, d) = (at(ring + 1, segment), at(ring + 1, segment + 1));
            if ring > 0 {
                mesh.indices.extend([a, b, c]);
            }
            if ring < rings - 1 {
                mesh.indices.extend([b, d, c]);
            }
        }
    }
    mesh
}

/// A torus about y, of radius 1 round and 0.3 through, `segments` round
/// and `sides` through.
pub(crate) fn torus(segments: u32, sides: u32) -> TestMesh {
    let mut mesh = TestMesh::new(Vec::new(), Vec::new());
    for segment in 0..segments {
        let around = TAU * segment as f32 / segments as f32;
        for side in 0..sides {
            let through = TAU * side as f32 / sides as f32;
            let radius = 1.0 + 0.3 * through.cos();
            mesh.positions.push([
                radius * around.cos(),
                0.3 * through.sin(),
                radius * around.sin(),
            ]);
        }
    }
    let at = |segment: u32, side: u32| (segment % segments) * sides + side % sides;
    for segment in 0..segments {
        for side in 0..sides {
            let (a, b) = (at(segment, side), at(segment + 1, side));
            let (c, d) = (at(segment, side + 1), at(segment + 1, side + 1));
            mesh.indices.extend([a, b, c, b, d, c]);
        }
    }
    mesh
}

/// Each corner's point: vertices at one position are one point.
fn points(mesh: &TestMesh) -> Vec<u32> {
    let mut of: HashMap<[u32; 3], u32> = HashMap::new();
    mesh.indices
        .iter()
        .map(|&i| {
            let next = of.len() as u32;
            *of.entry(mesh.positions[i as usize].map(f32::to_bits))
                .or_insert(next)
        })
        .collect()
}

fn edge_counts(corners: &[u32]) -> HashMap<(u32, u32), u32> {
    let mut counts = HashMap::new();
    for t in corners.chunks_exact(3) {
        for i in 0..3 {
            let (a, b) = (t[i], t[(i + 1) % 3]);
            *counts.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    counts
}

/// Points less edges plus faces, by position.
pub(crate) fn euler(mesh: &TestMesh) -> i64 {
    let corners = points(mesh);
    let vertices = corners.iter().copied().max().map_or(0, |m| m + 1) as i64;
    vertices - edge_counts(&corners).len() as i64 + (corners.len() / 3) as i64
}

/// Edges with one triangle, by position.
pub(crate) fn border_edges(mesh: &TestMesh) -> usize {
    edge_counts(&points(mesh))
        .values()
        .filter(|&&n| n == 1)
        .count()
}

/// How many pieces it is in, joined by position.
pub(crate) fn pieces(mesh: &TestMesh) -> usize {
    let corners = points(mesh);
    let count = corners.iter().copied().max().map_or(0, |m| m + 1) as usize;
    let mut parent: Vec<usize> = (0..count).collect();
    fn root(parent: &mut [usize], mut p: usize) -> usize {
        while parent[p] != p {
            parent[p] = parent[parent[p]];
            p = parent[p];
        }
        p
    }
    for t in corners.chunks_exact(3) {
        for i in 1..3 {
            let (a, b) = (
                root(&mut parent, t[0] as usize),
                root(&mut parent, t[i] as usize),
            );
            parent[a] = b;
        }
    }
    (0..count).filter(|&p| root(&mut parent, p) == p).count()
}
