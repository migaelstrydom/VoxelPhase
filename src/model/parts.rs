//! Models as flat lists of parts, each a set of mesh primitives under its
//! own transform.

use nalgebra::Vector3;
use rustc_hash::FxHashSet;

use crate::rendering::material::MaterialId;
use crate::rendering::vertex::Vertex;

use super::detail::DetailLevel;
use super::transform::Transform;

/// A drawable unit: geometry + material reference.
#[derive(Clone)]
pub struct MeshPrimitive {
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
    pub material: MaterialId,
}

/// A part of a model with its own transform and mesh primitives.
#[derive(Clone)]
pub struct ModelPart {
    /// Local transform relative to model origin.
    pub local_transform: Transform,

    /// The mesh primitives making up this part.
    pub primitives: Vec<MeshPrimitive>,
}

impl MeshPrimitive {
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
    /// own in the same material, leaving the rest. Each keeps only the
    /// vertices its triangles use.
    pub fn split_off(&mut self, take: impl Fn(Vector3<f32>) -> bool) -> MeshPrimitive {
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
    fn gathered(&self, triangles: &[&[u32]]) -> MeshPrimitive {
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
        MeshPrimitive {
            vertices,
            indices,
            material: self.material,
        }
    }
}

impl ModelPart {
    /// Create a new part with default transform.
    pub fn new(primitives: Vec<MeshPrimitive>) -> Self {
        Self {
            local_transform: Transform::default(),
            primitives,
        }
    }
}

/// A complete model composed of multiple parts.
#[derive(Clone)]
pub struct Model {
    /// Flat array of parts.
    pub parts: Vec<ModelPart>,
    /// Coarser stand-ins for it, finest first: empty unless it was made by a
    /// [`super::ModelRecipe`] that can make it coarser.
    pub coarser: Vec<DetailLevel>,
}

impl Model {
    /// Create a model from a list of parts.
    pub fn flat(parts: Vec<ModelPart>) -> Self {
        Self {
            parts,
            coarser: Vec::new(),
        }
    }
}
