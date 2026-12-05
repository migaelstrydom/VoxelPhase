//! Trimmed: another shape with the triangles that would never be seen
//! taken out: what of a seed is sunk in its bed, what of a valve's inside
//! is under the flesh, what of a thigh is deep inside the shell holding it.
//!
//! ```text
//!   shape.mesh() ──▶ each triangle kept if enough of its corners pass
//!                    `keep` ──▶ the kept triangles, less the slivers the
//!                    cut leaves (`without_specks`)
//! ```
//!
//! The cut runs along triangle edges.

use std::sync::Arc;

use super::meshing::Shape;
use crate::model::Mesh;
use crate::rendering::vertex::Vertex;

/// Whether a vertex, as its shape made it, is to be kept.
pub type Keep = dyn Fn(&Vertex) -> bool + Send + Sync;

/// A shape less the triangles too few of whose corners it keeps.
#[derive(Clone)]
pub struct Trimmed {
    shape: Arc<dyn Shape>,
    /// How many of a triangle's corners must be kept for it to be, 1 to 3.
    corners: usize,
    keep: Arc<Keep>,
    /// Pieces the cut leaves less than this across, m, are dropped.
    specks: f32,
}

impl Trimmed {
    /// `shape`, keeping each triangle at least `corners` of whose corners
    /// (1 to 3) `keep` holds of.
    pub fn new(
        shape: impl Shape + 'static,
        corners: usize,
        keep: impl Fn(&Vertex) -> bool + Send + Sync + 'static,
    ) -> Self {
        Self {
            shape: Arc::new(shape),
            corners: corners.clamp(1, 3),
            keep: Arc::new(keep),
            specks: 0.0,
        }
    }

    /// Without the pieces the cut leaves less than `least` metres across:
    /// slivers cut off where the cut runs close along a fold.
    pub fn without_specks(mut self, least: f32) -> Self {
        self.specks = least;
        self
    }

    /// `mesh`'s triangles enough of whose corners are kept, and the
    /// vertices they use.
    fn trim(&self, mesh: &Mesh) -> Mesh {
        let kept: Vec<bool> = mesh.vertices.iter().map(|v| (self.keep)(v)).collect();
        let mut trimmed = Mesh::default();
        let mut renumbered = vec![u32::MAX; mesh.vertices.len()];
        for triangle in mesh.indices.chunks_exact(3) {
            let votes = triangle.iter().filter(|&&i| kept[i as usize]).count();
            if votes < self.corners {
                continue;
            }
            for &index in triangle {
                let slot = &mut renumbered[index as usize];
                if *slot == u32::MAX {
                    *slot = trimmed.vertices.len() as u32;
                    trimmed.vertices.push(mesh.vertices[index as usize]);
                }
                trimmed.indices.push(*slot);
            }
        }
        trimmed
    }
}

impl Shape for Trimmed {
    fn mesh(&self) -> Mesh {
        let mesh = self.trim(&self.shape.mesh());
        if self.specks > 0.0 {
            mesh.without_specks(self.specks)
        } else {
            mesh
        }
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector3;

    use super::*;
    use crate::rendering::colour::Colour;
    use crate::shape::{Ellipsoid, Ovoid};

    /// A ball with its bottom cap trimmed off, along its triangles.
    fn capless() -> Trimmed {
        let ball = Ovoid::new(Ellipsoid::ball(0.3, Vector3::zeros()), Colour::WHITE);
        Trimmed::new(ball, 2, |vertex| vertex.pos.y > -0.15)
    }

    #[test]
    fn what_is_not_kept_is_gone() {
        let mesh = capless().mesh();
        assert!(!mesh.indices.is_empty());
        for triangle in mesh.indices.chunks_exact(3) {
            let kept = triangle
                .iter()
                .filter(|&&i| mesh.vertices[i as usize].pos.y > -0.15)
                .count();
            assert!(kept >= 2);
        }
        assert!(mesh
            .indices
            .iter()
            .all(|&i| (i as usize) < mesh.vertices.len()));
    }
}
