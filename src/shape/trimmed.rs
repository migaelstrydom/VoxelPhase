//! Trimmed: another shape with the triangles that would never be seen
//! taken out: what of a seed is sunk in its bed, what of a valve's inside
//! is under the flesh, what of a thigh is deep inside the shell holding it.
//!
//! ```text
//!   shape.mesh(detail) ──▶ each triangle kept if enough of its corners
//!                          pass `keep` ──▶ the kept triangles, less the
//!                          slivers the cut leaves (`without_specks`)
//! ```
//!
//! The cut runs along triangle edges, so a coarser level's edge lies up to
//! a triangle away from the finest's: its deviation is measured on its
//! meshes, not declared, and the loops it may open or close are declared
//! (`may_close`).

use std::sync::{Arc, Mutex};

use rustc_hash::FxHashMap;

use super::measure::measured_deviation;
use super::meshing::Shape;
use crate::model::{Detail, Mesh};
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
    /// Pieces the cut leaves less than this across at the finest, m (and
    /// as many times more as a level is coarser), are dropped.
    specks: f32,
    /// Loops its cut may open or close at a coarser level.
    loops: u32,
    /// Its meshes made so far, by detail: each is asked for when it is
    /// made and again when how far it strays is measured.
    made: Arc<Mutex<FxHashMap<Detail, Arc<Mesh>>>>,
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
            loops: 0,
            made: Arc::new(Mutex::new(FxHashMap::default())),
        }
    }

    /// Without the pieces the cut leaves less than `least` metres across
    /// at the finest, and as many times more as a level is coarser:
    /// slivers cut off where the cut runs close along a fold.
    pub fn without_specks(mut self, least: f32) -> Self {
        self.specks = least;
        self
    }

    /// Whose cut may open or close `loops` loops at a coarser level, as it
    /// runs along coarser triangles.
    pub fn may_close(mut self, loops: u32) -> Self {
        self.loops = loops;
        self
    }

    /// Its mesh at `detail`, made once.
    fn made(&self, detail: Detail) -> Arc<Mesh> {
        if let Some(mesh) = self.lock().get(&detail) {
            return mesh.clone();
        }
        let mut mesh = self.trim(&self.shape.mesh(detail));
        if self.specks > 0.0 {
            mesh = mesh.without_specks(self.specks * detail.factor());
        }
        self.lock().entry(detail).or_insert(Arc::new(mesh)).clone()
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, FxHashMap<Detail, Arc<Mesh>>> {
        self.made
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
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
    fn mesh(&self, detail: Detail) -> Mesh {
        (*self.made(detail)).clone()
    }

    fn deviation(&self, detail: Detail) -> f32 {
        if detail == Detail::FINEST {
            return 0.0;
        }
        self.strays(detail, &self.mesh(detail), &self.mesh(Detail::FINEST))
    }

    /// Measured: how far its shape strays, and how far the cut moves as
    /// coarser triangles are kept or dropped whole.
    fn strays(&self, detail: Detail, mesh: &Mesh, finest: &Mesh) -> f32 {
        if detail == Detail::FINEST {
            return 0.0;
        }
        measured_deviation(mesh, finest)
    }

    fn coarsest(&self) -> Detail {
        self.shape.coarsest()
    }

    fn topology_slack(&self) -> i64 {
        self.shape.topology_slack() + 2 * self.loops as i64
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector3;

    use super::*;
    use crate::rendering::colour::Colour;
    use crate::shape::measure::assert_honest;
    use crate::shape::{Ellipsoid, Ovoid};

    /// A ball with its bottom cap trimmed off, along its triangles.
    fn capless() -> Trimmed {
        let ball = Ovoid::new(Ellipsoid::ball(0.3, Vector3::zeros()), Colour::WHITE);
        Trimmed::new(ball, 2, |vertex| vertex.pos.y > -0.15)
    }

    #[test]
    fn what_is_not_kept_is_gone() {
        let mesh = capless().mesh(Detail::FINEST);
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

    #[test]
    fn a_trimmed_ball_is_honest_about_its_levels() {
        assert_honest(&capless());
    }
}
