//! The terrain's chunks merged into one mesh, for a renderer that still draws
//! the terrain as a single mesh: remerged only when a chunk has changed.

use super::render_cache::merge;
use super::world::TerrainWorld;
use crate::rendering::vertex::Vertex;

/// The terrain as one mesh, as of the render version it was last merged at.
#[derive(Default)]
pub struct MergedTerrain {
    /// The `render_version` merged; `None` before the first merge.
    version: Option<u64>,
    vertices: Vec<Vertex>,
    indices: Vec<u32>,
}

impl MergedTerrain {
    /// `terrain` as one mesh, merging it again only if it changed since the
    /// last call.
    pub fn of(&mut self, terrain: &TerrainWorld) -> (&[Vertex], &[u32]) {
        if self.version != Some(terrain.render_version()) {
            (self.vertices, self.indices) = merge(terrain.render_chunks().map(|(_, chunk)| chunk));
            self.version = Some(terrain.render_version());
        }
        (&self.vertices, &self.indices)
    }
}
