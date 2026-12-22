//! What a terrain update changed, for a reader that follows it later.

use super::world::{TerrainChunkId, TerrainWorld};
use crate::collision::AABB;

/// The chunks and regions one or more updates changed.
#[derive(Debug, Clone, Default)]
pub struct TerrainChange {
    /// The chunks remeshed.
    pub chunks: Vec<TerrainChunkId>,
    /// World-space boxes the surface moved within.
    pub regions: Vec<AABB>,
}

impl TerrainChange {
    /// What `terrain`'s most recent update changed.
    pub fn latest(terrain: &TerrainWorld) -> Self {
        Self {
            chunks: terrain.rebuilt_chunks().to_vec(),
            regions: terrain.changed_regions().to_vec(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.chunks.is_empty()
    }

    /// Take in a `later` change as well.
    pub fn merge(&mut self, later: Self) {
        for chunk in later.chunks {
            if !self.chunks.contains(&chunk) {
                self.chunks.push(chunk);
            }
        }
        self.regions.extend(later.regions);
    }
}
