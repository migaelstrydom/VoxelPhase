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

/// Holds terrain changes back for a reader that follows them some frames
/// later, and gathers those made meanwhile into one.
#[derive(Debug, Clone)]
pub struct TrailingChange {
    /// Frames the reader follows a change behind.
    lag: u32,
    held: TerrainChange,
    /// Frames the oldest change held has waited.
    waited: u32,
}

impl TrailingChange {
    pub fn new(lag: u32) -> Self {
        Self {
            lag,
            held: TerrainChange::default(),
            waited: 0,
        }
    }

    /// Whether a change is held that the reader has yet to follow.
    pub fn is_behind(&self) -> bool {
        !self.held.is_empty()
    }

    /// Take in the frame's `latest` change; returns what the reader is to
    /// follow this frame, if anything.
    pub fn follow(&mut self, latest: TerrainChange) -> Option<TerrainChange> {
        if !self.held.is_empty() {
            self.waited += 1;
        }
        self.held.merge(latest);
        if self.held.is_empty() || self.waited < self.lag {
            return None;
        }
        self.waited = 0;
        Some(std::mem::take(&mut self.held))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::terrain::ChunkCoord;

    fn change(x: i32) -> TerrainChange {
        TerrainChange {
            chunks: vec![TerrainChunkId {
                segment: 0,
                coord: ChunkCoord::new(x, 0, 0),
            }],
            regions: Vec::new(),
        }
    }

    /// A change is followed its lag later, with those made since, and one
    /// made every frame does not put the reader off for good.
    #[test]
    fn a_change_is_followed_its_lag_later() {
        let mut trailing = TrailingChange::new(2);
        assert!(trailing.follow(TerrainChange::default()).is_none());
        let followed: Vec<Option<usize>> = (0..7)
            .map(|x| trailing.follow(change(x)).map(|c| c.chunks.len()))
            .collect();
        assert_eq!(followed, [None, None, Some(3), None, None, Some(3), None]);
        assert!(trailing.follow(TerrainChange::default()).is_none());
        let last = trailing.follow(TerrainChange::default()).unwrap();
        assert_eq!(last.chunks, change(6).chunks);
        assert!(trailing.follow(TerrainChange::default()).is_none());
    }
}
