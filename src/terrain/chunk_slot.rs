//! One chunk's place in a grid, for editing apart from the rest of it.

use nalgebra::Point3;

use super::chunk::{Chunk, ChunkCoord};
use super::csg::VoxelStore;
use super::voxel::Voxel;
use crate::collision::AABB;

/// A chunk that may not be allocated yet: read as air until something is
/// written, as the grid itself reads.
///
/// Lent out by [`ChunkGrid::edit_chunks`], one to a thread. It holds nothing of
/// its neighbours, so an edit reads and writes only positions in its own chunk.
///
/// [`ChunkGrid::edit_chunks`]: super::chunk_grid::ChunkGrid::edit_chunks
pub struct ChunkSlot {
    coord: ChunkCoord,
    /// Grid-local bounds of the chunk.
    bounds: AABB,
    chunk: Option<Chunk>,
}

impl ChunkSlot {
    pub(super) fn new(coord: ChunkCoord, bounds: AABB, chunk: Option<Chunk>) -> Self {
        Self {
            coord,
            bounds,
            chunk,
        }
    }

    pub fn coord(&self) -> ChunkCoord {
        self.coord
    }

    /// The chunk, allocated empty if it does not exist yet.
    pub fn chunk_or_insert(&mut self) -> &mut Chunk {
        self.chunk
            .get_or_insert_with(|| Chunk::new(self.coord, self.bounds))
    }

    pub(super) fn into_chunk(self) -> Option<Chunk> {
        self.chunk
    }
}

impl VoxelStore for ChunkSlot {
    fn get(&self, local: Point3<f32>) -> Voxel {
        self.chunk
            .as_ref()
            .map_or_else(Voxel::air, |chunk| chunk.voxel_at(local))
    }

    fn set(&mut self, local: Point3<f32>, voxel: Voxel) {
        self.chunk_or_insert().set_voxel(local, voxel);
    }
}
