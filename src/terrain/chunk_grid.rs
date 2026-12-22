//! A sparse lattice of voxel chunks in a single coordinate frame.
//!
//! `ChunkGrid` is the voxel-storage half of the terrain: it owns the chunks,
//! converts between grid-local positions and chunk coordinates, and allocates
//! chunks on demand so cost is proportional to what was written rather than to
//! any declared world extent.
//!
//! ```text
//!    grid-local position  ──floor(p / extent)──▶  ChunkCoord  ──map──▶  Chunk
//!                         ◀──── chunk_bounds ────
//! ```
//!
//! # Coordinate frames
//!
//! Everything in this module is **grid-local** — the grid has no idea where it
//! sits in the world. Placement belongs to the owning [`Segment`], which carries
//! a [`SegmentFrame`] and converts at every query boundary. That split is what
//! lets the same grid contents be placed anywhere without changing: generation
//! never sees a world coordinate, so moving a segment cannot move its terrain.
//!
//! [`Segment`]: super::segment::Segment
//! [`SegmentFrame`]: super::frame::SegmentFrame

use std::sync::Arc;

use nalgebra::{Point3, Vector3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;

use super::chunk::{Chunk, ChunkCoord, CHUNK_VOXELS};
use super::chunk_slot::ChunkSlot;
use super::csg::VoxelStore;
use super::moss::MossPlan;
use super::voxel::Voxel;
use super::voxel_block::{VoxelBlock, VoxelSource};
use crate::collision::AABB;

/// A sparse grid of fixed-size voxel chunks sharing one coordinate frame and
/// one voxel resolution.
pub struct ChunkGrid {
    /// Allocated chunks, keyed by lattice coordinate. Absent means all-air.
    chunks: FxHashMap<ChunkCoord, Chunk>,

    /// Edge length of one voxel, in world units.
    voxel_size: f32,

    /// Where its stone bears moss.
    moss: Arc<MossPlan>,
}

impl ChunkGrid {
    /// Create an empty grid at the given voxel resolution.
    pub fn new(voxel_size: f32) -> Self {
        assert!(voxel_size > 0.0, "voxel_size must be positive");
        Self {
            chunks: FxHashMap::default(),
            voxel_size,
            moss: Arc::default(),
        }
    }

    /// Have moss grow by `plan`, from the next time the ground is meshed.
    pub fn grow_moss(&mut self, plan: MossPlan) {
        self.moss = Arc::new(plan);
    }

    /// Where its stone bears moss.
    pub(super) fn moss(&self) -> &Arc<MossPlan> {
        &self.moss
    }

    // === Resolution ===

    /// Edge length of one voxel, in world units.
    pub fn voxel_size(&self) -> f32 {
        self.voxel_size
    }

    /// Edge length of one chunk, in world units.
    pub fn chunk_extent(&self) -> f32 {
        CHUNK_VOXELS as f32 * self.voxel_size
    }

    // === Coordinate conversion ===

    /// The chunk containing a grid-local position.
    ///
    /// Uses a floor, so negative coordinates land in the chunk below zero rather
    /// than being truncated toward it: local `-0.5` with a 32 m extent is chunk
    /// `-1`, not chunk `0`.
    pub fn coord_at(&self, local: Point3<f32>) -> ChunkCoord {
        let extent = self.chunk_extent();
        ChunkCoord::new(
            (local.x / extent).floor() as i32,
            (local.y / extent).floor() as i32,
            (local.z / extent).floor() as i32,
        )
    }

    /// Grid-local bounds of a chunk coordinate.
    pub fn chunk_bounds(&self, coord: ChunkCoord) -> AABB {
        let extent = self.chunk_extent();
        let min = Point3::new(
            coord.x as f32 * extent,
            coord.y as f32 * extent,
            coord.z as f32 * extent,
        );
        AABB::new(min, min + Vector3::new(extent, extent, extent))
    }

    /// Grid-local position of a chunk's minimum corner, in voxel lattice indices.
    ///
    /// Sample index `i` on an axis denotes local position `i * voxel_size`.
    pub fn first_sample(&self, coord: ChunkCoord) -> [i32; 3] {
        let n = CHUNK_VOXELS as i32;
        [coord.x * n, coord.y * n, coord.z * n]
    }

    /// Inclusive range of chunk coordinates whose bounds intersect a grid-local
    /// AABB, as `(min, max)`.
    pub fn coord_range(&self, local: &AABB) -> (ChunkCoord, ChunkCoord) {
        (self.coord_at(local.min), self.coord_at(local.max))
    }

    /// Iterate the chunk coordinates whose bounds intersect a grid-local AABB.
    pub fn coords_in(&self, local: &AABB) -> impl Iterator<Item = ChunkCoord> {
        let (lo, hi) = self.coord_range(local);
        (lo.x..=hi.x).flat_map(move |x| {
            (lo.y..=hi.y).flat_map(move |y| (lo.z..=hi.z).map(move |z| ChunkCoord::new(x, y, z)))
        })
    }

    // === Voxel access ===

    /// Voxel at a grid-local position. Unallocated space reads as air.
    pub fn get(&self, local: Point3<f32>) -> Voxel {
        match self.chunks.get(&self.coord_at(local)) {
            Some(chunk) => chunk.voxel_at(local),
            None => Voxel::air(),
        }
    }

    /// Bulk-read a whole block of samples, one chunk at a time.
    ///
    /// Each chunk fills only the half-open box it owns. Chunks meet on shared
    /// sample planes, and the half-open split is what `coord_at`'s floor does,
    /// so every sample is written by exactly the chunk `get` would have asked.
    fn fill_block_from_chunks(&self, block: &mut VoxelBlock) {
        let bounds = block.lattice().bounds();
        for coord in self.coords_in(&bounds) {
            let Some(chunk) = self.chunks.get(&coord) else {
                continue;
            };
            let owned = block
                .lattice()
                .indices_in_half_open(&self.chunk_bounds(coord));
            chunk.fill_block(block, &owned);
        }
    }

    /// Write a voxel at a grid-local position, allocating the chunk if needed.
    pub fn set(&mut self, local: Point3<f32>, voxel: Voxel) {
        let coord = self.coord_at(local);
        self.chunk_or_insert(coord).set_voxel(local, voxel);
    }

    // === Chunk access ===

    pub fn chunk(&self, coord: ChunkCoord) -> Option<&Chunk> {
        self.chunks.get(&coord)
    }

    pub fn chunk_mut(&mut self, coord: ChunkCoord) -> Option<&mut Chunk> {
        self.chunks.get_mut(&coord)
    }

    /// Get a chunk, allocating an empty one if it does not exist yet.
    pub fn chunk_or_insert(&mut self, coord: ChunkCoord) -> &mut Chunk {
        let bounds = self.chunk_bounds(coord);
        self.chunks
            .entry(coord)
            .or_insert_with(|| Chunk::new(coord, bounds))
    }

    /// Run `edit` on each of the chunks at `coords`, all distinct, in parallel.
    /// A chunk `edit` writes nothing to is not allocated.
    ///
    /// The result does not depend on how the work was scheduled: an edit sees
    /// its own chunk and nothing else, and the chunks go back in the order of
    /// `coords`.
    pub fn edit_chunks(&mut self, coords: &[ChunkCoord], edit: impl Fn(&mut ChunkSlot) + Sync) {
        let mut slots: Vec<ChunkSlot> = coords
            .iter()
            .map(|&coord| {
                ChunkSlot::new(coord, self.chunk_bounds(coord), self.chunks.remove(&coord))
            })
            .collect();
        slots
            .par_iter_mut()
            .with_max_len(1)
            .for_each(|slot| edit(slot));
        for slot in slots {
            let coord = slot.coord();
            if let Some(chunk) = slot.into_chunk() {
                self.chunks.insert(coord, chunk);
            }
        }
    }

    pub fn chunks(&self) -> impl Iterator<Item = &Chunk> {
        self.chunks.values()
    }

    pub fn chunks_mut(&mut self) -> impl Iterator<Item = &mut Chunk> {
        self.chunks.values_mut()
    }

    /// Number of allocated chunks.
    pub fn chunk_count(&self) -> usize {
        self.chunks.len()
    }

    /// Coordinates of all allocated chunks, sorted for deterministic iteration.
    pub fn coords(&self) -> Vec<ChunkCoord> {
        let mut coords: Vec<ChunkCoord> = self.chunks.keys().copied().collect();
        coords.sort_unstable();
        coords
    }

    /// Coordinates of the chunks waiting to be remeshed, sorted as
    /// [`Self::coords`] sorts them.
    pub fn dirty_coords(&self) -> Vec<ChunkCoord> {
        let mut coords: Vec<ChunkCoord> = self
            .chunks
            .iter()
            .filter(|(_, chunk)| chunk.is_dirty())
            .map(|(coord, _)| *coord)
            .collect();
        coords.sort_unstable();
        coords
    }

    /// Allocate the neighbours that own boundary cells of solid chunks.
    ///
    /// A marching-cubes cell straddling the minimum face of chunk `c` is owned
    /// by `c`'s negative-side neighbour, so without this the closing faces on a
    /// chunk's `-X`/`-Y`/`-Z` seams would simply be missing — most visibly the
    /// underside of the terrain. Only the negative octant is needed: cells on
    /// the *maximum* faces are already owned by `c` itself.
    ///
    /// Neighbours that turn out to contribute nothing are dropped again by
    /// [`Self::prune_vacant`] once meshing has run.
    pub fn allocate_seam_neighbours(&mut self) {
        let solid: Vec<ChunkCoord> = self
            .chunks
            .iter()
            .filter(|(_, chunk)| chunk.has_solid())
            .map(|(coord, _)| *coord)
            .collect();

        for coord in solid {
            for dx in -1..=0 {
                for dy in -1..=0 {
                    for dz in -1..=0 {
                        if (dx, dy, dz) != (0, 0, 0) {
                            self.chunk_or_insert(coord.offset(dx, dy, dz));
                        }
                    }
                }
            }
        }
    }

    /// Drop chunks that hold neither voxel data nor mesh geometry.
    pub fn prune_vacant(&mut self) {
        self.chunks.retain(|_, chunk| !chunk.is_vacant());
    }

    /// Coordinates of the allocated chunks holding at least one solid voxel.
    ///
    /// This is the set Rule 4's contention check compares between segments: the
    /// allocated set includes an empty seam shell reaching a full chunk past the
    /// real content, so checking allocation instead would reject every
    /// legitimately adjacent pair of segments.
    pub fn solid_coords(&self) -> Vec<ChunkCoord> {
        let mut coords: Vec<ChunkCoord> = self
            .chunks
            .iter()
            .filter(|(_, chunk)| chunk.has_solid())
            .map(|(coord, _)| *coord)
            .collect();
        coords.sort_unstable();
        coords
    }

    /// Grid-local union of all allocated chunk bounds.
    ///
    /// Bounds are derived from what is allocated, so they stay tight rather than
    /// reserving space the terrain never filled. Returns `None` for an empty grid.
    pub fn allocated_bounds(&self) -> Option<AABB> {
        self.bounds_of(self.chunks.keys().copied())
    }

    /// Grid-local union of the bounds of the given chunk coordinates.
    pub fn bounds_of(&self, coords: impl IntoIterator<Item = ChunkCoord>) -> Option<AABB> {
        let mut iter = coords.into_iter();
        let first = self.chunk_bounds(iter.next()?);
        Some(iter.fold(first, |acc, coord| {
            let b = self.chunk_bounds(coord);
            AABB::new(
                Point3::new(
                    acc.min.x.min(b.min.x),
                    acc.min.y.min(b.min.y),
                    acc.min.z.min(b.min.z),
                ),
                Point3::new(
                    acc.max.x.max(b.max.x),
                    acc.max.y.max(b.max.y),
                    acc.max.z.max(b.max.z),
                ),
            )
        }))
    }
}

impl VoxelStore for ChunkGrid {
    fn get(&self, local: Point3<f32>) -> Voxel {
        ChunkGrid::get(self, local)
    }

    fn set(&mut self, local: Point3<f32>, voxel: Voxel) {
        ChunkGrid::set(self, local, voxel);
    }
}

impl VoxelSource for ChunkGrid {
    fn fill_block(&self, block: &mut VoxelBlock) {
        self.fill_block_from_chunks(block);
    }

    fn moss_at(&self, local: Point3<f32>) -> f32 {
        self.moss.at(local)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grid(voxel_size: f32) -> ChunkGrid {
        ChunkGrid::new(voxel_size)
    }

    /// The bulk path exists purely for speed, so it has to be indistinguishable
    /// from the per-point one — including on the sample planes where chunks
    /// meet, which is where a half-open/closed mix-up would show up.
    #[test]
    fn bulk_fill_matches_point_queries() {
        use super::super::voxel::VoxelMaterial;
        use super::super::voxel_block::SampleLattice;

        let voxel_size = 0.5;
        let mut g = grid(voxel_size);

        // Straddle the chunk joins at local 0 and 16, and leave one chunk
        // entirely unallocated so the "reads as air" path is covered too.
        let mut material = 0u8;
        let mut local = -2.0;
        while local < 20.0 {
            let mut y = -2.0;
            while y < 20.0 {
                material = material.wrapping_add(1);
                let voxel = if material % 3 == 0 {
                    Voxel::air()
                } else {
                    Voxel::solid(VoxelMaterial::Rock)
                };
                g.set(Point3::new(local, y, local), voxel);
                y += voxel_size;
            }
            local += voxel_size;
        }

        let lattice = SampleLattice::new(Point3::origin(), [-4, -4, -4], voxel_size, [48; 3]);
        let mut block = VoxelBlock::air(lattice);
        g.fill_block(&mut block);

        let [nx, ny, nz] = block.dims();
        for x in 0..nx {
            for y in 0..ny {
                for z in 0..nz {
                    let pos = lattice.position(x, y, z);
                    assert_eq!(
                        block.get(x, y, z),
                        g.get(pos),
                        "sample ({x},{y},{z}) at {pos:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn chunk_extent_is_voxels_times_voxel_size() {
        assert_eq!(grid(1.0).chunk_extent(), 32.0);
        assert_eq!(grid(0.5).chunk_extent(), 16.0);
    }

    /// Every point inside a chunk must map back to that chunk, for negative
    /// coordinates as well as positive ones. Truncation instead of flooring
    /// would collapse chunks -1 and 0 onto each other.
    #[test]
    fn coord_round_trips_including_negatives() {
        let g = grid(1.0);
        for x in -3..=3 {
            for y in -3..=3 {
                for z in -3..=3 {
                    let coord = ChunkCoord::new(x, y, z);
                    let bounds = g.chunk_bounds(coord);

                    assert_eq!(g.coord_at(bounds.center()), coord, "centre of {coord:?}");
                    assert_eq!(g.coord_at(bounds.min), coord, "min corner of {coord:?}");

                    // The maximum corner belongs to the *next* chunk: bounds are
                    // half-open so adjacent chunks never claim the same voxel.
                    assert_eq!(
                        g.coord_at(bounds.max),
                        coord.offset(1, 1, 1),
                        "max corner of {coord:?}"
                    );

                    // Just inside the maximum face is still this chunk.
                    let inside_max = bounds.max - Vector3::repeat(0.001);
                    assert_eq!(g.coord_at(inside_max), coord, "inside max of {coord:?}");
                }
            }
        }
    }

    #[test]
    fn coord_at_floors_across_zero() {
        let g = grid(1.0);
        assert_eq!(g.coord_at(Point3::new(-0.5, 0.0, 0.0)).x, -1);
        assert_eq!(g.coord_at(Point3::new(-32.0, 0.0, 0.0)).x, -1);
        assert_eq!(g.coord_at(Point3::new(-32.5, 0.0, 0.0)).x, -2);
        assert_eq!(g.coord_at(Point3::new(0.0, 0.0, 0.0)).x, 0);
        assert_eq!(g.coord_at(Point3::new(31.9, 0.0, 0.0)).x, 0);
        assert_eq!(g.coord_at(Point3::new(32.0, 0.0, 0.0)).x, 1);
    }

    #[test]
    fn first_sample_is_the_chunk_min_in_voxel_indices() {
        let g = grid(0.5);
        let coord = ChunkCoord::new(-2, 1, 0);
        let [sx, sy, sz] = g.first_sample(coord);
        let bounds = g.chunk_bounds(coord);
        assert_eq!(sx as f32 * g.voxel_size(), bounds.min.x);
        assert_eq!(sy as f32 * g.voxel_size(), bounds.min.y);
        assert_eq!(sz as f32 * g.voxel_size(), bounds.min.z);
    }

    #[test]
    fn coords_in_covers_the_query_box() {
        let g = grid(1.0);
        let aabb = AABB::new(Point3::new(-33.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0));
        let coords: Vec<_> = g.coords_in(&aabb).collect();
        assert_eq!(coords.len(), 3);
        assert!(coords.contains(&ChunkCoord::new(-2, 0, 0)));
        assert!(coords.contains(&ChunkCoord::new(-1, 0, 0)));
        assert!(coords.contains(&ChunkCoord::new(0, 0, 0)));
    }

    #[test]
    fn writes_allocate_only_the_touched_chunk() {
        let mut g = grid(1.0);
        assert_eq!(g.chunk_count(), 0);

        g.set(
            Point3::new(-1.0, -1.0, -1.0),
            Voxel::solid(crate::terrain::voxel::VoxelMaterial::Rock),
        );
        assert_eq!(g.chunk_count(), 1);
        assert!(g.chunk(ChunkCoord::new(-1, -1, -1)).is_some());

        // Reading elsewhere must not allocate.
        assert_eq!(g.get(Point3::new(100.0, 100.0, 100.0)).density, -1.0);
        assert_eq!(g.chunk_count(), 1);
    }

    /// Editing keeps what a chunk held, and allocates only what is written.
    #[test]
    fn editing_chunks_allocates_only_what_is_written() {
        let rock = Voxel::solid(crate::terrain::voxel::VoxelMaterial::Rock);
        let mut g = grid(1.0);
        g.set(Point3::new(1.0, 1.0, 1.0), rock);

        let coords: Vec<_> = (0..3).map(|x| ChunkCoord::new(x, 0, 0)).collect();
        g.edit_chunks(&coords, |slot| {
            if slot.coord().x < 2 {
                let corner = Point3::new(slot.coord().x as f32 * 32.0, 0.0, 0.0);
                assert_eq!(slot.get(corner), Voxel::air());
                slot.set(corner, rock);
            }
        });

        assert_eq!(g.coords(), coords[..2]);
        assert_eq!(g.get(Point3::new(1.0, 1.0, 1.0)), rock);
        assert_eq!(g.get(Point3::new(0.0, 0.0, 0.0)), rock);
        assert_eq!(g.get(Point3::new(32.0, 0.0, 0.0)), rock);
    }

    #[test]
    fn seam_neighbours_are_only_added_on_the_negative_side() {
        let mut g = grid(1.0);
        g.set(
            Point3::new(4.0, 4.0, 4.0),
            Voxel::solid(crate::terrain::voxel::VoxelMaterial::Rock),
        );
        g.allocate_seam_neighbours();

        // The solid chunk plus the seven chunks in its negative octant.
        assert_eq!(g.chunk_count(), 8);
        assert!(g.chunk(ChunkCoord::new(-1, -1, -1)).is_some());
        assert!(g.chunk(ChunkCoord::new(1, 0, 0)).is_none());
    }

    /// The seam shell is allocated but empty, so `solid_coords` must be a
    /// strict subset of `coords` — that difference is the whole reason Rule 4
    /// checks solid ownership rather than allocation.
    #[test]
    fn solid_coords_excludes_the_seam_shell() {
        let mut g = grid(1.0);
        g.set(
            Point3::new(4.0, 4.0, 4.0),
            Voxel::solid(crate::terrain::voxel::VoxelMaterial::Rock),
        );
        g.allocate_seam_neighbours();

        assert_eq!(g.chunk_count(), 8);
        assert_eq!(g.solid_coords(), vec![ChunkCoord::new(0, 0, 0)]);
    }

    #[test]
    fn prune_drops_chunks_with_no_content() {
        let mut g = grid(1.0);
        g.set(
            Point3::new(4.0, 4.0, 4.0),
            Voxel::solid(crate::terrain::voxel::VoxelMaterial::Rock),
        );
        g.allocate_seam_neighbours();
        g.prune_vacant();
        assert_eq!(g.chunk_count(), 1);
    }
}
