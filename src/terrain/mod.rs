//! Terrain system with destructible voxel-based terrain.
//!
//! This module provides:
//! - Sparse Voxel Octree (SVO) for voxel storage within a chunk
//! - Marching Cubes mesh generation for smooth rendering
//! - Adaptive Mesh Octree for efficient rendering and collision queries
//! - Segments: independently placed chunk grids with their own frame,
//!   resolution and named anchors
//! - TerrainWorld: the engine-facing, world-space view across all segments
//! - Procedural terrain generation

mod adjacency;
mod anchor;
pub mod ao;
pub mod blast;
mod change;
mod chunk;
mod chunk_grid;
mod chunk_rebuild;
mod chunk_slot;
mod csg;
mod excavation;
pub mod field;
pub use csg::SURFACE_BAND;
mod fragment;
mod fragment_mesh;
mod frame;
pub mod generation;
mod ground_spot;
mod landform;
pub use landform::Swell;
mod marching_cubes;
pub mod massif;
mod mesh_octree;
mod moss;
mod occupancy;
mod render_cache;
mod segment;
mod segment_adjacency;
mod split_race;
pub mod surface;
pub(crate) mod svo;
pub mod traversal;
mod underside;
mod voxel;
mod voxel_block;
mod world;

pub use adjacency::{AdjacencyMap, AdjacencyTimings, DefectiveEdge, TriangleNeighbors};
pub use anchor::{mate, outward, Anchor};
pub use change::{TerrainChange, TrailingChange};
pub use chunk::{ChunkCoord, CHUNK_VOXELS};
pub use chunk_grid::ChunkGrid;
pub use chunk_rebuild::ChunkBuildTimings;
pub use excavation::{Dug, Excavation};
pub use fragment::{Fragment, SplitFragment, BEARING_DENSITY};
pub use fragment_mesh::FragmentMesh;
pub use frame::{SegmentFrame, YAW_STEP_DEGREES};
pub use ground_spot::GroundSpot;
pub use moss::{MossPatch, MossPlan};
pub use occupancy::{Occupancy, Sample};
pub use render_cache::{merge, ChunkRenderData};
pub use segment::{Detonation, DetonationTimings, Segment, SegmentState};
pub use segment_adjacency::SegmentAdjacency;
pub use world::{Blasted, Carve, TerrainChunkId, TerrainWorld, UpdateTimings};

// Voxel types for terrain modification
pub use blast::BlastConfig;
pub use voxel::VoxelMaterial;

pub use generation::generate_terrain;
