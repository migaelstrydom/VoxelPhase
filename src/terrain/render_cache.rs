//! Per-chunk render geometry, kept in world space and handed out chunk by
//! chunk, so publishing a terrain edit costs nothing beyond the chunks it
//! remeshed.
//!
//! ```text
//!   Segment::remesh_chunk ──insert──► ChunkRenderCache ──► Segment::render_chunks
//!         (only dirty chunks)          (one entry per chunk,     ──► TerrainWorld::render_chunks
//!                                        each with a revision)
//! ```
//!
//! Every entry carries a revision, fresh each time the chunk is rebuilt, so a
//! reader that keeps its own copy of a chunk (a renderer keeping it on the GPU)
//! knows whether its copy is current by comparing one number. Revisions come
//! from one counter for the whole process: two are equal exactly when they name
//! the same build of the same chunk, across levels too.

use std::sync::atomic::{AtomicU64, Ordering};

use nalgebra::Point3;
use rustc_hash::FxHashMap;

use super::chunk::ChunkCoord;
use super::frame::SegmentFrame;
use super::mesh_octree::MeshOctree;
use crate::collision::AABB;
use crate::rendering::vertex::Vertex;

/// A revision no earlier one has been: for a rebuilt chunk, and for the
/// terrain as a whole when any of its chunks was rebuilt.
pub fn next_revision() -> u64 {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    NEXT.fetch_add(1, Ordering::Relaxed)
}

/// One chunk's render geometry, already lifted into world space.
#[derive(Clone)]
pub struct ChunkRenderData {
    /// World-space vertices.
    pub vertices: Vec<Vertex>,
    /// Indices into this chunk's own `vertices`.
    pub indices: Vec<u32>,
    /// The world-space box around `vertices`; `None` when the chunk has none.
    /// Measured from the mesh, not the chunk's cell: a chunk's surface can
    /// reach a little past its cell at the seams it owns.
    pub bounds: Option<AABB>,
    /// Fresh each time the chunk is rebuilt (see [`next_revision`]).
    pub revision: u64,
}

impl ChunkRenderData {
    /// Whether the chunk has anything to draw.
    pub fn is_empty(&self) -> bool {
        self.indices.is_empty()
    }
}

/// Collect a chunk's mesh and lift it into world space.
///
/// The frame is baked in at collection time, which is what keeps everything
/// downstream of the terrain in world space.
pub fn build_chunk_render_data(mesh: &MeshOctree, frame: &SegmentFrame) -> ChunkRenderData {
    let (vertices, indices) = mesh.get_render_data();
    let vertices: Vec<Vertex> = vertices
        .into_iter()
        .map(|vertex| to_world_vertex(frame, vertex))
        .collect();
    ChunkRenderData {
        bounds: bounds_of(&vertices),
        vertices,
        indices,
        revision: next_revision(),
    }
}

/// The box around `vertices`, or `None` for none.
fn bounds_of(vertices: &[Vertex]) -> Option<AABB> {
    let first = vertices.first()?;
    let start = Point3::from(first.pos);
    let (min, max) = vertices.iter().fold((start, start), |(min, max), v| {
        let p = Point3::from(v.pos);
        (min.inf(&p), max.sup(&p))
    });
    Some(AABB::new(min, max))
}

/// Chunks' geometry merged into one mesh, in the order given: indices rebased
/// onto the merged vertices. For what draws a small piece of terrain as one
/// mesh (bench scenes, a level's terrain until it is drawn chunk by chunk).
pub fn merge<'a>(chunks: impl IntoIterator<Item = &'a ChunkRenderData>) -> (Vec<Vertex>, Vec<u32>) {
    let (mut vertices, mut indices) = (Vec::new(), Vec::new());
    for chunk in chunks {
        let base = vertices.len() as u32;
        vertices.extend_from_slice(&chunk.vertices);
        indices.extend(chunk.indices.iter().map(|index| index + base));
    }
    (vertices, indices)
}

/// Lift a mesh vertex into world space. Position and normal both rotate; the
/// homogeneous `w` and the shading attributes do not.
fn to_world_vertex(frame: &SegmentFrame, mut vertex: Vertex) -> Vertex {
    let pos = frame.to_world(nalgebra::Point3::new(
        vertex.pos.x,
        vertex.pos.y,
        vertex.pos.z,
    ));
    vertex.pos.x = pos.x;
    vertex.pos.y = pos.y;
    vertex.pos.z = pos.z;
    vertex.normal = frame.rotate_to_world(vertex.normal);
    vertex
}

/// One segment's cached chunk geometry.
#[derive(Default)]
pub struct ChunkRenderCache {
    entries: FxHashMap<ChunkCoord, ChunkRenderData>,
}

impl ChunkRenderCache {
    pub fn new() -> Self {
        Self::default()
    }

    /// Replace a chunk's cached geometry. Called for each remeshed chunk, and
    /// is the only way an entry becomes current again.
    pub fn insert(&mut self, coord: ChunkCoord, data: ChunkRenderData) {
        self.entries.insert(coord, data);
    }

    pub fn get(&self, coord: ChunkCoord) -> Option<&ChunkRenderData> {
        self.entries.get(&coord)
    }

    /// Drop entries for chunks that no longer exist, so pruning a vacant chunk
    /// does not leak its geometry.
    pub fn retain_coords(&mut self, keep: impl Fn(ChunkCoord) -> bool) {
        self.entries.retain(|coord, _| keep(*coord));
    }
}
