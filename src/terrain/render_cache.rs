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
    let (vertices, indices) = weld(
        vertices
            .into_iter()
            .map(|vertex| to_world_vertex(frame, vertex)),
        &indices,
    );
    ChunkRenderData {
        bounds: bounds_of(&vertices),
        vertices,
        indices,
        revision: next_revision(),
    }
}

/// Share the vertices that are the same vertex: `vertices` (one per corner
/// of every triangle, as the mesh octree keeps them, each leaf owning its
/// triangles whole) folded so that corners equal in every attribute, bit
/// for bit, become one, and `indices` moved onto them in the triangles'
/// order. A marching-cubes surface meets about six triangles at a vertex,
/// so this is most of the render copy's size; corners that differ in any
/// attribute (a material's colour where two meet) stay apart, so what is
/// drawn does not change.
fn weld(vertices: impl Iterator<Item = Vertex>, indices: &[u32]) -> (Vec<Vertex>, Vec<u32>) {
    let corners: Vec<Vertex> = vertices.collect();
    let mut shared: Vec<Vertex> = Vec::with_capacity(corners.len() / 4);
    let mut index_of: FxHashMap<VertexBits, u32> = FxHashMap::default();
    index_of.reserve(corners.len() / 4);
    let remap: Vec<u32> = corners
        .iter()
        .map(|corner| {
            *index_of.entry(VertexBits::of(corner)).or_insert_with(|| {
                shared.push(*corner);
                (shared.len() - 1) as u32
            })
        })
        .collect();
    let indices = indices.iter().map(|&i| remap[i as usize]).collect();
    (shared, indices)
}

/// Every attribute of a vertex, as bits: equal exactly when the vertices
/// are, with no tolerance to merge two that draw differently.
#[derive(Debug, PartialEq, Eq, Hash)]
struct VertexBits([u32; 13]);

impl VertexBits {
    fn of(v: &Vertex) -> Self {
        let mut bits = [0; 13];
        let values = v
            .pos
            .iter()
            .chain(v.color.iter())
            .chain(v.tex_coords.iter())
            .chain(v.normal.iter())
            .chain(std::iter::once(&v.ao));
        for (slot, value) in bits.iter_mut().zip(values) {
            *slot = value.to_bits();
        }
        Self(bits)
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

#[cfg(test)]
mod tests {
    use nalgebra::{Vector2, Vector3, Vector4};

    use super::*;

    fn corner(x: f32, z: f32, red: f32) -> Vertex {
        Vertex {
            pos: Vector3::new(x, 0.0, z),
            color: Vector4::new(red, 0.5, 0.5, 1.0),
            tex_coords: Vector2::new(0.0, 1.0),
            normal: Vector3::new(0.0, 1.0, 0.0),
            ao: 1.0,
        }
    }

    /// Two triangles sharing an edge, as the octree keeps them (six corners),
    /// fold to four vertices; a corner that differs in one attribute only
    /// stays apart; and every triangle is the triangle it was.
    #[test]
    fn welding_shares_equal_corners_and_only_those() {
        let corners = vec![
            corner(0.0, 0.0, 0.5),
            corner(1.0, 0.0, 0.5),
            corner(0.0, 1.0, 0.5),
            corner(1.0, 0.0, 0.5),
            corner(1.0, 1.0, 0.5),
            corner(0.0, 1.0, 0.5),
            // Where another material begins: same place, another colour.
            corner(0.0, 1.0, 0.9),
            corner(1.0, 1.0, 0.5),
            corner(0.0, 2.0, 0.5),
        ];
        let indices: Vec<u32> = (0..corners.len() as u32).collect();

        let (shared, welded) = weld(corners.iter().copied(), &indices);

        assert_eq!(shared.len(), 6);
        assert_eq!(welded.len(), indices.len());
        for (&before, &after) in indices.iter().zip(&welded) {
            let (a, b) = (&corners[before as usize], &shared[after as usize]);
            assert_eq!(VertexBits::of(a), VertexBits::of(b));
        }
    }
}
