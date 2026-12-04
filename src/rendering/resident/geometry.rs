use std::sync::{Arc, Weak};

use rustc_hash::FxHashMap;

use crate::core::device::ManagedDevice;
use crate::core::error::EngineResult;
use crate::model::Model;
use crate::rendering::mesh_source::MeshBuffers;
use crate::rendering::resident::arena::{MeshArena, ResidentMesh, UploadTally};
use crate::rendering::resident::chunks::{MeshChunk, ResidentChunk, ResidentChunks};
use crate::rendering::transparency::MeshBounds;

/// One primitive of a resident model.
#[derive(Clone, Copy, Debug)]
pub struct ResidentPrimitive {
    /// Where its mesh sits in the arena.
    pub mesh: ResidentMesh,
    /// Its extent in model space, measured once at upload: a model's
    /// vertices never change, so there is no reason to walk them again on
    /// the frames that sort or cull by it.
    pub bounds: MeshBounds,
}

/// A model's meshes, as long as the model lives.
struct CachedModel {
    /// Tells the cache when the model is gone. Holding it also keeps the
    /// model's allocation from being reused, so the address the entry is keyed
    /// by cannot come to name a different model while the entry exists.
    model: Weak<Model>,
    /// One per primitive, parts in order and each part's primitives in order.
    primitives: Vec<ResidentPrimitive>,
}

/// Geometry that stays on the GPU between frames, uploaded once and drawn
/// from the arena for as long as its owner keeps it.
///
/// ```text
///   Arc<Model> ──first draw──▶ upload each primitive ──▶ CachedModel
///       │                                                   │ every later draw
///       │                                                   ▼
///       └──last Arc dropped──▶ swept at begin_frame ──▶ arena.release
///
///   terrain chunks ──sync(version)──▶ ResidentChunks: upload what changed,
///                                      release what is gone
/// ```
///
/// Models never change in place — a fracture swaps a new `Arc<Model>` onto
/// the entity — so a model's identity is the whole of its cache key. The
/// terrain changes a few chunks at a time, so it is kept chunk by chunk,
/// each chunk keyed by its owner's name for it and replaced when its
/// revision changes.
pub struct ResidentGeometry {
    arena: MeshArena,
    /// Keyed by the model's address.
    models: FxHashMap<usize, CachedModel>,
    /// The level's terrain, the one mesh kept in chunks.
    terrain: ResidentChunks,
    /// The frame being recorded.
    frame: u64,
}

impl ResidentGeometry {
    pub fn new(device: Arc<ManagedDevice>) -> Self {
        Self {
            arena: MeshArena::new(device),
            models: FxHashMap::default(),
            terrain: ResidentChunks::default(),
            frame: 0,
        }
    }

    /// Start frame `frame`: let go of what nothing draws any more, and reuse
    /// what the finished frames have stopped reading. Only after the fence of
    /// the slot being reused is waited on.
    pub fn begin_frame(&mut self, frame: u64) {
        self.frame = frame;
        self.arena.begin_frame(frame);

        let arena = &mut self.arena;
        self.models.retain(|_, cached| {
            let alive = cached.model.strong_count() > 0;
            if !alive {
                cached
                    .primitives
                    .iter()
                    .for_each(|primitive| arena.release(primitive.mesh));
            }
            alive
        });
    }

    /// The buffers of every block of the arena.
    pub fn buffers(&self) -> Vec<MeshBuffers> {
        self.arena.buffers()
    }

    /// A model's primitives, uploading them the first time it is seen.
    pub fn model(&mut self, model: &Arc<Model>) -> EngineResult<&[ResidentPrimitive]> {
        let key = Arc::as_ptr(model) as usize;
        if !self.models.contains_key(&key) {
            let mut primitives = Vec::new();
            for primitive in model.parts().iter().flat_map(|part| &part.primitives) {
                match self.arena.upload(&primitive.vertices, &primitive.indices) {
                    Ok(mesh) => primitives.push(ResidentPrimitive {
                        mesh,
                        bounds: MeshBounds::of(&primitive.vertices),
                    }),
                    Err(e) => {
                        primitives
                            .iter()
                            .for_each(|uploaded| self.arena.release(uploaded.mesh));
                        return Err(e);
                    }
                }
            }
            self.models.insert(
                key,
                CachedModel {
                    model: Arc::downgrade(model),
                    primitives,
                },
            );
        }
        Ok(&self.models[&key].primitives)
    }

    /// Bring the terrain's chunks up to its `version`; `chunks` lists them,
    /// and is only called when the version is not the one held.
    pub fn sync_terrain<'a, I>(
        &mut self,
        version: u64,
        chunks: impl FnOnce() -> I,
    ) -> EngineResult<()>
    where
        I: IntoIterator<Item = MeshChunk<'a>>,
    {
        self.terrain.sync(&mut self.arena, version, chunks)
    }

    /// Let the terrain's chunks go: the level has none.
    pub fn forget_terrain(&mut self) {
        self.terrain.clear(&mut self.arena);
    }

    /// The terrain's chunks, in the order to draw them.
    pub fn terrain_chunks(&self) -> &[ResidentChunk] {
        self.terrain.chunks()
    }

    /// What was uploaded since the last call.
    pub fn take_tally(&mut self) -> UploadTally {
        self.arena.take_tally()
    }
}
