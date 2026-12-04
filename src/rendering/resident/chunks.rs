use rustc_hash::FxHashMap;

use crate::collision::AABB;
use crate::core::error::EngineResult;
use crate::rendering::reflection::BoundingSphere;
use crate::rendering::resident::arena::{MeshArena, ResidentMesh};
use crate::rendering::vertex::Vertex;

/// One piece of a mesh its owner keeps in many pieces, each changing on its
/// own: a terrain chunk.
#[derive(Clone, Copy, Debug)]
pub struct MeshChunk<'a> {
    /// Names the piece for as long as it exists.
    pub key: u128,
    /// Changes whenever the piece's geometry does, and only then.
    pub revision: u64,
    /// The box around its vertices, in world space.
    pub bounds: AABB,
    /// World-space vertices.
    pub vertices: &'a [Vertex],
    /// Indices into `vertices`.
    pub indices: &'a [u32],
}

/// A piece as the GPU holds it.
#[derive(Clone, Copy, Debug)]
pub struct ResidentChunk {
    /// Where its mesh sits.
    pub mesh: ResidentMesh,
    /// The box around it, in world space.
    pub bounds: AABB,
    /// The sphere around that box.
    pub sphere: BoundingSphere,
}

/// Where meshes are written and given back: the arena, or a stand-in.
pub trait MeshStore {
    fn upload(&mut self, vertices: &[Vertex], indices: &[u32]) -> EngineResult<ResidentMesh>;
    fn release(&mut self, mesh: ResidentMesh);
}

impl MeshStore for MeshArena {
    fn upload(&mut self, vertices: &[Vertex], indices: &[u32]) -> EngineResult<ResidentMesh> {
        MeshArena::upload(self, vertices, indices)
    }

    fn release(&mut self, mesh: ResidentMesh) {
        MeshArena::release(self, mesh)
    }
}

/// A piece, as of the revision uploaded.
#[derive(Clone, Copy, Debug)]
struct Held {
    revision: u64,
    chunk: ResidentChunk,
}

/// The GPU's copy of a mesh kept in pieces, brought up to date piece by
/// piece.
///
/// ```text
///   sync(version, pieces) ── version unchanged ──▶ nothing
///        └─ changed: for each piece listed
///             new, or its revision changed ──▶ upload (and release the old)
///           each held piece not listed ─────▶ release
/// ```
///
/// Comparing revisions, rather than replaying what the owner says it
/// rebuilt, makes a sync complete whatever happened since the last one: a
/// reader that missed an update, or a new level's terrain in place of the
/// last, converges in one walk. A piece stays for as long as its owner lists
/// it, drawn or not, so one that leaves the view and comes back is not
/// uploaded again.
#[derive(Default)]
pub struct ResidentChunks {
    /// The owner's version last synced; `None` before the first sync.
    version: Option<u64>,
    held: FxHashMap<u128, Held>,
    /// The held pieces, ordered by the block they sit in, so a run of draws
    /// binds each block's buffers once.
    drawn: Vec<ResidentChunk>,
}

impl ResidentChunks {
    /// Bring the copy up to the owner's `version`, whose pieces `pieces`
    /// lists. `pieces` is only called when the version is not the one held.
    pub fn sync<'a, I>(
        &mut self,
        store: &mut impl MeshStore,
        version: u64,
        pieces: impl FnOnce() -> I,
    ) -> EngineResult<()>
    where
        I: IntoIterator<Item = MeshChunk<'a>>,
    {
        if self.version == Some(version) {
            return Ok(());
        }
        let mut listed: FxHashMap<u128, Held> = FxHashMap::default();
        listed.reserve(self.held.len());
        for piece in pieces() {
            let held = match self.held.remove(&piece.key) {
                Some(held) if held.revision == piece.revision => held,
                stale => {
                    let mesh = store.upload(piece.vertices, piece.indices)?;
                    if let Some(stale) = stale {
                        store.release(stale.chunk.mesh);
                    }
                    Held {
                        revision: piece.revision,
                        chunk: ResidentChunk {
                            mesh,
                            bounds: piece.bounds,
                            sphere: BoundingSphere::around_box(&piece.bounds),
                        },
                    }
                }
            };
            listed.insert(piece.key, held);
        }
        for (_, gone) in self.held.drain() {
            store.release(gone.chunk.mesh);
        }
        self.held = listed;
        self.version = Some(version);

        let mut ordered: Vec<(u128, ResidentChunk)> = self
            .held
            .iter()
            .map(|(&key, held)| (key, held.chunk))
            .collect();
        ordered.sort_unstable_by_key(|(key, chunk)| (chunk.mesh.block(), *key));
        self.drawn = ordered.into_iter().map(|(_, chunk)| chunk).collect();
        Ok(())
    }

    /// Release every piece: the owner is gone.
    pub fn clear(&mut self, store: &mut impl MeshStore) {
        for (_, held) in self.held.drain() {
            store.release(held.chunk.mesh);
        }
        self.drawn.clear();
        self.version = None;
    }

    /// The pieces held, in the order to draw them.
    pub fn chunks(&self) -> &[ResidentChunk] {
        &self.drawn
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Point3;

    use super::*;

    /// Hands out meshes by number and remembers what is out.
    #[derive(Default)]
    struct Store {
        next: u32,
        uploads: usize,
        out: Vec<ResidentMesh>,
    }

    impl MeshStore for Store {
        fn upload(&mut self, _: &[Vertex], indices: &[u32]) -> EngineResult<ResidentMesh> {
            self.next += 1;
            self.uploads += 1;
            let mesh = ResidentMesh::stand_in(self.next, indices.len() as u64);
            self.out.push(mesh);
            Ok(mesh)
        }

        fn release(&mut self, mesh: ResidentMesh) {
            let at = self
                .out
                .iter()
                .position(|m| *m == mesh)
                .expect("released twice");
            self.out.swap_remove(at);
        }
    }

    const INDICES: [u32; 3] = [0, 1, 2];

    fn piece(key: u128, revision: u64) -> MeshChunk<'static> {
        MeshChunk {
            key,
            revision,
            bounds: AABB::new(Point3::origin(), Point3::new(1.0, 1.0, 1.0)),
            vertices: &[],
            indices: &INDICES,
        }
    }

    fn sync(chunks: &mut ResidentChunks, store: &mut Store, version: u64, pieces: &[(u128, u64)]) {
        chunks
            .sync(store, version, || pieces.iter().map(|&(k, r)| piece(k, r)))
            .unwrap();
    }

    #[test]
    fn a_sync_uploads_what_is_new_or_changed_and_releases_what_is_gone() {
        let (mut chunks, mut store) = (ResidentChunks::default(), Store::default());
        sync(&mut chunks, &mut store, 1, &[(1, 10), (2, 20), (3, 30)]);
        assert_eq!(
            (store.uploads, store.out.len(), chunks.chunks().len()),
            (3, 3, 3)
        );

        // 1 kept, 2 rebuilt, 3 gone, 4 new.
        sync(&mut chunks, &mut store, 2, &[(1, 10), (2, 21), (4, 40)]);
        assert_eq!(
            store.uploads, 5,
            "only the rebuilt and the new are uploaded"
        );
        assert_eq!(store.out.len(), 3, "the stale and the gone are released");
        assert_eq!(chunks.chunks().len(), 3);
    }

    #[test]
    fn an_unchanged_version_does_not_look_at_the_pieces() {
        let (mut chunks, mut store) = (ResidentChunks::default(), Store::default());
        sync(&mut chunks, &mut store, 7, &[(1, 10)]);
        chunks
            .sync(&mut store, 7, || -> Vec<MeshChunk> {
                panic!("listed again")
            })
            .unwrap();
        assert_eq!(store.uploads, 1);
    }

    /// Syncs missed in between, or a new owner altogether: one sync brings
    /// the copy to what is listed now.
    #[test]
    fn one_sync_converges_whatever_was_missed() {
        let (mut chunks, mut store) = (ResidentChunks::default(), Store::default());
        sync(&mut chunks, &mut store, 1, &[(1, 10), (2, 20)]);
        sync(&mut chunks, &mut store, 9, &[(5, 90), (6, 91)]);
        assert_eq!(store.out.len(), 2);
        assert_eq!(chunks.chunks().len(), 2);

        sync(&mut chunks, &mut store, 10, &[]);
        assert!(store.out.is_empty() && chunks.chunks().is_empty());

        sync(&mut chunks, &mut store, 11, &[(1, 10)]);
        chunks.clear(&mut store);
        assert!(store.out.is_empty() && chunks.chunks().is_empty());
    }

    #[test]
    fn pieces_are_drawn_block_by_block() {
        let (mut chunks, mut store) = (ResidentChunks::default(), Store::default());
        let pieces: Vec<(u128, u64)> = (0..40).map(|key| (key, 1)).collect();
        sync(&mut chunks, &mut store, 1, &pieces);
        let blocks: Vec<u32> = chunks.chunks().iter().map(|c| c.mesh.block()).collect();
        let mut sorted = blocks.clone();
        sorted.sort_unstable();
        assert_eq!(blocks, sorted);
    }
}
