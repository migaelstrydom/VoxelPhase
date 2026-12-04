# Terrain drawn by chunk

Status: done (2026-12-04, branch `terrain-chunk-draws`): steps 1–4 built, step 5 not needed. Intro level, 1080p: GPU 18.0 → 7.4 ms a quiet frame.

The terrain reaches the renderer as one mesh: every chunk's geometry
concatenated into one vertex and one index buffer, uploaded whole whenever any
of it changes and drawn as a single draw. That was fine while levels were
rooms. On the intro level (`levels/intro.level.ron`, 320 m across at 0.5 m
voxels) it is the largest structural cost the frame has. This document
proposes drawing the terrain chunk by chunk, so that every pass can cull it and
an edit uploads only what it changed.

## What was measured

`render_perf` on `intro.level.ron`, 1920×1080, M1 Pro, release, eye at
(-50,13,50) looking at the hub (a gully: little on screen):

| GPU span | ms |
|---|---|
| probes | 9.2 |
| scene | 6.6 |
| shadow | 1.6 |
| rest | 0.6 |
| **total** | **18.0** (budget 16.7) |

With the probe pass off, GPU total is 8.4 ms. A wide view from (-90,40,90)
gives probes 8.4, scene 8.7.

- **The terrain is 1.61 M of the frame's 5.1 M triangles, in one draw.** The
  scene pass draws all 303 draws in every direction; no pass culls the
  terrain, because one draw has nothing to cull by.
- **Every probe face draws the whole terrain.** The terrain is marked
  `InProbes::Everywhere` (`renderer.rs`, `draw_versioned_mesh`), so 6 faces a
  frame draw about 10 M triangles into 32×32 targets. That is the 9 ms.
- **Every edit republishes the whole terrain.** In `terrain_perf` on this
  level `concat` (`TerrainWorld::refresh_caches`) is 51% of a blast's terrain
  update: 9.3 ms mean, 25.6 ms max, for a blast that remeshed 4 chunks. The
  renderer then uploads the whole buffer again: the first blast in
  `render_perf` uploaded 261 MB (that one also grew the buffer) and spent 65
  ms in the render thread's terrain stage.

The other 3.5 M triangles are models (32 cypress crowns and 9 scrolls at ~50k
each, among others), which nothing culls either. Culling models and giving
them detail levels are separate pieces of work; this document is the terrain.

## Why chunks, and not groups of them

The terrain already holds its render geometry by chunk. `Segment` keeps a
`ChunkRenderCache` of world-space `ChunkRenderData`, rebuilt only for the
chunks a remesh touched; `refresh_caches` merely appends those into the level
buffers. `TerrainWorld` already names chunks across the level
(`TerrainChunkId`), lists them (`chunk_ids`), bounds them
(`chunk_world_bounds`), hands out their geometry (`chunk_geometry`) and says
which the last update rebuilt (`rebuilt_chunks`). The meadow already reads the
terrain that way for regrowth.

A chunk is 32 voxels: 16 m at this level's voxel size. So the unit of drawing
is the unit of remeshing: an edit re-uploads exactly the chunks it remeshed
(1–8 a blast, mean 4), no neighbours along with them. A coarser group of
chunks (a tile) would only buy fewer draws. Whether draws cost enough to want
that is measured (steps 2 and 5), not assumed; if they do, the answer is one
indirect multi-draw over the surviving chunks, not a second spatial unit.

Grouping coarser than a chunk will matter for drawing distant terrain at less
detail. That is a later design and sits on top of this one.

## Design

```text
  terrain/                                   rendering/
  ────────                                   ──────────
  Segment::remesh_chunk
     └─▶ ChunkRenderCache ─ ChunkRenderData { vertices, indices,
                                              bounds, revision }
                │
  TerrainWorld::render_chunks()  ──┐
  TerrainWorld::render_version()   │  draw_terrain (one helper, used by the
                                   │  game's RenderSystem and level_viewer)
                                   ▼
                     ResidentChunks<K>::sync(version, pieces)
                        K ─▶ { revision, ResidentMesh, bounds }
                        new / revision changed ─▶ upload
                        no longer listed ──────▶ release
                                   │
                                   ▼  one draw per chunk, each with bounds;
                                   │  each pass decides about each chunk itself
           ┌───────────────────────┼──────────────────────────┐
     scene pass              shadow pass                 probe faces
     ViewVolume ∩ bounds     light box ∩ bounds          far + face ∩ bounds
```

### Terrain side

- **`ChunkRenderData` gains `bounds` and `revision`.**
  - Bounds: the world-space box of the chunk's vertices, measured once when
    its render data is built (which already walks every vertex to lift it
    into world space). A chunk's mesh can reach past its 16 m cube at seams
    (`chunk.rs`), so these are the bounds, not `chunk_world_bounds`; they
    are usually much tighter too, since a ground chunk's mesh fills a few
    metres of its cube's height.
  - Revision: the `render_version` of the update that rebuilt the chunk.
    That version is already unique across every world in the process
    (`next_render_version`), so no new counter is needed, and two revisions
    are equal exactly when the geometry is, across level reloads too.
- **`TerrainWorld::render_chunks()`** iterates every chunk with a mesh as a
  `RenderChunk { id, revision, bounds, vertices, indices }`, in segment order
  and then grid order: the order `refresh_caches` appends in today. Allocated
  chunks with no triangles (solid interiors) are not listed.
- **The concatenated buffers go**: `render_vertices`, `render_indices`, the
  concat in `refresh_caches`, and `Segment::append_render_data`. What else
  `refresh_caches` does stays: the level `bounds` (`union_bounds`) and
  `render_version`, which now means "some chunk changed" and lets every
  reader skip its walk on quiet frames. `has_geometry` asks whether any
  chunk has triangles.
- **The concat stage leaves the timings**: `ConcatTimings` and
  `UpdateTimings::concat`, `TerrainStage::Concat` in `terrain_perf`
  (`stage.rs`, `report.rs`), and the `Terrain/LastUpdate/4 BufferConcat`
  debug-log key (`systems/terrain_update.rs`). The comment on the buffers in
  `world.rs` that calls per-segment draws "the eventual shape" goes with
  them.
- **Every reader of the concatenated buffers moves to `render_chunks()`**:
  - `systems/render.rs` and `level_viewer/viewer.rs` draw through
    `draw_terrain`;
  - `meadow::sow` takes the chunk pieces, as `resow` already does. That must
    plant the same sprigs: step 1 checks that nothing in sowing depends on
    the triangles' order across chunks;
  - `level_viewer/shots.rs`: `content_bounds` and `segment_content_bounds`
    are unions of chunk bounds;
  - the visual_bench scenes that build a segment and draw it
    (`terrain_finish`, `craters`, `voxel_terrain`, `stains`) draw its chunks;
  - `level_check` sums vertex counts;
  - `terrain_perf/fingerprint.rs` hashes the chunks in iteration order,
    rebasing indices as the concatenation did, so the fingerprint stays
    identical. That is how step 1 proves it changed no geometry.

### Renderer side

The renderer does not learn about segments. It mirrors a set of keyed,
revised, bounded meshes:

```rust
/// One piece of a mesh its owner keeps in many pieces.
pub struct MeshChunk<'a, K> {
    pub key: K,          // stable for as long as the piece exists
    pub revision: u64,   // changes whenever the piece's geometry does
    pub bounds: AABB,    // world space
    pub vertices: &'a [Vertex],
    pub indices: &'a [u32],
}

impl<K: Copy + Eq + Hash> ResidentChunks<K> {
    /// Bring the mirror up to `version`: nothing, if it is there already.
    pub fn sync<'a>(&mut self, arena: &mut MeshArena, version: u64,
                    chunks: impl Iterator<Item = MeshChunk<'a, K>>) -> EngineResult<()>;
}
```

The terrain's key is `TerrainChunkId` itself (it is `Copy + Eq + Hash`);
nothing is packed into an integer.

- **Sync compares revisions.** When the version differs from the one last
  synced, it walks every chunk: uploads those that are new or whose revision
  changed, and releases those no longer listed (released ranges wait out the
  frames in flight in the arena, as they do now). This makes the mirror
  stateless: a renderer that missed an update (a tool stepping the world
  several times between frames, a level reload) converges in one walk, with
  no rule that it must see every update. It is also why `rebuilt_chunks`,
  which can name chunks pruned in the same update, is not what drives it. The
  walk is a few hundred map lookups, on frames after an edit only.
- **Residency follows existence, not drawing.** `ResidentGeometry`'s
  versioned meshes are released after `VERSIONED_IDLE_FRAMES` (2) undrawn
  frames, so a chunk out of view would be dropped and uploaded again when it
  came back. Chunks stay resident for as long as the terrain lists them. The
  versioned path has no other user and goes: `VersionedMeshId`,
  `ResidentGeometry::versioned`, `VERSIONED_IDLE_FRAMES`,
  `draw_versioned_mesh`.
- **A level with no terrain clears the mirror**, or the last level's chunks
  would stay resident.
- **Arena blocks.** Chunks are small, so they go into shared blocks (256k
  vertices each); the terrain's ~1 M+ vertices fill several, mixed with
  models. The recorder rebinds vertex and index buffers whenever a draw's
  block differs from the last (`geometry_draw` recorder), so terrain draws
  are recorded sorted by block. Shared blocks are never freed today
  (`drop_spare_dedicated_blocks` frees only dedicated ones); after a reload
  or heavy blasting the arena's footprint is checked (step 2).
- **Each pass decides about each chunk on its own.** `submit_draw` today
  registers a draw with the shadow pass, the probes and the scene in one
  call. A chunk outside the camera's view must still cast shadows and still
  be seen by probes, so the camera cull is not an early return around it:
  the terrain draw hands each pass the chunk with its bounds, and each pass
  culls by its own test. `counters.triangles` counts what the scene pass
  draws.
- **One surface-table entry for all chunks.** `submit_draw` pushes an entry
  per call; the terrain draw pushes one and every chunk refers to it, which
  needs an entry point that takes a surface index rather than parameters.
- **The culling tests:**
  - **Scene**: the chunk's box meets the camera's `ViewVolume` (today used
    only for probe requests and water). `ViewVolume` tests spheres only; it
    gains `contains_box`, or chunks are tested by the sphere around their
    box.
  - **Shadow**: the chunk's box meets the shadow framing's light box. The
    box is an orthographic volume `depth_extent` (160 m) deep and no pipeline
    enables depth clamp, so anything outside it is clipped today: a
    conservative test (the box's 8 corners into light clip space) removes
    only what draws nothing now. `ShadowFraming` has no such test yet;
    `ShadowRenderer::add_caster` takes bounds, optional, so unbounded casters
    keep today's behaviour.
  - **Probes**: terrain chunks become `Reach::Within` casters, culled per
    face by `ProbeCaster::seen_by` (reach, apparent size, face frustum).
    `Reach::Everywhere` and `InProbes::Everywhere` then have no user and go,
    with `ProbeConfig`'s "the terrain is always seen". Terrain is seen out
    to the face's far plane (`ProbeConfig::far`, `Reach::Ground`), objects
    within `reach` (`Reach::Object`): with the objects' 20 m, a probe high
    over lower ground would show sky below the horizon. Step 2 measured a
    terrain reach of 20, 60, 120 and 1000 m: the probe pass cost 0.2–0.4 ms
    at all of them, so no reach of its own was worth adding.

## What it should buy

Estimates, each to be measured at its step:

- **Probes**: a face sees the chunks in its quarter of the sky, perhaps
  tens of thousands of triangles instead of 1.6 M. Most of the 9 ms should
  go.
- **Scene and shadow**: the terrain's share shrinks with what is in view
  (roughly a third to a half for the camera); the shadow map is fitted to the
  view and covers similarly little.
- **Edits**: the 9.3 ms concat goes from the terrain update, and the upload
  shrinks from the whole terrain to the remeshed chunks, about 4 × (tens of
  KB to a few hundred KB).
- **Cost**: draws. 682 terrain chunks on this level before culling, recorded
  into the scene pass, the shadow pass and each probe face that sees them. Unculled, that is ~5000 draws a frame;
  culled, a fraction of it. MoltenVK encodes draws in `vkQueueSubmit` at
  roughly 1–2 µs each, so the count after culling is what decides whether
  draws need batching (step 5).

## Steps

Each step leaves the game working and is measured before the next.

1. **Terrain publishes chunks.** Bounds and revision on `ChunkRenderData`;
   `render_chunks()`; every reader in the list above moved off the
   concatenated buffers; concat, its timings and `append_render_data`
   deleted. `draw_terrain` still assembles one mesh from the chunks, so the
   renderer is unchanged.
   *Check:* `terrain_perf` fingerprint unchanged and its concat stage gone;
   `level_viewer` shots and the visual_bench terrain scenes unchanged; the
   meadow sows the same sprigs (compare the tiles' marks before and after);
   count the intro level's meshed chunks and their triangles.
   *Done.* Fingerprints of `intro`, `test_arena` and `island_sea` unchanged
   after five blasts each; `level_viewer` tiles of `island_sea` (meadow) and
   `shrub_garden` and a blast in `island_sea` identical byte for byte. The
   intro level draws **682 chunks** (`level_check`'s "Drawn chunks"; 842
   allocated), 2.4k triangles each on average. Its 1.61 M triangles have
   4.82 M vertices, three per triangle: the chunk meshes shared no vertices,
   so the terrain was 250 MB of vertices. The render copy now welds corners
   equal bit for bit (`render_cache::weld`; the mesh octree keeps its own
   per-triangle copies): 0.85 M vertices, 44 MB. Shots then differ only in
   isolated pixels on triangle edges (which triangle the GPU gives an edge
   pixel to), and the fingerprints change with it.
2. **Renderer draws chunks, and probes cull them.** `ResidentChunks`, one
   draw per chunk, sorted by block, each pass told about each chunk; probes
   cull terrain by face. Scene and shadow do not cull yet.
   Probe culling comes first because the probes are the largest cost and the
   largest multiplier of draws (six faces a frame).
   *Check:* `render_perf` before and after: same scene triangles; `gpu/probes`
   and a look at the reflective objects;
   the CPU cost *per draw* recorded, from `cpu/scene_draws`, `cpu/probes`,
   `cpu/queue_submit` and the draw counts (MoltenVK encodes in
   `vkQueueSubmit`); blast upload down to the remeshed chunks; the arena's
   footprint after a reload and after a run of blasts.
   *Done.* `render_perf`, intro level, 1080p, gully view, against the first
   profile (one draw, unwelded):

   | | before | after |
   |---|---|---|
   | GPU, quiet frame | 18.0 ms | 7.8 ms |
   | probes | 9.2 | 0.38 |
   | scene | 6.6 | 4.6 |
   | shadow | 1.6–2.2 | 2.4–2.6 |
   | frame wall, quiet | 18.0 | 8.0 |
   | worst blast frame | 145.6 | 28.3 |
   | upload, blast | 261.6 MB | 4.5 MB |

   Most of the probes' and scene's saving is the welding (5.7× fewer
   vertices to shade) and each face drawing only the chunks before it.
   Draws went from 303 to 984 at no measurable CPU cost (`queue_submit`
   0.74 → 0.80 ms, `cpu/terrain` 0.013 ms); the shadow pass, now 978
   casters for 297, is the one that got slower, by about half a
   millisecond, which step 4 is for. `level_viewer` shots differ from the
   single draw's only in scattered pixels on triangle edges and chunk
   seams. Not checked: the arena's footprint after a reload.
3. **Camera culls terrain.**
   *Check:* triangles in the gully view against the wide view; snapshots
   from each match step 2's pixel for pixel; a `ViewVolume` unit test with a
   box half outside the view (kept, not culled).
   *Done.* `ViewVolume::contains_box` (the box's corner furthest inside
   each plane). Gully view: 610 draws for 984, 4.27 M scene triangles for
   5.14 M; wide view 730 draws, 4.58 M. `gpu/scene` 4.6 → 4.3 ms in the
   gully: the scene pass is mostly models now. `level_viewer` shots
   identical to step 2's byte for byte; `render_perf` snapshots differ only
   at the animated crosshair, as two runs of the same build do.
4. **Shadow culls by box.**
   *Check:* `gpu/shadow`; snapshots unchanged, including a low sun; a unit
   test of the box test against the framing, with a box just outside and
   one just inside each face of the light box.
   *Done.* `shadow::volume::reaches_light_box` (all eight corners beyond one
   face of the light's clip box), asked by `ShadowRenderer::add_caster` for
   casters with bounds, which so far are the terrain's chunks. Shadow
   casters 978 → 419 (gully) and 386 (wide); `gpu/shadow` 2.60 → 2.28 ms
   and 1.16 → 0.97 ms, timed while another session shared the machine.
   `level_viewer` tiles of the intro level, of the intro level under a 6°
   sun and of `island_sea`, and the gully under the 6° sun, identical byte
   for byte with the cull on and off.
5. **Decide on draw count.** With all three passes culling, multiply the
   per-draw cost from step 2 by the draws actually recorded. Only if that is
   more than about 1 ms does the terrain move to one indirect multi-draw over
   the surviving chunks, or to coarser groups. So far it is not: step 2's
   984 draws cost `queue_submit` 0.06 ms more than 303, and culling has
   since removed most of them.

Unit tests: `ResidentChunks` sync (a new chunk, a changed one, a removed one,
a missed update, a swapped world, an empty world, each converging in one
sync); the culling tests above, each first seen to fail with the test broken.

## Left open

- **The arena after a reload.** Shared blocks are never freed, so a level
  loaded after another keeps the first one's blocks (empty, reused). Not
  measured.
- **Occlusion culling.** From inside the gully most chunks in view are
  hidden behind its walls. The ceiling, measured by leaving terrain out of
  the scene pass altogether: `gpu/scene` 4.27 → 3.26 ms, so about 1 ms in
  that view and less in open ones; Apple's GPUs already skip shading hidden
  fragments, leaving the vertex work. Not worth building for terrain alone.
  If hidden models (behind the same walls) turn out to cost a few ms, the
  simplest fit is horizon culling over chunk columns, at the height each
  column is solid to: CPU-cheap, conservative, and it culls models and
  chunks alike.
- **Moving segments.** Chunk render data is in world space, baked with the
  segment's frame. If a segment's frame can ever move, its chunks are
  rebuilt (new revisions), as today's buffers would be; nothing new.
