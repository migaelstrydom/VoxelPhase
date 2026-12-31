//! The engine-facing view of a level's terrain: N independently placed segments.
//!
//! ```text
//!              ┌─────────────────────────────────────┐
//!              │            TerrainWorld             │
//!              │  StaticGeometry + ProbeTarget       │
//!              │  segment broadphase + dispatch      │
//!              │  render geometry, chunk by chunk    │
//!              └──────────────┬──────────────────────┘
//!                             │  world query → per-segment local query
//!              ┌──────────────┼──────────────┐
//!              ▼              ▼              ▼
//!        ┌──────────┐   ┌──────────┐   ┌──────────┐
//!        │ Segment  │   │ Segment  │   │ Segment  │
//!        │ frame    │   │ frame    │   │ frame    │
//!        │ ChunkGrid│   │ ChunkGrid│   │ ChunkGrid│
//!        └──────────┘   └──────────┘   └──────────┘
//! ```
//!
//! **Every method here takes and returns world coordinates**, exactly as the
//! single-grid `TerrainManager` it replaced did. Nothing outside `src/terrain/`
//! needs to know a segment exists: the render system, the water system, the
//! physics bridge and the terrain-anchored spawnables all ask the same
//! world-space questions they always asked, and the fan-out happens here.
//!
//! The broadphase is a linear scan. Segment counts are in the dozens and a
//! spatial index would be premature.

use nalgebra::{Point3, Vector3};
use rustc_hash::FxHashMap;
use std::borrow::Cow;
use std::time::{Duration, Instant};

use super::adjacency::{AdjacencyTimings, DefectiveEdge};
use super::blast::BlastConfig;
use super::chunk::{ChunkCoord, ChunkTriangleRef};
use super::chunk_rebuild::ChunkBuildTimings;
use super::excavation::Excavation;
use super::fragment::Fragment;
use super::render_cache::{next_revision, ChunkRenderData};
use super::segment::{Segment, SegmentRebuild};
use super::surface;
use super::voxel::VoxelMaterial;
use crate::collision::ray_triangle::{first_ray_hit, RayHit};
use crate::collision::{MeshPatch, PatchTriangle, SurfaceId, Triangle, AABB};
use crate::core::error::EngineResult;
use crate::physics::{StaticGeometry, StaticSurface};
use crate::resources::textures::{TextureHandle, TextureManager};
use crate::sensing::{ProbeHit, ProbeTarget};

/// Voxel size reported for a level with no segments, so that callers using it
/// as a step size still get a usable number.
const DEFAULT_VOXEL_SIZE: f32 = 1.0;

/// The way a line leaves a point to count the mesh's crossings: upward, and
/// leaning off every lattice line and plane, so it meets triangles across
/// their faces rather than along their edges or at their corners.
const PARITY_LINE: Vector3<f32> = Vector3::new(0.23, 1.0, 0.11);

/// How close along a ray two triangle hits must be to count as one crossing
/// of the surface, in metres. Hits on the triangles either side of an edge,
/// or round a vertex, land at the same point up to rounding.
const CROSSING_MERGE_DISTANCE: f32 = 1e-4;

/// How many times a ray crosses the surface, given every triangle it hit.
///
/// A ray along an edge or through a vertex hits each triangle there, two to
/// six of them for one crossing, so the raw hit count's parity is luck. Hits
/// at the same point facing the same way are one crossing. Hits at the same
/// point facing opposite ways are a ray grazing the surface: in and out
/// again, two crossings, which leaves the parity alone.
fn surface_crossings(mut hits: Vec<RayHit>, direction: &Vector3<f32>) -> usize {
    hits.sort_by(|a, b| a.t.total_cmp(&b.t));
    let mut crossings: Vec<(f32, bool)> = Vec::with_capacity(hits.len());
    for hit in hits {
        let entering = hit.normal.dot(direction) < 0.0;
        let repeat = crossings
            .iter()
            .rev()
            .take_while(|(t, _)| hit.t - t <= CROSSING_MERGE_DISTANCE)
            .any(|&(_, e)| e == entering);
        if !repeat {
            crossings.push((hit.t, entering));
        }
    }
    crossings.len()
}

/// Axis-aligned neighbour offsets for the 6-neighbour voxel check.
const NEIGHBOR_OFFSETS: [Vector3<f32>; 6] = [
    Vector3::new(1.0, 0.0, 0.0),
    Vector3::new(-1.0, 0.0, 0.0),
    Vector3::new(0.0, 1.0, 0.0),
    Vector3::new(0.0, -1.0, 0.0),
    Vector3::new(0.0, 0.0, 1.0),
    Vector3::new(0.0, 0.0, -1.0),
];

/// Wall-clock breakdown of one `TerrainWorld::update()` that did work, and of
/// the detonations that made it necessary.
///
/// `build`, `commit` and `adjacency` are each O(chunks dirtied), roughly
/// constant as a level grows; they are timed apart because they are different
/// work. `build` runs chunks in parallel; the rest is sequential.
#[derive(Debug, Clone, Copy, Default)]
pub struct UpdateTimings {
    /// How many chunks were remeshed, across all segments.
    pub chunks_dirtied: usize,
    /// Every `detonate` call since the previous update: resolving each blast's
    /// budget and writing the removed voxels. Runs before the update, usually
    /// earlier in the same frame.
    pub detonate: Duration,
    /// Finding what those blasts cut loose and lifting it out of the field.
    pub cut_loose: Duration,
    /// How many fragments those blasts cut loose.
    pub fragments: usize,
    /// Wall clock of building the dirty chunks' replacement meshes, which
    /// runs chunks in parallel.
    pub build: Duration,
    /// CPU time of `build` summed over chunks, split by phase. Not part of the
    /// total: on several threads it adds up to more than `build` took.
    pub build_cpu: ChunkBuildTimings,
    /// Installing the rebuilt chunks, excluding the adjacency patch.
    pub commit: Duration,
    /// Incremental adjacency patching for the remeshed triangles.
    pub adjacency: Duration,
    /// Sub-breakdown of `adjacency`, which these do not add to separately.
    pub adjacency_split: AdjacencyTimings,
    /// Total triangles in the level after the update.
    pub triangles: usize,
}

impl UpdateTimings {
    /// Sum of the measured phases.
    pub fn total(&self) -> Duration {
        self.detonate + self.cut_loose + self.build + self.commit + self.adjacency
    }
}

/// One terrain chunk, named across the whole level: which segment, and which
/// chunk of that segment's grid.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct TerrainChunkId {
    /// Index into [`TerrainWorld::segments`].
    pub segment: u16,
    pub coord: ChunkCoord,
}

impl TerrainChunkId {
    /// The id as one number, for what keys chunks without knowing what a
    /// segment is (the renderer). Every field whole, so two ids share a key
    /// only if they are the same id.
    pub fn key(self) -> u128 {
        let bits = |v: i32| v as u32 as u128;
        (self.segment as u128) << 96
            | bits(self.coord.x) << 64
            | bits(self.coord.y) << 32
            | bits(self.coord.z)
    }
}

/// What one charge did to the terrain.
pub struct Blasted {
    /// The terrain it cut loose, already lifted out of the field.
    pub fragments: Vec<Fragment>,
    /// The solid its crater dug out, across every segment it reached.
    pub excavation: Excavation,
    /// The cut in the voxels, for asking when the surface shows it
    /// ([`TerrainWorld::has_surfaced`]); `None` if nothing was carved.
    pub carve: Option<Carve>,
}

/// A level's terrain: every placed segment, and the queries that span them.
pub struct TerrainWorld {
    /// Placed segments, in declaration order. The first is the placement root.
    segments: Vec<Segment>,

    /// World AABBs of the chunks rebuilt in the most recent `update()` call.
    rebuilt_regions: Vec<AABB>,

    /// The chunks rebuilt in the most recent `update()` call.
    rebuilt_chunks: Vec<TerrainChunkId>,

    /// World boxes the surface can have moved within, from the edits the most
    /// recent `update()` meshed. Far tighter than `rebuilt_regions`: a blast
    /// changes a few metres of ground and rebuilds whole chunks around it.
    changed_regions: Vec<AABB>,

    /// Edits made since the last `update()`, published by it as
    /// `changed_regions`.
    pending_changes: Vec<AABB>,

    /// Changes whenever any chunk's render geometry does, so a reader that
    /// keeps its own copy knows when to look at the chunks again. Drawn from
    /// the chunks' revision counter, so a level loaded after another can never
    /// reuse a version a reader already holds.
    render_version: u64,

    /// Optional noise texture for terrain surface variation.
    texture: Option<TextureHandle>,

    /// World bounds spanning every segment, refreshed on each update.
    bounds: AABB,

    /// Timing breakdown of the most recent `update()` that had work to do.
    /// Retained across idle frames so it can still be read after the event.
    last_update: Option<UpdateTimings>,

    /// What every `detonate` since the last `update()` cost and cut loose,
    /// carried into that update's timings so a blast is reported with the
    /// rebuild it caused.
    pending_detonate: PendingDetonations,

    /// Meshes built by one stage of [`Self::update_in_stages`], for the next
    /// to swap in.
    built: Option<BuiltMeshes>,

    /// Whether the last stage left a carve for this one to mesh.
    left_for_next: bool,

    /// The latest carve in the voxels, and the latest the surface shows.
    carved: Carve,
    surfaced: Carve,
}

/// A cut in the voxels, counted from the first: later ones compare greater.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct Carve(u64);

/// Replacement meshes for every dirty chunk, all built from the voxels of one
/// moment, and what they are to be reported with.
struct BuiltMeshes {
    /// Each segment's, by index; `None` where nothing was dirty.
    segments: Vec<Option<SegmentRebuild>>,
    /// The regions the carves they show changed.
    changes: Vec<AABB>,
    detonations: PendingDetonations,
    /// The latest carve they show.
    shows: Carve,
}

/// Detonations not yet reported by an update.
#[derive(Debug, Clone, Copy, Default)]
struct PendingDetonations {
    carve: Duration,
    cut_loose: Duration,
    fragments: usize,
}

impl TerrainWorld {
    /// Build a terrain world from already-placed segments, meshing them and
    /// generating the procedural noise texture used for surface variation.
    pub fn from_segments(
        segments: Vec<Segment>,
        texture_manager: &TextureManager,
    ) -> EngineResult<Self> {
        let texture = surface::create_surface_texture(texture_manager)?;
        log::info!("Generated terrain surface texture");

        let mut world = Self::unmeshed(segments);
        world.texture = Some(texture);

        let t0 = Instant::now();
        world.update();
        log::info!(
            "initial mesh build: {:?}, {} segments, {} chunks, {} triangles",
            t0.elapsed(),
            world.segments.len(),
            world.chunk_count(),
            world.triangle_count(),
        );

        Ok(world)
    }

    /// Build and mesh a terrain world with no texture, for tools that have no
    /// Vulkan device — `level_check` and offline analysis.
    pub fn from_segments_headless(segments: Vec<Segment>) -> Self {
        let mut world = Self::unmeshed(segments);
        world.update();
        world
    }

    fn unmeshed(segments: Vec<Segment>) -> Self {
        let bounds = union_bounds(&segments);
        Self {
            segments,
            rebuilt_regions: Vec::new(),
            rebuilt_chunks: Vec::new(),
            changed_regions: Vec::new(),
            pending_changes: Vec::new(),
            render_version: next_revision(),
            texture: None,
            bounds,
            last_update: None,
            pending_detonate: PendingDetonations::default(),
            built: None,
            left_for_next: false,
            carved: Carve::default(),
            surfaced: Carve::default(),
        }
    }

    // === Segments ===

    pub fn segments(&self) -> &[Segment] {
        &self.segments
    }

    /// Find a segment by name.
    pub fn segment(&self, name: &str) -> Option<&Segment> {
        self.segments.iter().find(|s| s.name() == name)
    }

    /// Segments whose world bounds intersect a query box.
    fn segments_in<'a>(&'a self, world: &'a AABB) -> impl Iterator<Item = &'a Segment> + 'a {
        self.segments
            .iter()
            .filter(move |s| s.bounds().intersects(world))
    }

    // === Modification ===

    /// Detonate a charge at a world-space point, returning the terrain it cut
    /// loose and what its crater dug out. The fragments are already gone from
    /// the field; a caller with no use for them can drop them.
    ///
    /// Routed to every segment within the charge's maximum reach, so an
    /// explosion straddling a join affects both sides. Each segment resolves the
    /// budget against its own material, which is what lets a charge cut deep
    /// into one segment's sand and barely mark the granite next to it.
    pub fn detonate(&mut self, center: Point3<f32>, config: &BlastConfig) -> Blasted {
        let started = Instant::now();
        let mut blasted = Blasted {
            fragments: Vec::new(),
            excavation: Excavation::default(),
            carve: None,
        };
        let mut cut_loose = Duration::ZERO;
        for segment in &mut self.segments {
            if segment
                .bounds()
                .intersects_sphere(center, config.max_radius)
            {
                if let Some(detonation) = segment.detonate(center, config) {
                    self.pending_changes.push(detonation.surface);
                    let carve = *blasted.carve.get_or_insert(Carve(self.carved.0 + 1));
                    self.carved = carve;
                    cut_loose += detonation.timings.cut_loose;
                    blasted.fragments.extend(detonation.fragments);
                    blasted.excavation.merge(detonation.excavation);
                }
            }
        }
        let pending = &mut self.pending_detonate;
        pending.carve += started.elapsed().saturating_sub(cut_loose);
        pending.cut_loose += cut_loose;
        pending.fragments += blasted.fragments.len();
        blasted
    }

    /// Solid samples standing free across every segment: held up by nothing
    /// and holding up nothing. Reads every segment whole, so it is for tests
    /// and tools, not for a frame. See `Segment::loose_samples`.
    pub fn loose_samples(&self) -> usize {
        self.segments.iter().map(Segment::loose_samples).sum()
    }

    /// Destructible samples drawn paper-thin, across every segment: shelves
    /// and strips. Reads every segment whole: tests and tools only.
    pub fn paper_thin_samples(&self) -> usize {
        self.segments.iter().map(Segment::paper_thin_samples).sum()
    }

    /// Remesh every chunk marked dirty, at once.
    ///
    /// For building a level and for tools. In play this is one slow frame:
    /// see [`Self::update_in_stages`].
    pub fn update(&mut self) {
        self.begin_update();
        if let Some(built) = self.built.take() {
            self.commit(built);
        }
        if let Some(built) = self.build() {
            self.commit(built);
        }
        self.left_for_next = false;
    }

    /// Remesh the chunks marked dirty a stage at a time, for calling once a
    /// frame:
    ///
    /// ```text
    ///   detonate      carved, and nothing more that frame
    ///   next call     new meshes built, unseen
    ///   the one after new meshes swapped in, all at once, and reported
    /// ```
    ///
    /// Until the swap, everything that reads the surface (drawing, physics,
    /// raycasts) sees the ground as it was; what must not meet the old ground
    /// waits for [`Self::has_surfaced`]. A blast that comes while meshes wait
    /// is meshed by the next build. Blasts on every frame cannot hold it off:
    /// a carve is left for the next call once only.
    pub fn update_in_stages(&mut self) {
        self.begin_update();
        if let Some(built) = self.built.take() {
            self.commit(built);
        } else if !self.pending_changes.is_empty() && !self.left_for_next {
            self.left_for_next = true;
        } else {
            self.left_for_next = false;
            self.built = self.build();
        }
    }

    /// Whether the surface shows `carve`: its ground has been remeshed.
    pub fn has_surfaced(&self, carve: Carve) -> bool {
        carve <= self.surfaced
    }

    /// Whether the surface shows every carve there has been.
    pub fn surface_is_current(&self) -> bool {
        self.has_surfaced(self.carved)
    }

    /// Clear what the last update reported, so that readers see nothing on a
    /// frame that changes nothing.
    fn begin_update(&mut self) {
        self.rebuilt_regions.clear();
        self.rebuilt_chunks.clear();
        self.changed_regions.clear();
        for segment in &mut self.segments {
            segment.clear_rebuilt();
        }
    }

    /// Mesh every dirty chunk from the voxels as they are now, changing
    /// nothing that is in use. `None` if there was nothing to do.
    fn build(&mut self) -> Option<BuiltMeshes> {
        let segments: Vec<Option<SegmentRebuild>> =
            self.segments.iter_mut().map(Segment::build).collect();
        segments.iter().any(Option::is_some).then(|| BuiltMeshes {
            segments,
            changes: std::mem::take(&mut self.pending_changes),
            detonations: std::mem::take(&mut self.pending_detonate),
            shows: self.carved,
        })
    }

    /// Swap `built` in, and report it.
    fn commit(&mut self, built: BuiltMeshes) {
        let BuiltMeshes {
            segments,
            changes,
            detonations,
            shows,
        } = built;
        self.changed_regions.extend(changes);
        self.surfaced = shows;

        let mut chunks_dirtied = 0;
        let mut build = Duration::ZERO;
        let mut build_cpu = ChunkBuildTimings::default();
        let mut commit = Duration::ZERO;
        let mut adjacency = AdjacencyTimings::default();
        for (segment, rebuild) in self.segments.iter_mut().zip(segments) {
            if let Some(rebuild) = rebuild {
                let t = segment.commit(rebuild, &mut self.rebuilt_regions);
                chunks_dirtied += t.chunks_dirtied;
                build += t.build;
                build_cpu.add(&t.build_cpu);
                commit += t.commit;
                adjacency.add(&t.adjacency);
            }
        }
        self.rebuilt_chunks = self
            .segments
            .iter()
            .enumerate()
            .flat_map(|(index, segment)| {
                segment
                    .last_rebuilt()
                    .iter()
                    .map(move |&coord| TerrainChunkId {
                        segment: index as u16,
                        coord,
                    })
            })
            .collect();

        self.render_version = next_revision();
        self.bounds = union_bounds(&self.segments);

        let timings = UpdateTimings {
            chunks_dirtied,
            detonate: detonations.carve,
            cut_loose: detonations.cut_loose,
            fragments: detonations.fragments,
            build,
            build_cpu,
            commit,
            adjacency: adjacency.total(),
            adjacency_split: adjacency,
            triangles: self.triangle_count(),
        };
        self.last_update = Some(timings);

        log::debug!(
            "Terrain updated: {} chunks remeshed across {} segments, {} triangles, {:?} build, {:?} commit, {:?} adjacency, {:?} total",
            timings.chunks_dirtied,
            self.segments.len(),
            timings.triangles,
            build,
            commit,
            timings.adjacency,
            timings.total(),
        );
    }

    /// Timing breakdown of the most recent `update()` that had work to do.
    ///
    /// `None` until terrain has been meshed at least once. Retained rather than
    /// cleared on idle frames, so the numbers survive long enough to be read.
    pub fn last_update_timings(&self) -> Option<UpdateTimings> {
        self.last_update
    }

    // === Bounds and resolution ===

    /// World bounds spanning every segment.
    ///
    /// Derived from allocated chunks, so an unfilled region of a segment's
    /// declared extent does not inflate them.
    pub fn bounds(&self) -> &AABB {
        &self.bounds
    }

    /// The finest voxel size in the level.
    ///
    /// Segments each carry their own resolution, so there is no single answer;
    /// the finest is the conservative one for anything that uses it as a step or
    /// a tolerance, which is every caller.
    pub fn voxel_size(&self) -> f32 {
        self.segments
            .iter()
            .map(Segment::voxel_size)
            .reduce(f32::min)
            .unwrap_or(DEFAULT_VOXEL_SIZE)
    }

    /// Voxel size of the segment containing a world position.
    ///
    /// Falls back to the world's finest resolution where no segment claims the
    /// point, which is the conservative answer: a smaller step never merges two
    /// cells into one.
    ///
    /// Anything reasoning about where a *surface* sits relative to its authored
    /// height wants this rather than [`Self::voxel_size`]: both the meshing
    /// tolerances and the surface band are fractions of the local resolution,
    /// and the world's finest is the wrong scale everywhere but the finest
    /// segment.
    pub fn voxel_size_at(&self, world: Point3<f32>) -> f32 {
        self.segments
            .iter()
            .filter(|s| s.bounds().contains_point(world))
            .map(Segment::voxel_size)
            .reduce(f32::max)
            .unwrap_or_else(|| self.voxel_size())
    }

    // === Voxel queries ===

    /// Whether the voxel at a world-space position is solid (density > 0).
    pub fn is_solid_at(&self, x: f32, y: f32, z: f32) -> bool {
        self.density_at(Point3::new(x, y, z)) > 0.0
    }

    /// Highest voxel density any segment reports at a world position.
    ///
    /// Rule 4 forbids segments contending for space, so at most one can answer
    /// solid — but the *search* does not rely on that, only the uniqueness of
    /// the answer does.
    fn density_at(&self, world: Point3<f32>) -> f32 {
        self.segments
            .iter()
            .filter(|s| s.bounds().contains_point(world))
            .map(|s| s.voxel_at(world).density)
            .fold(f32::NEG_INFINITY, f32::max)
    }

    /// Highest solid terrain surface height at a given (x, z) position.
    pub fn approx_surface_height_at(&self, x: f32, z: f32) -> Option<f32> {
        self.surface_heights_at(x, z).into_iter().next()
    }

    /// All solid surface heights in a column, sorted top-to-bottom.
    ///
    /// A surface is detected where density transitions from positive (solid,
    /// below) to negative (air, above). Segments are walked at their own voxel
    /// resolution and the results merged.
    pub fn surface_heights_at(&self, x: f32, z: f32) -> Vec<f32> {
        let mut heights: Vec<f32> = self
            .segments
            .iter()
            .flat_map(|s| s.surface_heights_at(x, z))
            .collect();
        heights.sort_by(|a, b| b.total_cmp(a));
        heights
    }

    /// Regions that were rebuilt in the most recent `update()` call.
    ///
    /// Downstream systems (e.g. WaterSystem) read these to detect terrain
    /// changes and invalidate cached floor levels.
    pub fn dirty_regions(&self) -> &[AABB] {
        &self.rebuilt_regions
    }

    /// The chunks rebuilt in the most recent `update()`: whose geometry, as
    /// returned by [`Self::chunk_geometry`], may differ from before it.
    pub fn rebuilt_chunks(&self) -> &[TerrainChunkId] {
        &self.rebuilt_chunks
    }

    /// Every allocated chunk of every segment.
    pub fn chunk_ids(&self) -> Vec<TerrainChunkId> {
        self.segments
            .iter()
            .enumerate()
            .flat_map(|(index, segment)| {
                segment
                    .chunk_coords()
                    .into_iter()
                    .map(move |coord| TerrainChunkId {
                        segment: index as u16,
                        coord,
                    })
            })
            .collect()
    }

    /// A chunk's world-space bounds.
    pub fn chunk_world_bounds(&self, id: TerrainChunkId) -> Option<AABB> {
        let segment = self.segments.get(id.segment as usize)?;
        Some(segment.chunk_world_bounds(id.coord))
    }

    /// A chunk's triangles in world space, or `None` if it no longer exists.
    pub fn chunk_geometry(&self, id: TerrainChunkId) -> Option<Cow<'_, ChunkRenderData>> {
        self.segments
            .get(id.segment as usize)?
            .chunk_geometry(id.coord)
    }

    /// A chunk's triangles overlapping a world-space box, in world space.
    pub fn chunk_triangles_in(&self, id: TerrainChunkId, world: &AABB) -> Vec<Triangle> {
        self.segments
            .get(id.segment as usize)
            .map(|s| s.chunk_triangles_in(id.coord, world))
            .unwrap_or_default()
    }

    /// World boxes the terrain surface can have moved within in the most
    /// recent `update()`. Empty on a frame with no edits.
    ///
    /// What a system that depends on the *surface* should read: a query
    /// outside these boxes answers as it did before the update.
    pub fn changed_regions(&self) -> &[AABB] {
        &self.changed_regions
    }

    // === Mesh-precise queries ===

    /// Whether a point is inside the terrain mesh.
    ///
    /// Uses a fast-path voxel neighbourhood check: if the point's voxel and all
    /// 6 axis-aligned neighbours agree (all solid or all air), the answer is
    /// immediate. Only near the surface — where marching cubes interpolation
    /// differs from the voxel grid — does this fall back to a ray parity test
    /// against the actual triangle mesh.
    ///
    /// The neighbourhood is stepped at the resolution of the segment the point
    /// is *in*, not the world's finest. `density_at` is a voxel lookup and so is
    /// constant across a cell: stepping a 1 m segment by a 0.5 m neighbour from
    /// another segment can land back in the same cell, agree with itself, and
    /// take the fast path within half a voxel of the surface — reporting solid
    /// up to half a voxel above ground that the mesh puts exactly where it was
    /// authored.
    pub fn is_mesh_solid_at(&self, x: f32, y: f32, z: f32) -> bool {
        let pos = Point3::new(x, y, z);
        let center_solid = self.density_at(pos) > 0.0;

        let vs = self.voxel_size_at(pos);
        let all_agree = NEIGHBOR_OFFSETS.iter().all(|offset| {
            let neighbor = pos + offset * vs;
            (self.density_at(neighbor) > 0.0) == center_solid
        });

        if all_agree {
            return center_solid;
        }

        // Near the surface: count the mesh's crossings on a line out of the
        // world. Segment surfaces are closed and disjoint, so the parity of the
        // total is still the answer across several of them.
        //
        // The line leans off the lattice's. Marching cubes puts every vertex on
        // a lattice edge, so a vertical line from a point on a vertical lattice
        // line meets the mesh only at its vertices, where it touches every
        // triangle of the fan; in rough rock some of them face the other way,
        // and a corner touched reads as a crossing.
        if y >= self.bounds.max.y {
            return false;
        }
        let out = PARITY_LINE.normalize();
        let ray_length = (self.bounds.max.y - y + vs) / out.y;
        let hits = self.ray_cast_all(pos, out, ray_length);
        surface_crossings(hits, &out) % 2 == 1
    }

    /// Highest mesh surface height at a given (x, z) position.
    ///
    /// Casts a vertical ray downward through the triangle mesh, returning the
    /// Y coordinate of the nearest hit. This accounts for marching cubes
    /// interpolation, unlike the voxel-based `approx_surface_height_at`.
    pub fn mesh_surface_height_at(&self, x: f32, z: f32) -> Option<f32> {
        let (origin, length) = self.downward_ray(x, z);
        self.ray_cast_all(origin, Vector3::new(0.0, -1.0, 0.0), length)
            .into_iter()
            .min_by(|a, b| a.t.total_cmp(&b.t))
            .map(|hit| hit.point.y)
    }

    /// All mesh surface heights in a column, sorted top-to-bottom.
    pub fn mesh_surface_heights_at(&self, x: f32, z: f32) -> Vec<f32> {
        let (origin, length) = self.downward_ray(x, z);
        let hits = self.ray_cast_all(origin, Vector3::new(0.0, -1.0, 0.0), length);

        // Filter to surfaces facing upward (normal.y > 0 means top-of-terrain).
        let mut heights: Vec<f32> = hits
            .iter()
            .filter(|h| h.normal.y > 0.0)
            .map(|h| h.point.y)
            .collect();
        heights.sort_by(|a, b| b.total_cmp(a));
        heights
    }

    /// The height of the ground at (x, z) nearest the height `y`: a cavern's
    /// floor for a `y` in the cavern, where the highest is the hill's over it.
    pub fn mesh_surface_height_near(&self, x: f32, y: f32, z: f32) -> Option<f32> {
        self.mesh_surface_heights_at(x, z)
            .into_iter()
            .min_by(|a, b| (a - y).abs().total_cmp(&(b - y).abs()))
    }

    /// The height of the ground a body at `(x, y, z)` is over: in a cavern its
    /// floor, not the hill's top. For a point inside rock, the ground on top
    /// of that rock. `None` where nothing but void is below.
    pub fn mesh_surface_height_under(&self, x: f32, y: f32, z: f32) -> Option<f32> {
        let mut heights = self.mesh_surface_heights_at(x, z).into_iter();
        if self.is_mesh_solid_at(x, y, z) {
            heights.take_while(|height| *height > y).last()
        } else {
            heights.find(|height| *height <= y)
        }
    }

    /// Every mesh surface a vertical line at (x, z) passes through, facing up
    /// or down, in no particular order.
    pub fn mesh_hits_at(&self, x: f32, z: f32) -> Vec<RayHit> {
        let (origin, length) = self.downward_ray(x, z);
        self.ray_cast_all(origin, Vector3::new(0.0, -1.0, 0.0), length)
    }

    /// Origin and length of a downward ray spanning the terrain at (x, z).
    fn downward_ray(&self, x: f32, z: f32) -> (Point3<f32>, f32) {
        let vs = self.voxel_size();
        let origin = Point3::new(x, self.bounds.max.y + vs, z);
        let length = (self.bounds.max.y - self.bounds.min.y) + 2.0 * vs;
        (origin, length)
    }

    /// Cast a ray against every segment it passes through, in world space.
    fn ray_cast_all(
        &self,
        origin: Point3<f32>,
        direction: Vector3<f32>,
        length: f32,
    ) -> Vec<RayHit> {
        let end = origin + direction * length;
        let sweep = AABB::new(
            Point3::new(
                origin.x.min(end.x),
                origin.y.min(end.y),
                origin.z.min(end.z),
            ),
            Point3::new(
                origin.x.max(end.x),
                origin.y.max(end.y),
                origin.z.max(end.z),
            ),
        );

        self.segments_in(&sweep)
            .flat_map(|s| s.ray_cast_all(origin, direction, length))
            .collect()
    }

    // === Rendering data ===

    /// Whether any chunk has anything to draw.
    pub fn has_geometry(&self) -> bool {
        self.render_chunks().next().is_some()
    }

    /// Every chunk with something to draw, with its world-space geometry:
    /// segment by segment, each segment's chunks in lattice order.
    pub fn render_chunks(&self) -> impl Iterator<Item = (TerrainChunkId, &ChunkRenderData)> {
        self.segments
            .iter()
            .enumerate()
            .flat_map(|(index, segment)| {
                segment.render_chunks().map(move |(coord, data)| {
                    let id = TerrainChunkId {
                        segment: index as u16,
                        coord,
                    };
                    (id, data)
                })
            })
    }

    /// Changes whenever any chunk's render geometry does: equal between two
    /// calls exactly when no chunk was rebuilt in between.
    pub fn render_version(&self) -> u64 {
        self.render_version
    }

    /// Get the terrain texture handle, if set.
    pub fn texture(&self) -> Option<&TextureHandle> {
        self.texture.as_ref()
    }

    // === Statistics ===

    /// Number of mesh edges belonging to exactly one triangle.
    ///
    /// A closed surface has none. Terrain is closed wherever it is meshed, so a
    /// non-zero count means either a crack — including one at a chunk seam — or
    /// an ambiguous marching-cubes configuration that failed to close.
    pub fn open_edge_count(&self) -> usize {
        self.segments.iter().map(Segment::open_edge_count).sum()
    }

    /// Every defective edge in the world, tagged with the segment it came from.
    ///
    /// The counterpart to `open_edge_count`: the same defects, located.
    pub fn defective_edges(&self) -> Vec<(&str, DefectiveEdge)> {
        self.segments
            .iter()
            .flat_map(|segment| {
                segment
                    .defective_edges()
                    .into_iter()
                    .map(move |edge| (segment.name(), edge))
            })
            .collect()
    }

    pub fn triangle_count(&self) -> usize {
        self.segments.iter().map(Segment::triangle_count).sum()
    }

    pub fn leaf_count(&self) -> usize {
        self.segments.iter().map(Segment::leaf_count).sum()
    }

    pub fn chunk_count(&self) -> usize {
        self.segments.iter().map(Segment::chunk_count).sum()
    }

    /// Number of allocated chunks holding at least one solid voxel.
    ///
    /// The rest exist only to own the marching-cubes cells that close their
    /// neighbours' minimum faces, so `chunk_count()` on its own overstates how
    /// much content a level has — see `ChunkGrid::allocate_seam_neighbours`.
    pub fn solid_chunk_count(&self) -> usize {
        self.segments.iter().map(Segment::solid_chunk_count).sum()
    }
}

/// World bounds spanning every segment, or a degenerate box at the origin.
fn union_bounds(segments: &[Segment]) -> AABB {
    let mut iter = segments.iter().filter(|s| s.chunk_count() > 0);
    let Some(first) = iter.next() else {
        return AABB::new(Point3::origin(), Point3::origin());
    };
    iter.fold(*first.bounds(), |acc, s| {
        let b = s.bounds();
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
    })
}

/// Largest span, in metres, a collision query may ask for along any axis.
///
/// Every caller of [`TerrainWorld::query_region`] asks for the region around
/// one collider, which is metres across at most even when swept. A query far
/// larger than that does not mean a large object, it means a body whose state
/// has gone wrong — and answering it honestly means gathering every triangle
/// in the level, with its adjacency, every frame. That is how a single runaway
/// piece of debris took a machine down rather than merely looking silly: the
/// physics bug was upstream, but this is where the cost landed.
const MAX_QUERY_SPAN: f32 = 256.0;

/// Whether a query region is one a collider could plausibly have asked for.
fn is_sane_query(aabb: &AABB) -> bool {
    let finite = aabb
        .min
        .coords
        .iter()
        .chain(aabb.max.coords.iter())
        .all(|v| v.is_finite());
    finite && (aabb.max - aabb.min).amax() <= MAX_QUERY_SPAN
}

impl StaticGeometry for TerrainWorld {
    fn edge_rounding_at(&self, point: Point3<f32>) -> f32 {
        self.voxel_size_at(point)
    }

    /// By the field, which on a carved slope may call a point solid that is a
    /// few tenths of a metre above the mesh.
    fn is_inside(&self, point: Point3<f32>) -> bool {
        self.is_mesh_solid_at(point.x, point.y, point.z)
    }

    fn query_region(&self, aabb: &AABB) -> MeshPatch {
        if !admit_query(aabb) {
            return MeshPatch::new(Vec::new());
        }

        // A triangle is identified across the level by its segment plus its
        // in-segment reference; adjacency is per-segment, so both are needed to
        // resolve a neighbour to an index within this patch.
        let mut results: Vec<(
            usize,
            ChunkTriangleRef,
            crate::collision::Triangle,
            VoxelMaterial,
        )> = Vec::new();
        for (index, segment) in self.segments.iter().enumerate() {
            if !segment.bounds().intersects(aabb) {
                continue;
            }
            results.extend(
                segment
                    .query_region(aabb)
                    .into_iter()
                    .map(|(tri_ref, triangle, material)| (index, tri_ref, triangle, material)),
            );
        }

        let ref_to_index: FxHashMap<(usize, ChunkTriangleRef), u32> = results
            .iter()
            .enumerate()
            .map(|(i, (seg, tri_ref, _, _))| ((*seg, *tri_ref), i as u32))
            .collect();

        let triangles = results
            .iter()
            .map(|(seg, tri_ref, triangle, material)| {
                let neighbors = match self.segments[*seg].neighbours(tri_ref) {
                    Some(nbrs) => std::array::from_fn(|edge| {
                        nbrs[edge].and_then(|nbr| ref_to_index.get(&(*seg, nbr)).copied())
                    }),
                    None => [None; 3],
                };
                PatchTriangle {
                    triangle: *triangle,
                    neighbors,
                    surface: material.surface_id(),
                }
            })
            .collect();

        MeshPatch::new(triangles)
    }

    /// Adjacency-free variant: collects triangles straight from the segments,
    /// skipping the `ref_to_index` map and per-triangle neighbour resolution
    /// that `query_region` needs.
    fn query_region_triangles(&self, aabb: &AABB) -> Vec<crate::collision::Triangle> {
        if !admit_query(aabb) {
            return Vec::new();
        }
        let mut triangles = Vec::new();
        for segment in self.segments.iter() {
            if !segment.bounds().intersects(aabb) {
                continue;
            }
            triangles.extend(
                segment
                    .query_region(aabb)
                    .into_iter()
                    .map(|(_, triangle, _)| triangle),
            );
        }
        triangles
    }

    /// Adjacency-free, with each triangle's material: segment by segment,
    /// in the order `query_region` gives them, so a sweep finds the same
    /// first hit either way.
    fn query_region_surfaces(&self, aabb: &AABB) -> Vec<(crate::collision::Triangle, SurfaceId)> {
        if !admit_query(aabb) {
            return Vec::new();
        }
        let mut triangles = Vec::new();
        for segment in self.segments.iter() {
            if !segment.bounds().intersects(aabb) {
                continue;
            }
            triangles.extend(
                segment
                    .query_region(aabb)
                    .into_iter()
                    .map(|(_, triangle, material)| (triangle, material.surface_id())),
            );
        }
        triangles
    }

    fn surface(&self, id: SurfaceId) -> Option<StaticSurface> {
        VoxelMaterial::from_surface_id(id).and_then(|material| material.surface())
    }
}

/// Whether to answer a collision query over `aabb`. A body that has run away
/// asks for the whole level. Refusing costs it its contacts, which for a body
/// already in that state is no loss, and keeps one broken body from being
/// able to exhaust memory.
fn admit_query(aabb: &AABB) -> bool {
    let sane = is_sane_query(aabb);
    if !sane {
        log::error!(
            "Terrain: refusing a collision query spanning {:?} — from {:?} to {:?}",
            aabb.max - aabb.min,
            aabb.min,
            aabb.max,
        );
    }
    sane
}

impl ProbeTarget for TerrainWorld {
    fn raycast(
        &self,
        origin: Point3<f32>,
        direction: Vector3<f32>,
        length: f32,
    ) -> Option<ProbeHit> {
        let end = origin + direction * length;
        let sweep_aabb = AABB::new(origin.inf(&end), origin.sup(&end));
        // A ray needs the triangles alone: the patch's adjacency is for contacts.
        let triangles = self.query_region_triangles(&sweep_aabb);

        first_ray_hit(origin, direction, triangles, length)
            .map(|hit| ProbeHit::along_ray(hit, length))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::level::{TerrainFeature, VolumeFeature};
    use crate::rendering::vertex::Vertex;
    use crate::terrain::chunk::CHUNK_VOXELS;
    use crate::terrain::chunk_grid::ChunkGrid;
    use crate::terrain::csg::union_solid;
    use crate::terrain::frame::SegmentFrame;
    use crate::terrain::merge;
    use crate::terrain::moss::{MossPatch, MossPlan};
    use crate::terrain::voxel::{Voxel, VoxelMaterial};
    use crate::terrain::Anchor;
    use crate::terrain::BlastConfig;
    use crate::terrain_perf::terrain_fingerprint;

    /// Every vertex the terrain draws, chunk after chunk.
    fn render_vertices(world: &TerrainWorld) -> Vec<Vertex> {
        world
            .render_chunks()
            .flat_map(|(_, chunk)| chunk.vertices.iter().copied())
            .collect()
    }

    /// A solid slab from `min` to `max` inclusive, in **segment-local**
    /// coordinates. Authoring locally is the point: the same grid contents get
    /// placed at several frames, which is what relocatability means.
    /// Signed distance to an axis-aligned box, negative inside it.
    fn box_sdf(p: Point3<f32>, min: Point3<f32>, max: Point3<f32>) -> f32 {
        let centre = nalgebra::center(&min, &max);
        let half = (max - min) * 0.5;
        let q = (p - centre).abs() - half;
        q.map(|c| c.max(0.0)).magnitude() + q.max().min(0.0)
    }

    fn slab_grid(voxel_size: f32, min: Point3<f32>, max: Point3<f32>) -> ChunkGrid {
        slab_grid_of(voxel_size, min, max, |_| VoxelMaterial::Rock)
    }

    /// A slab whose material at each sample is `material` of its position.
    fn slab_grid_of(
        voxel_size: f32,
        min: Point3<f32>,
        max: Point3<f32>,
        material: impl Fn(Point3<f32>) -> VoxelMaterial,
    ) -> ChunkGrid {
        let mut grid = ChunkGrid::new(voxel_size);

        // Written through `union_solid`, at its signed distance, and sampled one
        // voxel beyond every face so the samples just outside the slab carry
        // their distance to it too.
        //
        // Filling whole solid voxels instead is the mistake the destruction path
        // used to make in the other direction: a field of saturated densities
        // holds no sub-voxel surface position, and both marching cubes and the
        // occlusion bake read that position. A slab authored that way meshes
        // half a voxel out and bakes as though its flat top were partly
        // enclosed, which is why the occlusion assertions against it used to
        // need such loose floors.
        let mut x = min.x - voxel_size;
        while x <= max.x + voxel_size {
            let mut y = min.y - voxel_size;
            while y <= max.y + voxel_size {
                let mut z = min.z - voxel_size;
                while z <= max.z + voxel_size {
                    let p = Point3::new(x, y, z);
                    union_solid(&mut grid, p, box_sdf(p, min, max), voxel_size, material(p));
                    z += voxel_size;
                }
                y += voxel_size;
            }
            x += voxel_size;
        }
        grid
    }

    fn world_of(frame: SegmentFrame, grid: ChunkGrid) -> TerrainWorld {
        TerrainWorld::from_segments_headless(vec![Segment::new("test", frame, grid, Vec::new())])
    }

    /// A slab spanning the chunk seam at local x = 32, placed at `frame`.
    fn seam_slab(frame: SegmentFrame) -> TerrainWorld {
        world_of(
            frame,
            slab_grid(
                1.0,
                Point3::new(24.0, 0.0, 0.0),
                Point3::new(40.0, 2.0, 8.0),
            ),
        )
    }

    /// Moss is as old as the ground it grows on: a crater is bare, and the
    /// ground about it keeps what it had.
    #[test]
    fn a_crater_is_bare_in_mossy_ground() {
        let mut grid = slab_grid(
            1.0,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(24.0, 8.0, 24.0),
        );
        grid.grow_moss(MossPlan::new(vec![MossPatch {
            outline: vec![(-9.0, -9.0), (40.0, -9.0), (40.0, 40.0), (-9.0, 40.0)],
            feather: 1.0,
            density: 1.0,
        }]));
        let mut world = world_of(SegmentFrame::identity(), grid);
        world.update();
        let bareness = |world: &TerrainWorld| -> Vec<(Point3<f32>, f32)> {
            let (vertices, _) = merge(world.render_chunks().map(|(_, chunk)| chunk));
            vertices
                .iter()
                .map(|v| (Point3::from(v.pos), v.color.w))
                .collect()
        };
        assert!(bareness(&world).iter().all(|&(_, bare)| bare == 0.0));

        let centre = Point3::new(12.0, 8.0, 12.0);
        world.detonate(centre, &BlastConfig::fixed_radius(3.0));
        world.update();
        let after = bareness(&world);
        let crater: Vec<_> = after
            .iter()
            .filter(|(at, _)| (at - centre).norm() < 3.5 && at.y < 7.0)
            .collect();
        assert!(!crater.is_empty(), "the blast dug a crater");
        assert!(crater.iter().all(|&&(_, bare)| bare == 1.0));
        assert!(after
            .iter()
            .filter(|(at, _)| (at - centre).norm() > 5.0)
            .all(|&(_, bare)| bare == 0.0));
    }

    /// The frames every frame-sensitive test is run against: identity, a pure
    /// translation, and each quarter turn about a non-zero origin.
    fn frames() -> Vec<(&'static str, SegmentFrame)> {
        let o = Point3::new(-137.0, -8.5, 211.0);
        vec![
            ("identity", SegmentFrame::identity()),
            ("translated", SegmentFrame::new(o, 0)),
            ("yaw 90", SegmentFrame::new(o, 1)),
            ("yaw 180", SegmentFrame::new(o, 2)),
            ("yaw 270", SegmentFrame::new(o, 3)),
        ]
    }

    /// A coarse segment's solidity must not be reported at the resolution of a
    /// finer segment somewhere else in the level.
    ///
    /// `density_at` is a voxel lookup and so is constant across a cell. Stepping
    /// the 6-neighbour probe by the world's *finest* voxel size lands back in
    /// the same cell of a coarser segment, the neighbourhood agrees with itself,
    /// and the fast path answers at voxel granularity — reporting solid up to
    /// half a voxel above ground the mesh puts exactly where it was authored.
    /// Everything that asks "is this point in rock" then reads high, which shows
    /// up as objects authored to rest on a bench being rejected as buried.
    #[test]
    fn solidity_is_probed_at_the_local_segments_resolution() {
        let coarse = Segment::new(
            "coarse",
            SegmentFrame::identity(),
            slab_grid(1.0, Point3::new(0.0, 0.0, 0.0), Point3::new(8.0, 4.0, 8.0)),
            Vec::new(),
        );
        // Only here to drag the world's finest resolution below the coarse
        // segment's. Placed well clear of it.
        let fine = Segment::new(
            "fine",
            SegmentFrame::new(Point3::new(100.0, 0.0, 0.0), 0),
            slab_grid(0.5, Point3::new(0.0, 0.0, 0.0), Point3::new(4.0, 2.0, 4.0)),
            Vec::new(),
        );
        let world = TerrainWorld::from_segments_headless(vec![coarse, fine]);
        assert_eq!(world.voxel_size(), 0.5, "the fine segment sets the floor");

        let top = world
            .mesh_surface_heights_at(4.0, 4.0)
            .first()
            .copied()
            .expect("the coarse slab has a top surface");
        assert!(
            (top - 4.0).abs() < 0.05,
            "the mesh puts the slab top at its authored height, not {top}"
        );

        assert!(
            world.is_mesh_solid_at(4.0, top - 0.5, 4.0),
            "inside the slab"
        );
        assert!(
            !world.is_mesh_solid_at(4.0, top + 0.2, 4.0),
            "0.2 m above a surface at {top} is air, not rock"
        );
    }

    /// A floor at 2 m under a slab from 6 to 8 m.
    #[test]
    fn the_ground_under_a_point_is_the_floor_it_is_in_not_the_roof_over_it() {
        let slab = |name: &str, low: f32, high: f32| {
            let grid = slab_grid(1.0, Point3::new(0.0, low, 0.0), Point3::new(8.0, high, 8.0));
            Segment::new(name, SegmentFrame::identity(), grid, Vec::new())
        };
        let world = TerrainWorld::from_segments_headless(vec![
            slab("floor", 0.0, 2.0),
            slab("roof", 6.0, 8.0),
        ]);
        let under = |y: f32| world.mesh_surface_height_under(4.3, y, 4.2);
        for (y, ground) in [(9.0, 8.0), (7.0, 8.0), (5.5, 2.0), (3.0, 2.0), (1.0, 2.0)] {
            let found = under(y).expect("there is ground there");
            assert!(
                (found - ground).abs() < 0.05,
                "from {y} m the ground is at {found} m, not {ground} m"
            );
        }
        assert_eq!(under(-1.0), None, "under the floor is only void");
    }

    /// A ray along an edge or through a vertex hits every triangle there;
    /// each surface it passes is still crossed once. The bug this guards: a
    /// probe under a deck at a whole-metre x read solid, because the deck's
    /// underside and top were hit once and three times.
    #[test]
    fn a_ray_through_shared_edges_crosses_each_surface_once() {
        let hit = |t: f32, normal_y: f32| RayHit {
            t,
            point: Point3::new(0.0, t, 0.0),
            normal: Vector3::new(0.0, normal_y, 0.0),
        };
        let up = Vector3::new(0.0, 1.0, 0.0);
        // Deck underside hit on two triangles, its top on three.
        let through_edges = vec![
            hit(6.0, 1.0),
            hit(4.0, -1.0),
            hit(6.0, 1.0),
            hit(4.0 + 1e-6, -1.0),
            hit(6.0 - 1e-6, 1.0),
        ];
        assert_eq!(surface_crossings(through_edges, &up), 2);
        // A ray grazing a ridge: in and out at the same point.
        let grazing = vec![hit(3.0, -1.0), hit(3.0, 1.0)];
        assert_eq!(surface_crossings(grazing, &up), 2);
    }

    /// Whether `at` is inside `world`'s mesh by the crossings of a line out of
    /// it along `direction`, to past the top of the world.
    fn inside_along(world: &TerrainWorld, at: Point3<f32>, direction: Vector3<f32>) -> bool {
        let direction = direction.normalize();
        let length = (world.bounds.max.y - at.y + 1.0) / direction.y;
        surface_crossings(world.ray_cast_all(at, direction, length), &direction) % 2 == 1
    }

    /// Points on the lattice's vertical lines, up through rough rock and the
    /// air round it, are judged as two lines leaning off the lattice judge
    /// them. A vertical line there meets the mesh only at its vertices, where
    /// it touches every triangle of the fan; in rough rock some face the other
    /// way, and a corner touched read as a crossing: 296 of 12,800 points were
    /// misjudged, among them air under a cave roof in the Rubble Garden read
    /// as rock. Smooth ground has no such fans, which is why a ball passed.
    #[test]
    fn solidity_on_the_lattice_lines_is_what_lines_off_them_say() {
        let mut grid = ChunkGrid::new(1.0);
        let mut seed = 7u32;
        let mut next = || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 8) as f32 / (1u32 << 24) as f32
        };
        for x in 0..=9 {
            for y in 0..=9 {
                for z in 0..=9 {
                    let p = Point3::new(x as f32, y as f32, z as f32);
                    let inner =
                        (2..=7).contains(&x) && (2..=7).contains(&y) && (2..=7).contains(&z);
                    let density = if inner { 2.0 * next() - 0.8 } else { -1.0 };
                    grid.set(
                        p,
                        Voxel {
                            density,
                            ..Voxel::solid(VoxelMaterial::Rock)
                        },
                    );
                }
            }
        }
        let world = world_of(SegmentFrame::identity(), grid);
        let leaning = [
            Vector3::new(0.31, 1.0, 0.17),
            Vector3::new(-0.19, 1.0, 0.27),
        ];
        let mut judged = 0;
        let mut wrong = Vec::new();
        for x in 1..=8 {
            for z in 1..=8 {
                for step in 0..200 {
                    let at = Point3::new(x as f32, 0.0 + step as f32 * 0.05 + 0.013, z as f32);
                    let [a, b] = leaning.map(|d| inside_along(&world, at, d));
                    if a != b {
                        continue;
                    }
                    judged += 1;
                    if world.is_mesh_solid_at(at.x, at.y, at.z) != a {
                        wrong.push((at, a));
                    }
                }
            }
        }
        assert!(judged > 10_000, "only {judged} points judged");
        assert!(
            wrong.is_empty(),
            "{} of {judged} misjudged: {:?}",
            wrong.len(),
            &wrong[..wrong.len().min(5)]
        );
    }

    #[test]
    fn generates_geometry_from_voxels() {
        let world = world_of(
            SegmentFrame::identity(),
            slab_grid(
                1.0,
                Point3::new(-5.0, 0.0, -5.0),
                Point3::new(5.0, 0.0, 5.0),
            ),
        );
        assert!(world.has_geometry());
        assert!(world.triangle_count() > 0);
    }

    /// A slab three chunks long, at 1 m voxels (chunks 32 m).
    fn long_slab() -> TerrainWorld {
        world_of(
            SegmentFrame::identity(),
            slab_grid(1.0, Point3::new(1.0, 0.0, 1.0), Point3::new(90.0, 4.0, 6.0)),
        )
    }

    fn revisions(world: &TerrainWorld) -> FxHashMap<TerrainChunkId, u64> {
        world
            .render_chunks()
            .map(|(id, chunk)| (id, chunk.revision))
            .collect()
    }

    /// The chunks handed out are the whole mesh: each one something to draw,
    /// bounded by its box, and all of them every triangle the terrain has.
    #[test]
    fn render_chunks_are_the_whole_mesh_each_inside_its_bounds() {
        let world = long_slab();
        let mut triangles = 0;
        for (_, chunk) in world.render_chunks() {
            assert!(!chunk.is_empty());
            let bounds = chunk.bounds.expect("a chunk with triangles has bounds");
            for v in &chunk.vertices {
                assert!(
                    bounds.contains_point(Point3::from(v.pos)),
                    "{:?} outside {bounds:?}",
                    v.pos
                );
            }
            triangles += chunk.indices.len() / 3;
        }
        assert!(world.render_chunks().count() >= 3);
        assert_eq!(triangles, world.triangle_count());
    }

    /// A blast gives the chunks it rebuilt new revisions and leaves every
    /// other chunk's alone; the terrain's version moves with it, and an
    /// update with nothing to do moves nothing.
    #[test]
    fn a_rebuilt_chunk_and_only_a_rebuilt_chunk_gets_a_new_revision() {
        let mut world = long_slab();
        let before = revisions(&world);
        let version = world.render_version();

        world.update();
        assert_eq!(
            world.render_version(),
            version,
            "an idle update is no change"
        );
        assert_eq!(revisions(&world), before);

        world.detonate(Point3::new(80.0, 4.0, 3.5), &BlastConfig::fixed_radius(2.0));
        world.update();
        assert_ne!(world.render_version(), version);

        let rebuilt: Vec<TerrainChunkId> = world.rebuilt_chunks().to_vec();
        assert!(!rebuilt.is_empty());
        let after = revisions(&world);
        let mut kept = 0;
        for (id, revision) in &after {
            match before.get(id) {
                Some(old) if rebuilt.contains(id) => assert_ne!(old, revision, "{id:?} rebuilt"),
                Some(old) => {
                    assert_eq!(old, revision, "{id:?} untouched");
                    kept += 1;
                }
                None => assert!(rebuilt.contains(id), "{id:?} appeared unrebuilt"),
            }
        }
        assert!(kept > 0, "the blast should leave the slab's far end alone");
    }

    /// A slab far smaller than any world extent must allocate only the chunks it
    /// touches, plus the seam neighbours that own its minimum-face cells.
    #[test]
    fn chunk_allocation_is_proportional_to_content() {
        let world = world_of(
            SegmentFrame::identity(),
            slab_grid(1.0, Point3::new(1.0, 1.0, 1.0), Point3::new(4.0, 2.0, 4.0)),
        );
        // One chunk holds the slab; the seven negative-octant neighbours own the
        // cells that close its underside and minimum faces. Four of those turn
        // out empty and are pruned.
        assert!(
            world.chunk_count() <= 8,
            "a 4x2x4 voxel feature allocated {} chunks",
            world.chunk_count()
        );
        assert!(world.chunk_count() >= 1);
    }

    /// The declared voxel size is the voxel size that gets used — a regression
    /// test for the old `log2(world_size / voxel_size)` derivation, which
    /// produced voxels twice the declared size.
    #[test]
    fn voxel_size_is_as_declared() {
        for voxel_size in [0.25_f32, 0.5, 1.0, 2.0] {
            let half = 0.5 * voxel_size;
            let mut grid = ChunkGrid::new(voxel_size);
            grid.set(
                Point3::new(half, half, half),
                Voxel::solid(VoxelMaterial::Rock),
            );
            let world = world_of(SegmentFrame::identity(), grid);

            assert_eq!(world.voxel_size(), voxel_size);
            assert!(world.is_solid_at(half, half, half));
            assert!(
                !world.is_solid_at(half + voxel_size, half, half),
                "voxel at size {voxel_size} bled into its neighbour"
            );
        }
    }

    /// Terrain must not step or crack where it crosses a chunk seam. A flat
    /// slab spanning the boundary at local x = 32 should read the same height on
    /// both sides — at any frame, since a rigid transform cannot introduce a
    /// step.
    #[test]
    fn surface_height_is_continuous_across_a_chunk_seam() {
        for (label, frame) in frames() {
            let world = seam_slab(frame);
            let mut heights = Vec::new();
            for x in [28.5_f32, 30.5, 31.5, 32.5, 33.5, 35.5] {
                let p = frame.to_world(Point3::new(x, 0.0, 4.5));
                let h = world
                    .mesh_surface_height_at(p.x, p.z)
                    .unwrap_or_else(|| panic!("{label}: no surface at local x={x}"));
                heights.push(h);
            }

            let min = heights.iter().copied().fold(f32::INFINITY, f32::min);
            let max = heights.iter().copied().fold(f32::NEG_INFINITY, f32::max);
            assert!(
                max - min <= 1.0,
                "{label}: surface height jumped across the chunk seam: {heights:?}"
            );
        }
    }

    /// A crack at a chunk seam is an unmatched mesh edge. A solid slab spanning
    /// two chunks is a closed surface, so every edge must be shared by exactly
    /// two triangles — no exceptions anywhere, seam included, at any frame.
    #[test]
    fn mesh_has_no_open_edges_across_a_chunk_seam() {
        for (label, frame) in frames() {
            let world = seam_slab(frame);
            let open = world.open_edge_count();
            assert_eq!(
                open,
                0,
                "{label}: {open} open edges in a {}-triangle closed slab spanning a chunk seam",
                world.triangle_count()
            );
        }
    }

    /// A triangle carries the material it was cut from all the way to the
    /// physics, and the physics reads that material's surface back from it:
    /// grass underfoot on one half of a slab, rock on the other.
    #[test]
    fn triangles_carry_the_surface_they_were_cut_from() {
        let grid = slab_grid_of(
            1.0,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(16.0, 2.0, 8.0),
            |p| {
                if p.x < 8.0 {
                    VoxelMaterial::Grass
                } else {
                    VoxelMaterial::Rock
                }
            },
        );
        let world = world_of(SegmentFrame::identity(), grid);
        let top_of = |x: f32| {
            world.query_region(&AABB::new(
                Point3::new(x - 1.0, 1.5, 3.0),
                Point3::new(x + 1.0, 2.5, 5.0),
            ))
        };

        for (x, material) in [(3.0, VoxelMaterial::Grass), (13.0, VoxelMaterial::Rock)] {
            let patch = top_of(x);
            assert!(!patch.triangles.is_empty(), "nothing under x = {x}");
            for pt in &patch.triangles {
                assert_eq!(pt.surface, material.surface_id(), "at x = {x}");
                assert_eq!(world.surface(pt.surface), material.surface());
            }
        }
    }

    /// Physics reads terrain through `query_region`. A triangle straddling a
    /// chunk seam must be reported exactly once — duplicates become duplicate
    /// contacts and phantom forces in the solver.
    #[test]
    fn seam_triangles_are_not_duplicated() {
        for (label, frame) in frames() {
            let world = seam_slab(frame);
            let query = frame.aabb_to_world(&AABB::new(
                Point3::new(30.0, -2.0, 2.0),
                Point3::new(34.0, 4.0, 6.0),
            ));
            let patch = world.query_region(&query);
            assert!(
                !patch.triangles.is_empty(),
                "{label}: seam query returned nothing"
            );

            let mut seen = std::collections::HashSet::new();
            for pt in &patch.triangles {
                let key = |p: Point3<f32>| (p.x.to_bits(), p.y.to_bits(), p.z.to_bits());
                let id = (
                    key(pt.triangle.v0),
                    key(pt.triangle.v1),
                    key(pt.triangle.v2),
                );
                assert!(
                    seen.insert(id),
                    "{label}: duplicate triangle across chunk seam"
                );
            }
        }
    }

    /// Adjacency must link triangles that meet across a chunk boundary, or the
    /// physics feature-aware pipeline sees false boundary edges at every seam.
    #[test]
    fn adjacency_links_across_a_chunk_seam() {
        for (label, frame) in frames() {
            let world = seam_slab(frame);
            let query = frame.aabb_to_world(&AABB::new(
                Point3::new(31.0, 1.5, 2.0),
                Point3::new(33.0, 3.0, 6.0),
            ));
            let patch = world.query_region(&query);
            assert!(!patch.triangles.is_empty(), "{label}");

            let linked = patch
                .triangles
                .iter()
                .filter(|t| t.neighbors.iter().any(Option::is_some))
                .count();
            assert!(
                linked > 0,
                "{label}: no triangle in the seam patch has a neighbour ({} triangles)",
                patch.triangles.len()
            );
        }
    }

    /// **The relocatability guarantee.** The same segment definition placed at a
    /// non-zero frame must produce the same terrain, transformed — not merely
    /// similar terrain. This is the property segments exist to provide, so it is
    /// a test rather than an assumption.
    #[test]
    fn a_relocated_segment_matches_the_original_transformed() {
        let at_origin = seam_slab(SegmentFrame::identity());

        for (label, frame) in frames() {
            let placed = seam_slab(frame);

            assert_eq!(
                placed.triangle_count(),
                at_origin.triangle_count(),
                "{label}: triangle count changed"
            );
            assert_eq!(
                placed.chunk_count(),
                at_origin.chunk_count(),
                "{label}: chunk count changed"
            );

            // Surface heights must agree at every corresponding point.
            for x in [25.5_f32, 28.0, 32.0, 36.5, 39.0] {
                for z in [0.5_f32, 3.0, 7.5] {
                    let local = Point3::new(x, 0.0, z);
                    let here = at_origin.mesh_surface_height_at(local.x, local.z);
                    let there_p = frame.to_world(local);
                    let there = placed.mesh_surface_height_at(there_p.x, there_p.z);

                    match (here, there) {
                        (Some(a), Some(b)) => assert!(
                            (a + frame.origin().y - b).abs() < 1e-3,
                            "{label}: surface at local ({x}, {z}) was {a}, is {b}"
                        ),
                        (None, None) => {}
                        _ => panic!("{label}: surface presence differs at local ({x}, {z})"),
                    }
                }
            }

            // And the world bounds must be exactly the transformed bounds.
            let expected = frame.aabb_to_world(at_origin.bounds());
            let actual = placed.bounds();
            assert!(
                (expected.min - actual.min).norm() < 1e-3
                    && (expected.max - actual.max).norm() < 1e-3,
                "{label}: bounds {:?}..{:?}, expected {:?}..{:?}",
                actual.min,
                actual.max,
                expected.min,
                expected.max
            );
        }
    }

    /// `query_region` is the physics interface, so its triangles have to arrive
    /// in world space — not in the segment's local frame.
    #[test]
    fn query_region_returns_world_space_triangles_for_a_placed_segment() {
        let frame = SegmentFrame::new(Point3::new(500.0, 12.0, -300.0), 1);
        let world = seam_slab(frame);

        let query = frame.aabb_to_world(&AABB::new(
            Point3::new(24.0, -1.0, 0.0),
            Point3::new(40.0, 4.0, 8.0),
        ));
        let patch = world.query_region(&query);
        assert!(!patch.triangles.is_empty());

        // Every returned vertex must lie inside the query box, which is far from
        // the origin — local-frame triangles would land near it instead.
        for pt in &patch.triangles {
            for v in [pt.triangle.v0, pt.triangle.v1, pt.triangle.v2] {
                assert!(
                    v.x >= query.min.x - 1.0
                        && v.x <= query.max.x + 1.0
                        && v.z >= query.min.z - 1.0
                        && v.z <= query.max.z + 1.0,
                    "triangle vertex {v:?} is outside the world-space query {:?}..{:?}",
                    query.min,
                    query.max
                );
            }
        }
    }

    /// Render vertices carry the frame too, and so do their normals — a rotated
    /// segment shaded with unrotated normals is lit from the wrong direction.
    #[test]
    fn render_vertices_and_normals_are_in_world_space() {
        let frame = SegmentFrame::new(Point3::new(64.0, 0.0, 0.0), 1);
        let flat = |f| {
            world_of(
                f,
                slab_grid(
                    1.0,
                    Point3::new(2.0, 0.0, 2.0),
                    Point3::new(10.0, 1.0, 10.0),
                ),
            )
        };
        let at_origin = flat(SegmentFrame::identity());
        let placed = flat(frame);

        assert_eq!(
            render_vertices(&placed).len(),
            render_vertices(&at_origin).len()
        );
        for (a, b) in render_vertices(&at_origin)
            .iter()
            .zip(render_vertices(&placed))
        {
            let expected = frame.to_world(Point3::new(a.pos.x, a.pos.y, a.pos.z));
            assert!((expected.x - b.pos.x).abs() < 1e-3 && (expected.z - b.pos.z).abs() < 1e-3);
            let n = frame.rotate_to_world(a.normal);
            assert!(
                (n - b.normal).norm() < 1e-3,
                "normal {n:?} vs {:?}",
                b.normal
            );
        }
    }

    /// Rebuilding a stage at a time comes to the terrain rebuilding at once
    /// does, even with a second blast into the same chunks while the first
    /// one's meshes wait, and with nothing showing until its swap.
    #[test]
    fn a_staged_rebuild_ends_where_one_at_once_does() {
        let blast = BlastConfig::fixed_radius(3.0);
        let sites = [Point3::new(31.0, 4.0, 3.0), Point3::new(33.0, 3.0, 4.0)];
        let slab = || {
            let mut world = long_slab();
            world.update();
            world
        };

        let mut at_once = slab();
        for site in sites {
            at_once.detonate(site, &blast);
        }
        at_once.update();

        let mut staged = slab();
        let before = terrain_fingerprint(&staged);
        let first = staged.detonate(sites[0], &blast).carve.unwrap();
        staged.update_in_stages();
        staged.update_in_stages();
        assert_eq!(terrain_fingerprint(&staged), before);
        assert!(!staged.has_surfaced(first) && staged.changed_regions().is_empty());

        let second = staged.detonate(sites[1], &blast).carve.unwrap();
        staged.update_in_stages();
        assert!(staged.has_surfaced(first) && !staged.has_surfaced(second));
        assert_eq!(staged.changed_regions().len(), 1);
        for _ in 0..3 {
            assert!(!staged.has_surfaced(second));
            staged.update_in_stages();
        }
        assert!(staged.has_surfaced(second));
        assert_eq!(terrain_fingerprint(&staged), terrain_fingerprint(&at_once));
        staged.update_in_stages();
        assert!(staged.rebuilt_chunks().is_empty() && staged.changed_regions().is_empty());
    }

    /// A blast on every frame does not hold the surface off for ever.
    #[test]
    fn constant_blasting_still_surfaces() {
        let mut world = long_slab();
        world.update();
        let mut surfaced = 0;
        for i in 0..12 {
            let site = Point3::new(8.0 + i as f32, 4.0, 3.0);
            world.detonate(site, &BlastConfig::fixed_radius(2.0));
            world.update_in_stages();
            surfaced += usize::from(!world.changed_regions().is_empty());
        }
        assert!(surfaced >= 3, "surfaced {surfaced} times in 12 frames");
    }

    /// Damage is authored in world space and must reach the right segment even
    /// when that segment is rotated and far from the origin.
    #[test]
    fn damage_removes_geometry_and_reports_dirty_regions() {
        for (label, frame) in frames() {
            let mut world = world_of(
                frame,
                slab_grid(
                    1.0,
                    Point3::new(-5.0, 0.0, -5.0),
                    Point3::new(5.0, 3.0, 5.0),
                ),
            );
            let before = world.triangle_count();

            let centre = frame.to_world(Point3::new(0.0, 2.0, 0.0));
            world.detonate(centre, &BlastConfig::fixed_radius(3.0));
            world.update();

            assert!(!world.dirty_regions().is_empty(), "{label}");
            assert_ne!(world.triangle_count(), before, "{label}");
            assert!(
                !world.is_solid_at(centre.x, centre.y, centre.z),
                "{label}: voxel survived the blast"
            );
        }
    }

    /// Water rechecks its floor only inside `changed_regions`, so every column
    /// whose surface a blast moved must be inside one — in every frame, since
    /// the regions are carried from segment space to world space. And they
    /// belong to one update: the next, with no edits, publishes none.
    #[test]
    fn the_surface_only_moves_inside_the_changed_regions() {
        for (label, frame) in frames() {
            let mut world = world_of(
                frame,
                slab_grid(
                    1.0,
                    Point3::new(-5.0, 0.0, -5.0),
                    Point3::new(5.0, 3.0, 5.0),
                ),
            );
            let columns: Vec<Point3<f32>> = (0..40)
                .flat_map(|i| (0..40).map(move |j| (i, j)))
                .map(|(i, j)| {
                    frame.to_world(Point3::new(
                        -4.9 + i as f32 * 0.25,
                        0.0,
                        -4.9 + j as f32 * 0.25,
                    ))
                })
                .collect();
            let heights = |world: &TerrainWorld| -> Vec<Option<f32>> {
                columns
                    .iter()
                    .map(|c| world.mesh_surface_height_at(c.x, c.z))
                    .collect()
            };
            let before = heights(&world);

            // Centred on the top face, so the cut's edge band spreads out
            // along the surface as far as it reaches.
            world.detonate(
                frame.to_world(Point3::new(0.5, 3.0, 0.0)),
                &BlastConfig::fixed_radius(2.0),
            );
            world.update();
            let after = heights(&world);
            let regions = world.changed_regions().to_vec();
            assert!(!regions.is_empty(), "{label}: the blast reported no change");

            let mut moved = 0;
            for ((column, was), now) in columns.iter().zip(&before).zip(&after) {
                let changed = match (was, now) {
                    (Some(a), Some(b)) => (a - b).abs() > 1e-4,
                    (a, b) => a.is_some() != b.is_some(),
                };
                if !changed {
                    continue;
                }
                moved += 1;
                assert!(
                    regions.iter().any(|r| {
                        column.x >= r.min.x
                            && column.x <= r.max.x
                            && column.z >= r.min.z
                            && column.z <= r.max.z
                    }),
                    "{label}: the surface moved at {column:?}, outside {regions:?}"
                );
            }
            assert!(
                moved > 0,
                "{label}: the blast moved no surface, so this proves nothing"
            );

            world.update();
            assert!(world.changed_regions().is_empty(), "{label}");
        }
    }

    /// Ambient occlusion is baked into the mesh, so destruction has to rebake
    /// it. The failure this guards is a fresh crater lit exactly like the flat
    /// ground it was cut from, which reads as a decal rather than a hollow.
    #[test]
    fn a_crater_darkens_after_damage() {
        let mut world = world_of(
            SegmentFrame::identity(),
            slab_grid(
                0.5,
                Point3::new(-8.0, 0.0, -8.0),
                Point3::new(8.0, 4.0, 8.0),
            ),
        );

        // Only the column over the crater: the slab's own rim is legitimately
        // occluded and would drown the signal being measured. The whole column
        // is solid before the blast, so the only surface in it is the flat top.
        let over_the_crater = |world: &TerrainWorld| {
            render_vertices(world)
                .iter()
                .filter(|v| v.pos.x * v.pos.x + v.pos.z * v.pos.z < 4.0 && v.pos.y > 0.5)
                .map(|v| v.ao)
                .fold(f32::MAX, f32::min)
        };

        // Tight, and it is allowed to be: `slab_grid` authors the slab through
        // `union_solid` at its signed distance, so the flat top carries the
        // sub-voxel surface position the occlusion bake reads. This floor was
        // 0.8 while the helper filled whole solid voxels instead.
        let before = over_the_crater(&world);
        assert!(
            before > 0.99,
            "flat ground over the crater site started at {before}, not open"
        );

        world.detonate(Point3::new(0.0, 4.0, 0.0), &BlastConfig::fixed_radius(3.0));
        world.update();

        let after = over_the_crater(&world);
        assert!(
            after < before - 0.05,
            "the crater bakes at {after}, barely darker than the {before} it replaced"
        );
    }

    /// Ground beside a crater is flat, and its normals have to say so.
    ///
    /// The artefact this guards: destruction used to write whole air voxels at
    /// a saturated -1.0, which put a step into the density field horizontally,
    /// beside the crater, on ground that is geometrically flat. Marching cubes
    /// derives its normals from that field's gradient, so it read the step as a
    /// slope: vertices whose heights agreed to within a centimetre carried
    /// normals tilted by up to 36 degrees, and the terrain shader duly shaded
    /// flat ground as though it fell away into the hole.
    ///
    /// Both voxel sizes, because the contaminated band was about two voxels
    /// wide *in voxels* and therefore four times wider in metres at the game's
    /// 1 m voxels than at the visual bench's 0.25 m. That scaling is why the
    /// bench sheets looked clean while the game did not, and why a single-scale
    /// test could have passed with the bug still in.
    #[test]
    fn flat_ground_beside_a_crater_keeps_its_normals() {
        use crate::terrain::generation::generate_terrain;
        use crate::terrain::{ChunkGrid, SegmentFrame};

        const BLAST_RADIUS: f32 = 4.0;

        for voxel_size in [1.0_f32, 0.5, 0.25] {
            let terrain = crate::level::Terrain {
                bedrock_thickness: 0.0,
                underside: Vec::new(),
                voxel_size,
                bounds: crate::level::Extent {
                    min: (-24.0, -12.0, -24.0),
                    max: (24.0, 12.0, 24.0),
                },
                base_height: 0.0,
                material_layers: Vec::new(),
                surface_bands: Vec::new(),
                smooth_slopes: true,
                features: Vec::new(),
                volumes: Vec::new(),
            };
            let mut grid = ChunkGrid::new(voxel_size);
            generate_terrain(&mut grid, &terrain, &terrain.bounds.to_aabb());
            let mut world = world_of(SegmentFrame::identity(), grid);

            let ground_height = render_vertices(&world)
                .iter()
                .map(|v| v.pos.y)
                .fold(f32::MIN, f32::max);

            world.detonate(
                Point3::new(0.0, 0.0, 0.0),
                &BlastConfig::fixed_radius(BLAST_RADIUS),
            );
            world.update();

            // Undisturbed ground: level with the original surface, and clear of
            // the rim, whose curve is a real slope that a smooth normal should
            // follow. The cut reaches about a voxel past the blast radius.
            let vertices = render_vertices(&world);
            let mut worst: Option<&Vertex> = None;
            for v in &vertices {
                let radius = (v.pos.x * v.pos.x + v.pos.z * v.pos.z).sqrt();
                if (v.pos.y - ground_height).abs() > 0.01
                    || radius < BLAST_RADIUS + 2.0 * voxel_size
                    || radius > 16.0
                {
                    continue;
                }
                if worst.is_none_or(|w| v.normal.y < w.normal.y) {
                    worst = Some(v);
                }
            }

            let worst = worst.expect("no flat ground was found around the crater");
            assert!(
                worst.normal.y > 0.99,
                "at {voxel_size} m voxels, flat ground {:.2} m from a {BLAST_RADIUS} m crater \
                 carries a normal tilted {:.1} degrees off vertical ({:?} at {:?})",
                (worst.pos.x * worst.pos.x + worst.pos.z * worst.pos.z).sqrt(),
                worst.normal.y.acos().to_degrees(),
                worst.normal,
                worst.pos,
            );
        }
    }

    /// Two segments placed side by side answer as one world: each query reaches
    /// whichever segment owns the point, and neither leaks into the other.
    #[test]
    fn queries_fan_out_across_segments() {
        let a = Segment::new(
            "a",
            SegmentFrame::identity(),
            slab_grid(
                1.0,
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(16.0, 2.0, 16.0),
            ),
            vec![Anchor::new("east", SegmentFrame::identity())],
        );
        let b = Segment::new(
            "b",
            SegmentFrame::new(Point3::new(40.0, 8.0, 0.0), 1),
            slab_grid(
                1.0,
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(16.0, 2.0, 16.0),
            ),
            Vec::new(),
        );
        let world = TerrainWorld::from_segments_headless(vec![a, b]);

        assert_eq!(world.segments().len(), 2);
        assert!(world.segment("b").is_some());
        assert_eq!(world.segment("a").unwrap().anchors().len(), 1);

        // A point in each segment, and one in the gap between them.
        assert!(world.is_solid_at(8.0, 1.0, 8.0), "segment a not reachable");
        let in_b = Point3::new(40.0, 8.0, 0.0) + Vector3::new(8.0, 1.0, -8.0);
        assert!(
            world.is_solid_at(in_b.x, in_b.y, in_b.z),
            "segment b not reachable"
        );
        assert!(!world.is_solid_at(28.0, 1.0, 8.0), "the gap reads as solid");

        // Totals are the sum, and the bounds span both.
        assert_eq!(
            world.triangle_count(),
            world
                .segments()
                .iter()
                .map(|s| s.triangle_count())
                .sum::<usize>()
        );
        assert!(world.bounds().max.x >= 40.0);
    }

    // -----------------------------------------------------------------------
    // Authored surfaces on the voxel lattice
    // -----------------------------------------------------------------------

    /// A terrain description with nothing in it but a flat surface, generated
    /// within a box big enough that its own walls close the mesh.
    fn flat_terrain(voxel_size: f32, base_height: f32) -> crate::level::Terrain {
        crate::level::Terrain {
            bedrock_thickness: 0.0,
            underside: Vec::new(),
            voxel_size,
            bounds: crate::level::Extent {
                min: (0.0, 0.0, 0.0),
                max: (16.0, 16.0, 16.0),
            },
            base_height,
            material_layers: Vec::new(),
            surface_bands: Vec::new(),
            smooth_slopes: true,
            features: Vec::new(),
            volumes: Vec::new(),
        }
    }

    /// The solid ends on the authored bounds, whether or not they fall on
    /// the voxel lattice: not half a voxel short of the far faces and past
    /// the near ones, as it did when the last sample inside simply stopped.
    #[test]
    fn the_terrain_ends_on_its_bounds() {
        for (voxel_size, min, max) in [
            (0.5, (-8.0, -4.0, -8.0), (8.0, 4.0, 8.0)),
            (1.0, (-8.0, -4.0, -8.0), (8.0, 4.0, 8.0)),
            (0.5, (-7.8, -3.7, -8.3), (8.2, 4.0, 7.6)),
        ] {
            let mut terrain = flat_terrain(voxel_size, 1.0);
            terrain.bounds = crate::level::Extent { min, max };
            let world = meshed(&terrain);
            let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
            for v in render_vertices(&world) {
                for (axis, c) in [v.pos.x, v.pos.y, v.pos.z].into_iter().enumerate() {
                    lo[axis] = lo[axis].min(c);
                    hi[axis] = hi[axis].max(c);
                }
            }
            let tolerance = 2.0 * crate::terrain::csg::SURFACE_BAND * voxel_size;
            let expected = [
                (lo[0], min.0),
                (hi[0], max.0),
                (lo[1], min.1),
                (lo[2], min.2),
                (hi[2], max.2),
            ];
            for (measured, authored) in expected {
                assert!(
                    (measured - authored).abs() < tolerance,
                    "voxel {voxel_size}, bounds {min:?}..{max:?}: a face at {measured}, authored at {authored}"
                );
            }
        }
    }

    /// Generate and mesh a terrain description at the origin.
    fn meshed(terrain: &crate::level::Terrain) -> TerrainWorld {
        use crate::terrain::generation::generate_terrain;
        use crate::terrain::{ChunkGrid, SegmentFrame};

        let mut grid = ChunkGrid::new(terrain.voxel_size);
        generate_terrain(&mut grid, terrain, &terrain.bounds.to_aabb());
        world_of(SegmentFrame::identity(), grid)
    }

    /// The shading normals on a uniform slope, by where each vertex sits
    /// between the lattice planes it crosses: the mean tilt off the true
    /// slope, in degrees, in eight bands of height within a voxel. Terraces
    /// are a tilt that swings with that height.
    fn slope_tilt_by_height_in_cell(voxel_size: f32, rise: f32) -> [f32; 8] {
        let mut terrain = flat_terrain(voxel_size, 3.0);
        terrain.bounds.max = (16.0, 20.0, 16.0);
        // Across the lattice, so its contours cut every column.
        let (from, to) = ((2.0_f32, 3.3_f32), (14.0_f32, 12.1_f32));
        terrain.features.push(TerrainFeature::Ramp {
            from,
            to,
            start_height: 3.0,
            end_height: 3.0 + rise,
            width: 8.0,
            flat_width: 6.0,
        });
        let world = meshed(&terrain);
        let run = Vector3::new(to.0 - from.0, 0.0, to.1 - from.1);
        let (length, along) = (run.norm(), run.normalize());
        let slope = (rise / length).atan().to_degrees();

        let mut bands = [(0.0_f32, 0_usize); 8];
        for segment in world.segments() {
            for chunk in segment.grid().chunks() {
                for vertex in chunk.mesh().get_render_data().0 {
                    let offset = Vector3::new(vertex.pos.x - from.0, 0.0, vertex.pos.z - from.1);
                    let t = offset.dot(&along) / length;
                    let off_centre = (offset - along * offset.dot(&along)).norm();
                    // The flat middle, clear of its ends and of the floor.
                    if !(0.3..0.7).contains(&t) || off_centre > 2.0 || vertex.pos.y < 2.0 {
                        continue;
                    }
                    let tilt = vertex.normal.normalize().y.acos().to_degrees() - slope;
                    let band =
                        (((vertex.pos.y / voxel_size).rem_euclid(1.0) * 8.0) as usize).min(7);
                    bands[band].0 += tilt;
                    bands[band].1 += 1;
                }
            }
        }
        bands.map(|(sum, count)| {
            assert!(count > 0, "no vertices in a band");
            sum / count as f32
        })
    }

    /// A slope shades as one surface, not as terraces a voxel high. Shading
    /// normals come from the density's gradient, and density is a distance
    /// clamped at a voxel: differences taken across a clamped sample read the
    /// slope short, by more the further from a lattice plane the surface
    /// crossed, which tilted mid-cell normals up to 7° steeper than the slope.
    #[test]
    fn a_slope_shades_without_terraces() {
        for (voxel_size, rises) in [
            (0.5_f32, &[3.0_f32, 6.0, 10.0, 16.0][..]),
            (1.0, &[3.0, 6.0][..]),
        ] {
            for &rise in rises {
                let bands = slope_tilt_by_height_in_cell(voxel_size, rise);
                assert!(
                    bands.iter().all(|tilt| tilt.abs() < 0.5),
                    "{rise} m rise at {voxel_size} m voxels: tilt by height in cell {bands:?}"
                );
            }
        }
    }

    fn assert_watertight(label: &str, world: &TerrainWorld) {
        assert!(world.triangle_count() > 0, "{label}: meshed to nothing");
        assert_eq!(
            world.open_edge_count(),
            0,
            "{label}: {} open edges in {} triangles",
            world.open_edge_count(),
            world.triangle_count()
        );
    }

    /// A flat surface authored at a height the voxel lattice hits exactly is the
    /// worst case for marching cubes: the iso-surface passes through a whole
    /// plane of lattice samples at once, and every cell along it degenerates.
    /// Noisy terrain never lines up like that; an authored one does nothing else.
    #[test]
    fn flat_terrain_on_the_lattice_is_watertight() {
        for (voxel_size, base_height) in [(1.0_f32, 8.0_f32), (0.5, 8.0), (0.5, 8.5), (2.0, 8.0)] {
            let world = meshed(&flat_terrain(voxel_size, base_height));
            assert_watertight(
                &format!("base_height {base_height} at {voxel_size} m voxels"),
                &world,
            );
        }
    }

    /// The same exposure reached through a feature rather than `base_height`:
    /// `Plateau` sets an absolute height, so an authored round number lands on
    /// the lattice just as squarely.
    #[test]
    fn plateau_on_the_lattice_is_watertight() {
        for voxel_size in [1.0_f32, 0.5] {
            let mut terrain = flat_terrain(voxel_size, 4.0);
            terrain.features.push(TerrainFeature::Plateau {
                min: (4.0, 4.0),
                max: (12.0, 12.0),
                height: 8.0,
            });
            let world = meshed(&terrain);
            assert_watertight(&format!("plateau at {voxel_size} m voxels"), &world);
        }
    }

    /// An overhang is a volumetric slab with an authored top face and a
    /// thickness that puts its underside on a round number too.
    #[test]
    fn overhang_faces_on_the_lattice_are_watertight() {
        for voxel_size in [1.0_f32, 0.5] {
            let mut terrain = flat_terrain(voxel_size, 4.0);
            terrain.volumes.push(VolumeFeature::Overhang {
                from: (4.0, 8.0),
                to: (12.0, 8.0),
                height: 10.0,
                depth: 4.0,
                thickness: 2.0,
                direction: (0.0, 1.0),
                noise: 0.0,
                noise_seed: 0,
            });
            let world = meshed(&terrain);
            assert_watertight(&format!("overhang at {voxel_size} m voxels"), &world);
        }
    }

    /// End-to-end over the primary fixture: the level generates, meshes, and
    /// allocates far fewer chunks than its declared extent could hold.
    #[test]
    fn test_arena_generates_sparsely_at_its_declared_voxel_size() {
        use crate::terrain::generation::generate_terrain;
        use crate::terrain::{ChunkGrid, SegmentFrame};

        let level = crate::level::load_level(std::path::Path::new("levels/test_arena.level.ron"))
            .expect("test_arena should load");
        let terrain = &level.segments[0].terrain;
        let bounds = terrain.bounds.to_aabb();

        let mut grid = ChunkGrid::new(terrain.voxel_size);
        generate_terrain(&mut grid, terrain, &bounds);
        let world = world_of(SegmentFrame::identity(), grid);

        assert_eq!(world.voxel_size(), terrain.voxel_size);
        assert!(world.has_geometry());

        // Sparsity is the property that allocation follows the content, not the
        // declared extent: quadrupling the empty headroom above the terrain must
        // not allocate a single extra chunk.
        let allocated = |extra_height: f32| {
            let extent = AABB::new(
                bounds.min,
                Point3::new(bounds.max.x, bounds.max.y + extra_height, bounds.max.z),
            );
            let mut g = ChunkGrid::new(terrain.voxel_size);
            generate_terrain(&mut g, terrain, &extent);
            g.chunk_count()
        };
        let headroom = 4.0 * CHUNK_VOXELS as f32 * terrain.voxel_size;
        assert_eq!(
            allocated(headroom),
            allocated(0.0),
            "raising the ceiling by {headroom} m changed how many chunks were allocated"
        );

        // The terrain surface sits at base_height away from any feature.
        let h = world
            .mesh_surface_height_at(20.0, 30.0)
            .expect("no surface at an unfeatured column");
        assert!(
            (h - terrain.base_height).abs() < terrain.voxel_size,
            "flat terrain surfaced at {h}, expected {}",
            terrain.base_height
        );
    }
}

#[cfg(test)]
mod query_guard_tests {
    use super::*;

    fn span(size: f32) -> AABB {
        AABB::new(
            Point3::new(-size * 0.5, -size * 0.5, -size * 0.5),
            Point3::new(size * 0.5, size * 0.5, size * 0.5),
        )
    }

    /// An ordinary collider-sized query is answered.
    #[test]
    fn a_collider_sized_query_is_allowed() {
        assert!(is_sane_query(&span(0.5)));
        assert!(is_sane_query(&span(64.0)));
    }

    /// A query the size of a level is a broken body, not a large one.
    #[test]
    fn a_level_sized_query_is_refused() {
        assert!(!is_sane_query(&span(1.0e6)));
        assert!(!is_sane_query(&span(f32::INFINITY)));
    }

    /// And so is one that has gone to NaN, which compares false against every
    /// bound and would otherwise sail through a size check.
    #[test]
    fn a_query_that_has_gone_to_nan_is_refused() {
        let mut aabb = span(1.0);
        aabb.max.x = f32::NAN;
        assert!(!is_sane_query(&aabb));
    }
}
