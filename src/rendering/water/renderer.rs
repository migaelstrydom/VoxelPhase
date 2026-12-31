//! Water surface rendering.
//!
//! A still surface's mesh is static between changes of its key: the renderer
//! builds it again only then, uploads it once into each frame slot's
//! buffers, and otherwise only pushes each body's level and swell per draw.
//! A tile whose ripples are awake is drawn instead from a fine grid displaced
//! out of that frame's ripple storage. River surfaces (the field's chunks)
//! carry their own heights, and are read again or built again as their water
//! moves (`RiverParts`).
//!
//! The water is drawn in the HDR scene pass's second part, once everything
//! beyond the surface is down and resolved for it to refract, so a frame is
//! prepared and recorded apart:
//!
//! ```text
//!   prepare ──▶ meshes synced, ripples, wind map and chop tiles uploaded,
//!               draws planned ──▶ patches
//!   record  ──▶ the plan, after what is beyond the water
//! ```

use std::sync::Arc;

use ash::vk;
use nalgebra::{Matrix4, Point3, Vector2, Vector3};
use rustc_hash::{FxHashMap, FxHashSet};

use super::chop_tiles::{ChopTiles, CHOP_BANDS, CHOP_TILE_TEXELS};
use super::divide::WaterPatch;
use super::ocean_ring::RING_TILE;
use super::patches::SurfacePatches;
use super::pipeline::{WaterPipeline, BODY_PUSH_OFFSET, FRAGMENT_PUSH_OFFSET};
use super::river_mesh::{RiverMesh, Sheet};
use super::river_parts::RiverParts;
use super::scene::{MeshKey, WaterMesh, WaterScene};
use super::vertex::FineVertex;
use crate::collision::AABB;
use crate::core::device::ManagedDevice;
use crate::core::error::EngineResult;
use crate::core::vulkan_context::VulkanContext;
use crate::rendering::frame::ManagedBuffer;
use crate::rendering::in_flight::{FrameSlot, PerFrame, StreamedMesh};
use crate::rendering::target::RefractionTarget;
use crate::rendering::view_volume::ViewVolume;
use crate::water::geometry::{CHUNK_COLUMNS, COLUMNS_PER_CHUNK, COLUMN_SIZE};
use crate::water::ids::SurfaceId;
use crate::water::surface::{
    peak_wavelength, RippleConfig, Swell, WindExposure, FETCH_CAP, PADDED_CELLS_PER_TILE,
    TEXEL_SIZE, TILE_CELLS, TILE_CORNERS,
};
use crate::water::waves::SEA_BAND;

/// Ripple tiles one frame can draw: the ripple budget.
fn ripple_layers() -> usize {
    RippleConfig::default().max_active
}

/// Floats per ripple tile in the storage buffer: its heights with their
/// apron, the floor under each column, then the floor at each column corner.
/// Mirrors `RIPPLE_TILE_STRIDE` in `ripple.glsl`.
pub const RIPPLE_TILE_STRIDE: usize =
    PADDED_CELLS_PER_TILE + COLUMNS_PER_CHUNK + TILE_CORNERS * TILE_CORNERS;

/// Vertices along each side of the fine grid: one per ripple cell corner.
const FINE_SIDE: usize = TILE_CELLS + 1;

/// One frame slot's ripple storage, wind map and chop tiles, and the
/// descriptor set pointing at them.
struct RippleSlot {
    buffer: ManagedBuffer,
    set: vk::DescriptorSet,
    wind: ManagedBuffer,
    /// Bytes `wind` holds.
    wind_capacity: vk::DeviceSize,
    /// The wind map `wind` holds: its version, or none for the open sea's
    /// everywhere; unset until it is first written.
    wind_written: Option<Option<u32>>,
    /// The chop's tiles at this slot's frame, after their header.
    chop: ManagedBuffer,
}

/// Floats ahead of the wind map's texels: origin x and z, texels per metre,
/// width, depth, the peak wavelength past the map's edges, two unused.
/// Mirrors `windHeader` in `wind.glsl`.
const WIND_HEADER: usize = 8;

/// Set 1's bindings of the wind map and the chop's tiles.
const WIND_BINDING: u32 = 1;
const CHOP_BINDING: u32 = 2;

/// Floats ahead of the chop's tiles: per band, its tile's texels per metre,
/// its longest wavelength and two unused. Mirrors `chopBands` in `chop.glsl`.
const CHOP_HEADER: usize = 4 * CHOP_BANDS;

/// Bytes the chop's tiles take, with their header.
const CHOP_BYTES: vk::DeviceSize = ((CHOP_HEADER
    + 2 * CHOP_BANDS * CHOP_TILE_TEXELS * CHOP_TILE_TEXELS)
    * std::mem::size_of::<f32>()) as vk::DeviceSize;

/// How far above and below its level a tile's surface may be drawn, over its
/// swell, for its ripples, m.
const TILE_HEIGHT_PAD: f32 = 0.5;

/// How far a river surface may be drawn to the side of its vertices, m: a
/// fall's frayed end (`FRAY_REACH` in `fall.vert`).
const RIVER_SIDE_PAD: f32 = 0.25;

/// One awake ripple tile, as uploaded for this frame.
#[derive(Debug, Clone, Copy)]
struct RippleDraw {
    /// Its layer in the storage buffer.
    layer: usize,
    /// Edges beside coarse water.
    sealed: u32,
    level: f32,
    swell: Swell,
    /// The river surface it ripples, which draws it.
    surface: Option<SurfaceId>,
}

/// Which of the water's meshes a draw comes from; each has its own buffers
/// and pipeline.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum WaterSurface {
    Basins,
    Ocean,
    Rivers,
    Ripples,
    /// The water falling from the river surfaces, drawn last and blended.
    Falls,
}

/// One draw of the frame's plan, with every constant it pushes.
#[derive(Debug, Clone, Copy)]
struct PlannedDraw {
    surface: WaterSurface,
    /// The body (or river surface) constants at [`BODY_PUSH_OFFSET`].
    constants: [f32; 8],
    first_index: u32,
    index_count: u32,
}

/// What the water is seen through this frame.
#[derive(Debug, Clone, Copy)]
pub struct WaterView {
    pub view: Matrix4<f32>,
    pub projection: Matrix4<f32>,
    pub camera: Vector3<f32>,
    /// Towards the sun.
    pub sun: Vector3<f32>,
    /// Seconds, for the surface detail's drift.
    pub time: f32,
    /// The render target's size in pixels.
    pub screen: Vector2<f32>,
    /// `SceneLighting::aerial_visibility` as the shaders read it, m: 0 for no
    /// haze.
    pub aerial_visibility: f32,
}

impl WaterView {
    /// The fragment stage's constants: camera and aerial visibility, sun, near
    /// and far planes and time, screen size.
    fn fragment_constants(&self) -> [f32; 16] {
        // For a Vulkan perspective projection (depth [0,1]):
        //   proj[2][2] = far / (near - far)
        //   proj[3][2] = (near * far) / (near - far)
        // So: near = proj[3][2] / proj[2][2]
        //     far  = proj[3][2] / (proj[2][2] + 1)
        let p22 = self.projection[(2, 2)];
        let p32 = self.projection[(3, 2)];
        let near = p32 / p22;
        let far = p32 / (p22 + 1.0);
        [
            self.camera.x,
            self.camera.y,
            self.camera.z,
            self.aerial_visibility,
            self.sun.x,
            self.sun.y,
            self.sun.z,
            0.0,
            near,
            far,
            self.time,
            0.0,
            self.screen.x,
            self.screen.y,
            0.0,
            0.0,
        ]
    }
}

/// One frame slot's copy of the mesh.
struct SlotMesh {
    buffers: Option<StreamedMesh>,
    /// Vertices and indices the buffers have room for.
    capacity: (usize, usize),
    /// The mesh version these buffers hold.
    version: u64,
}

/// Renders every body of water from its static mesh.
pub struct WaterRenderer {
    device: Arc<ManagedDevice>,
    pipeline: WaterPipeline,
    mesh: WaterMesh,
    /// What `mesh` was built from.
    key: MeshKey,
    /// Bumped on every rebuild of `mesh`.
    version: u64,
    slots: PerFrame<SlotMesh>,
    /// The sea's ring, kept apart from the still surfaces.
    ocean: WaterMesh,
    ocean_key: MeshKey,
    ocean_version: u64,
    ocean_slots: PerFrame<SlotMesh>,
    rivers: RiverParts,
    /// The river surfaces' patches, for the frame's divide.
    patches: SurfacePatches,
    river_version: u64,
    river_slots: PerFrame<SlotMesh>,
    fall_slots: PerFrame<SlotMesh>,
    ripple_slots: PerFrame<RippleSlot>,
    /// The chop's waves, summed each frame.
    chop: ChopTiles,
    /// The fine grid every awake ripple tile is drawn with. Never changes.
    fine_grid: StreamedMesh,
    fine_indices: u32,
    /// The frame being recorded, as [`Self::begin_frame`] was told.
    slot: FrameSlot,
    /// This frame's draws, as [`Self::prepare`] planned them.
    plan: Vec<PlannedDraw>,
    /// What this frame's water is seen through.
    view: Option<WaterView>,
}

impl WaterRenderer {
    pub fn new(
        vulkan_context: Arc<VulkanContext>,
        render_pass: vk::RenderPass,
        refraction: &RefractionTarget,
    ) -> EngineResult<Self> {
        let device = Arc::clone(&vulkan_context.device);
        let pipeline = WaterPipeline::new(
            Arc::clone(&device),
            render_pass,
            refraction.depth_view(),
            refraction.colour_view(),
        )?;
        let host = vk::MemoryPropertyFlags::HOST_VISIBLE | vk::MemoryPropertyFlags::HOST_COHERENT;
        let ripple_bytes =
            (ripple_layers() * RIPPLE_TILE_STRIDE * std::mem::size_of::<f32>()) as vk::DeviceSize;
        let ripple_slots = PerFrame::try_new(|_| {
            let buffer = ManagedBuffer::new(
                Arc::clone(&device),
                ripple_bytes,
                vk::BufferUsageFlags::STORAGE_BUFFER,
                host,
            )?;
            let set = pipeline.allocate_ripple_set(buffer.buffer, ripple_bytes)?;
            let wind_capacity = wind_bytes(0);
            let wind = ManagedBuffer::new(
                Arc::clone(&device),
                wind_capacity,
                vk::BufferUsageFlags::STORAGE_BUFFER,
                host,
            )?;
            pipeline.point_storage(set, WIND_BINDING, wind.buffer, wind_capacity);
            let chop = ManagedBuffer::new(
                Arc::clone(&device),
                CHOP_BYTES,
                vk::BufferUsageFlags::STORAGE_BUFFER,
                host,
            )?;
            pipeline.point_storage(set, CHOP_BINDING, chop.buffer, CHOP_BYTES);
            Ok(RippleSlot {
                buffer,
                set,
                wind,
                wind_capacity,
                wind_written: None,
                chop,
            })
        })?;
        let (grid_vertices, grid_indices) = fine_grid();
        let fine_grid = StreamedMesh::new(
            &device,
            std::mem::size_of_val(grid_vertices.as_slice()) as vk::DeviceSize,
            std::mem::size_of_val(grid_indices.as_slice()) as vk::DeviceSize,
        )?;
        fine_grid.upload(&grid_vertices, &grid_indices)?;
        Ok(Self {
            device,
            pipeline,
            ripple_slots,
            chop: ChopTiles::new(),
            fine_grid,
            fine_indices: grid_indices.len() as u32,
            mesh: WaterMesh::default(),
            key: MeshKey::new(),
            version: 0,
            slots: PerFrame::new(|_| SlotMesh {
                buffers: None,
                capacity: (0, 0),
                version: 0,
            }),
            ocean: WaterMesh::default(),
            ocean_key: MeshKey::new(),
            ocean_version: 0,
            ocean_slots: PerFrame::new(|_| SlotMesh {
                buffers: None,
                capacity: (0, 0),
                version: 0,
            }),
            rivers: RiverParts::default(),
            patches: SurfacePatches::default(),
            river_version: 0,
            river_slots: PerFrame::new(|_| SlotMesh {
                buffers: None,
                capacity: (0, 0),
                version: 0,
            }),
            fall_slots: PerFrame::new(|_| SlotMesh {
                buffers: None,
                capacity: (0, 0),
                version: 0,
            }),
            slot: FrameSlot::default(),
            plan: Vec::new(),
            view: None,
        })
    }

    /// Sample a rebuilt refraction target. The device must be done with the
    /// frames that sampled the old one.
    pub fn point_refraction(&self, refraction: &RefractionTarget) {
        self.pipeline
            .point_refraction(refraction.depth_view(), refraction.colour_view());
    }

    /// Drop every mesh built from the water drawn so far, so that the next
    /// water is built afresh. A new level's bodies reuse the same ids and
    /// shape versions, which the keys alone would take for the old ones.
    pub fn forget_water(&mut self) {
        self.mesh = WaterMesh::default();
        self.key = MeshKey::new();
        self.version += 1;
        self.ocean = WaterMesh::default();
        self.ocean_key = MeshKey::new();
        self.ocean_version += 1;
        self.rivers.forget();
        self.river_version += 1;
        self.patches.forget();
    }

    /// Point uploads at this frame's buffers, and forget last frame's plan.
    pub fn begin_frame(&mut self, slot: FrameSlot) {
        self.slot = slot;
        self.plan.clear();
        self.view = None;
    }

    /// Bring the mesh up to date with the water's topology, and this frame
    /// slot's buffers up to date with the mesh.
    fn sync(&mut self, water: &dyn WaterScene) -> EngineResult<()> {
        let key = water.mesh_key();
        if key != self.key {
            self.mesh = water.build_mesh();
            self.key = key;
            self.version += 1;
        }
        let key = water.ocean_key();
        if key != self.ocean_key {
            self.ocean = water.build_ocean();
            self.ocean_key = key;
            self.ocean_version += 1;
        }
        upload_slot(
            &self.device,
            &mut self.ocean_slots[self.slot],
            self.ocean_version,
            &self.ocean.vertices,
            &self.ocean.indices,
        )?;
        if self.rivers.sync(water) {
            self.river_version += 1;
        }
        upload_slot(
            &self.device,
            &mut self.river_slots[self.slot],
            self.river_version,
            &self.rivers.mesh().vertices,
            &self.rivers.mesh().indices,
        )?;
        upload_slot(
            &self.device,
            &mut self.fall_slots[self.slot],
            self.river_version,
            &self.rivers.mesh().falls,
            &self.rivers.mesh().fall_indices,
        )?;
        upload_slot(
            &self.device,
            &mut self.slots[self.slot],
            self.version,
            &self.mesh.vertices,
            &self.mesh.indices,
        )
    }

    /// Bring the meshes and this frame's ripple storage up to date, and plan
    /// the frame's draws. Records nothing: [`Self::record`] replays the plan
    /// inside the scene pass, once everything drawn beyond the water is down.
    ///
    /// Draws out of view are left out of the plan. Returns every tile of still
    /// water and column of running water, in view or not, for the renderer to
    /// divide the scene's blended surfaces by.
    pub fn prepare(
        &mut self,
        water: &dyn WaterScene,
        view: &WaterView,
    ) -> EngineResult<Vec<WaterPatch>> {
        self.plan.clear();
        self.sync(water)?;
        let mut patches = Vec::new();
        let volume = ViewVolume::new(&view.view, &view.projection, 1.0);
        let extent = CHUNK_COLUMNS as f32 * COLUMN_SIZE;
        // Whether a tile of water at `level` is in view.
        let in_view = |tile: (i32, i32), level: f32, swell: f32| {
            let pad = swell + TILE_HEIGHT_PAD;
            let min = Point3::new(tile.0 as f32 * extent, level - pad, tile.1 as f32 * extent);
            let max = min + Vector3::new(extent, 2.0 * pad, extent);
            volume.contains_box(&AABB::new(min, max))
        };
        if self.mesh.draws.is_empty()
            && self.ocean.draws.is_empty()
            && self.rivers.mesh().draws.is_empty()
        {
            return Ok(patches);
        }
        self.patches.sync(water);
        patches.extend(self.patches.patches());
        let layers = self.upload_ripples(water)?;
        self.upload_wind(water.wind())?;
        self.upload_chop(view.time)?;
        let clock = water.clock();
        let body = |id: SurfaceId, level: f32, tile: [f32; 4]| {
            let swell = water.swell(id);
            [
                level,
                swell.amplitude,
                swell.phase,
                clock,
                tile[0],
                tile[1],
                tile[2],
                tile[3],
            ]
        };

        for (surface, built) in [
            (WaterSurface::Basins, &self.mesh),
            (WaterSurface::Ocean, &self.ocean),
        ] {
            for draw in &built.draws {
                let Some(level) = water.level(draw.body) else {
                    continue;
                };
                // The sea past the map's edges is no tile: it reaches the
                // horizon all round, so it is always drawn.
                if draw.tile != RING_TILE {
                    patches.push(WaterPatch::tile(draw.tile.x, draw.tile.z, level));
                    // A tile whose ripples are awake is drawn fine, below.
                    if layers.contains_key(&(draw.tile.x, draw.tile.z, draw.body)) {
                        continue;
                    }
                    if !in_view(
                        (draw.tile.x, draw.tile.z),
                        level,
                        water.swell(draw.body).amplitude,
                    ) {
                        continue;
                    }
                }
                self.plan.push(PlannedDraw {
                    surface,
                    constants: body(draw.body, level, [0.0; 4]),
                    first_index: draw.first_index,
                    index_count: draw.index_count,
                });
            }
        }

        // A surface whose chunk's ripples are awake reads them from its
        // tile's layer, about the tile's corner.
        let rippling: FxHashMap<SurfaceId, (usize, i32, i32)> = layers
            .iter()
            .filter_map(|(&(tx, tz, _), t)| t.surface.map(|id| (id, (t.layer, tx, tz))))
            .collect();
        let sea = water.sea();
        let (swell, sea_level) = sea.map_or((Swell::default(), 0.0), |s| (s.swell, s.level));
        let river = |id: SurfaceId| {
            let (layer, tx, tz) = rippling
                .get(&id)
                .map_or((-1.0, 0, 0), |&(layer, tx, tz)| (layer as f32, tx, tz));
            [
                layer,
                swell.amplitude,
                swell.phase,
                clock,
                sea_level,
                SEA_BAND,
                tx as f32 * extent,
                tz as f32 * extent,
            ]
        };
        // Each surface whose box, raised and lowered as far as swell and
        // ripples move it, the camera sees, its falls with it.
        let pad = Vector3::new(
            RIVER_SIDE_PAD,
            swell.amplitude + TILE_HEIGHT_PAD,
            RIVER_SIDE_PAD,
        );
        let rivers = &self.rivers;
        let seen: FxHashSet<SurfaceId> = rivers
            .mesh()
            .draws
            .iter()
            .filter(|draw| {
                let Some(bounds) = rivers.bounds(draw.id) else {
                    return false;
                };
                let padded = AABB::new(bounds.min - pad, bounds.max + pad);
                volume.contains_box(&padded)
            })
            .map(|draw| draw.id)
            .collect();
        for draw in self
            .rivers
            .mesh()
            .draws
            .iter()
            .filter(|d| d.index_count > 0 && seen.contains(&d.id))
        {
            self.plan.push(PlannedDraw {
                surface: WaterSurface::Rivers,
                constants: river(draw.id),
                first_index: draw.first_index,
                index_count: draw.index_count,
            });
        }

        let mut tiles: Vec<(&(i32, i32, SurfaceId), &RippleDraw)> = layers.iter().collect();
        tiles.sort_by_key(|(key, _)| **key);
        for (&(tx, tz, _), ripple) in tiles {
            if ripple.surface.is_some() {
                continue;
            }
            if !in_view((tx, tz), ripple.level, ripple.swell.amplitude) {
                continue;
            }
            let tile = [
                tx as f32 * extent,
                tz as f32 * extent,
                ripple.layer as f32,
                ripple.sealed as f32,
            ];
            self.plan.push(PlannedDraw {
                surface: WaterSurface::Ripples,
                constants: [
                    ripple.level,
                    ripple.swell.amplitude,
                    ripple.swell.phase,
                    clock,
                    tile[0],
                    tile[1],
                    tile[2],
                    tile[3],
                ],
                first_index: 0,
                index_count: self.fine_indices,
            });
        }

        // Falling water is blended over every surface, so over the pool it
        // falls into, and over other falls, the farthest first. Each hangs
        // from its own surface, and moves with its ripples.
        for run in far_to_near(rivers.mesh(), &seen, view.camera) {
            self.plan.push(PlannedDraw {
                surface: WaterSurface::Falls,
                constants: river(run.surface),
                first_index: run.first_index,
                index_count: run.index_count,
            });
        }

        self.view = Some(*view);
        Ok(patches)
    }

    /// Whether [`Self::prepare`] left anything to draw this frame.
    pub fn is_empty(&self) -> bool {
        self.plan.is_empty()
    }

    /// Record the planned draws. They sample the refraction target through
    /// set 0, which must hold this frame's scene by now.
    pub fn record(&self, cb: vk::CommandBuffer) {
        let Some(view) = self.view.filter(|_| !self.plan.is_empty()) else {
            return;
        };
        let device = &self.device.device;
        unsafe {
            let mut vertex_push_data = [0u8; 128];
            vertex_push_data[0..64].copy_from_slice(bytemuck_cast_slice(view.view.as_slice()));
            vertex_push_data[64..128]
                .copy_from_slice(bytemuck_cast_slice(view.projection.as_slice()));
            device.cmd_push_constants(
                cb,
                self.pipeline.layout(),
                vk::ShaderStageFlags::VERTEX,
                0,
                &vertex_push_data,
            );
            device.cmd_push_constants(
                cb,
                self.pipeline.layout(),
                vk::ShaderStageFlags::FRAGMENT,
                FRAGMENT_PUSH_OFFSET,
                bytemuck_cast_slice(&view.fragment_constants()),
            );

            // Set 0: the refraction target's colour and depth; set 1: this
            // slot's ripple tiles and wind map.
            device.cmd_bind_descriptor_sets(
                cb,
                vk::PipelineBindPoint::GRAPHICS,
                self.pipeline.layout(),
                0,
                &[
                    self.pipeline.descriptor_set(),
                    self.ripple_slots[self.slot].set,
                ],
                &[],
            );

            let mut bound = None;
            for draw in &self.plan {
                if bound != Some(draw.surface) {
                    let Some(buffers) = self.buffers(draw.surface) else {
                        continue;
                    };
                    device.cmd_bind_pipeline(
                        cb,
                        vk::PipelineBindPoint::GRAPHICS,
                        self.pipeline_for(draw.surface),
                    );
                    buffers.bind(device, cb);
                    bound = Some(draw.surface);
                }
                device.cmd_push_constants(
                    cb,
                    self.pipeline.layout(),
                    vk::ShaderStageFlags::VERTEX,
                    BODY_PUSH_OFFSET,
                    bytemuck_cast_slice(&draw.constants),
                );
                device.cmd_draw_indexed(cb, draw.index_count, 1, draw.first_index, 0, 0);
            }
        }
    }

    /// The buffers a surface's draws index into, in this frame's slot.
    fn buffers(&self, surface: WaterSurface) -> Option<&StreamedMesh> {
        match surface {
            WaterSurface::Basins => self.slots[self.slot].buffers.as_ref(),
            WaterSurface::Ocean => self.ocean_slots[self.slot].buffers.as_ref(),
            WaterSurface::Rivers => self.river_slots[self.slot].buffers.as_ref(),
            WaterSurface::Falls => self.fall_slots[self.slot].buffers.as_ref(),
            WaterSurface::Ripples => Some(&self.fine_grid),
        }
    }

    fn pipeline_for(&self, surface: WaterSurface) -> vk::Pipeline {
        match surface {
            WaterSurface::Basins | WaterSurface::Ocean => self.pipeline.pipeline(),
            WaterSurface::Rivers => self.pipeline.river_pipeline(),
            WaterSurface::Ripples => self.pipeline.fine_pipeline(),
            WaterSurface::Falls => self.pipeline.fall_pipeline(),
        }
    }
}

impl WaterRenderer {
    /// Write this frame's awake ripple tiles into the slot's storage buffer.
    /// Returns how to draw each, keyed by (tile x, tile z, body).
    fn upload_ripples(
        &self,
        water: &dyn WaterScene,
    ) -> EngineResult<FxHashMap<(i32, i32, SurfaceId), RippleDraw>> {
        let mut layers = FxHashMap::default();
        let tiles = water.ripple_tiles();
        if tiles.is_empty() {
            return Ok(layers);
        }
        // A tile left undrawn would be drawn coarse while its neighbours
        // leave their edges open to its ripples.
        debug_assert!(
            tiles.len() <= ripple_layers(),
            "{} ripple tiles awake, storage for {}",
            tiles.len(),
            ripple_layers()
        );
        let buffer = &self.ripple_slots[self.slot].buffer;
        unsafe {
            let ptr = buffer.mapped()? as *mut f32;
            for (layer, tile) in tiles.iter().take(ripple_layers()).enumerate() {
                let base = ptr.add(layer * RIPPLE_TILE_STRIDE);
                tile.write_heights(std::slice::from_raw_parts_mut(base, PADDED_CELLS_PER_TILE));
                std::ptr::copy_nonoverlapping(
                    tile.floors.as_ptr(),
                    base.add(PADDED_CELLS_PER_TILE),
                    COLUMNS_PER_CHUNK,
                );
                std::ptr::copy_nonoverlapping(
                    tile.corners.as_ptr(),
                    base.add(PADDED_CELLS_PER_TILE + COLUMNS_PER_CHUNK),
                    TILE_CORNERS * TILE_CORNERS,
                );
                layers.insert(
                    (tile.tile.x, tile.tile.z, tile.body),
                    RippleDraw {
                        layer,
                        sealed: tile.sealed,
                        level: tile.level,
                        swell: tile.swell,
                        surface: tile.surface,
                    },
                );
            }
        }
        Ok(layers)
    }
}

impl WaterRenderer {
    /// Bring this frame slot's wind map up to date, growing its buffer if the
    /// map has outgrown it. The slot's last frame has finished, so its buffer
    /// and set may be replaced.
    fn upload_wind(&mut self, wind: Option<&WindExposure>) -> EngineResult<()> {
        let key = wind.map(|w| w.version);
        let slot = &mut self.ripple_slots[self.slot];
        if slot.wind_written == Some(key) {
            return Ok(());
        }
        let texels = wind.map_or(0, |w| w.peak.len());
        let bytes = wind_bytes(texels);
        if bytes > slot.wind_capacity {
            slot.wind = ManagedBuffer::new(
                Arc::clone(&self.device),
                bytes,
                vk::BufferUsageFlags::STORAGE_BUFFER,
                vk::MemoryPropertyFlags::HOST_VISIBLE | vk::MemoryPropertyFlags::HOST_COHERENT,
            )?;
            slot.wind_capacity = bytes;
            self.pipeline
                .point_storage(slot.set, WIND_BINDING, slot.wind.buffer, bytes);
        }
        let header: [f32; WIND_HEADER] = match wind {
            Some(w) => [
                w.origin.0,
                w.origin.1,
                1.0 / TEXEL_SIZE,
                w.width as f32,
                w.depth as f32,
                w.beyond,
                0.0,
                0.0,
            ],
            None => [
                0.0,
                0.0,
                1.0,
                0.0,
                0.0,
                peak_wavelength(FETCH_CAP),
                0.0,
                0.0,
            ],
        };
        unsafe {
            let ptr = slot.wind.mapped()? as *mut f32;
            std::ptr::copy_nonoverlapping(header.as_ptr(), ptr, WIND_HEADER);
            if let Some(w) = wind {
                std::ptr::copy_nonoverlapping(w.peak.as_ptr(), ptr.add(WIND_HEADER), texels);
            }
        }
        slot.wind_written = Some(key);
        Ok(())
    }
}

impl WaterRenderer {
    /// Write the chop's tiles at `time` into this frame slot, whose last
    /// frame has finished.
    fn upload_chop(&mut self, time: f32) -> EngineResult<()> {
        let spans = self.chop.spans();
        let longest = self.chop.longest();
        let mut header = [0.0f32; CHOP_HEADER];
        for b in 0..CHOP_BANDS {
            header[4 * b] = CHOP_TILE_TEXELS as f32 / spans[b];
            header[4 * b + 1] = longest[b];
        }
        let slopes = self.chop.at(time);
        let slot = &mut self.ripple_slots[self.slot];
        unsafe {
            let ptr = slot.chop.mapped()? as *mut f32;
            std::ptr::copy_nonoverlapping(header.as_ptr(), ptr, CHOP_HEADER);
            std::ptr::copy_nonoverlapping(
                slopes.as_ptr() as *const f32,
                ptr.add(CHOP_HEADER),
                2 * slopes.len(),
            );
        }
        Ok(())
    }
}

/// The bodies of falling water of the surfaces `seen` in `mesh`, the farthest
/// from `camera` first. Those of one surface that follow on in the indices too
/// are one.
fn far_to_near(mesh: &RiverMesh, seen: &FxHashSet<SurfaceId>, camera: Vector3<f32>) -> Vec<Sheet> {
    let distance =
        |sheet: &Sheet| (mesh.falls[sheet.middle as usize].position.coords - camera).norm_squared();
    let mut sheets: Vec<(f32, Sheet)> = (mesh.sheets.iter())
        .filter(|sheet| seen.contains(&sheet.surface))
        .map(|sheet| (distance(sheet), *sheet))
        .collect();
    sheets.sort_by(|(a, _), (b, _)| b.total_cmp(a));
    let mut runs: Vec<Sheet> = Vec::new();
    for (_, sheet) in sheets {
        match runs.last_mut() {
            Some(run)
                if run.surface == sheet.surface
                    && run.first_index + run.index_count == sheet.first_index =>
            {
                run.index_count += sheet.index_count;
            }
            _ => runs.push(sheet),
        }
    }
    runs
}

/// Bytes a wind map of `texels` texels takes, with its header.
fn wind_bytes(texels: usize) -> vk::DeviceSize {
    ((WIND_HEADER + texels.max(1)) * std::mem::size_of::<f32>()) as vk::DeviceSize
}

/// Bring a frame slot's buffers up to a mesh version, growing them with
/// headroom when the mesh has outgrown them.
fn upload_slot<V: Copy>(
    device: &Arc<ManagedDevice>,
    slot: &mut SlotMesh,
    version: u64,
    vertices: &[V],
    indices: &[u32],
) -> EngineResult<()> {
    if slot.version == version {
        return Ok(());
    }
    let needed = (vertices.len(), indices.len());
    if slot.buffers.is_none() || needed.0 > slot.capacity.0 || needed.1 > slot.capacity.1 {
        let capacity = (
            (needed.0 + needed.0 / 4).max(1024),
            (needed.1 + needed.1 / 4).max(1536),
        );
        slot.buffers = Some(StreamedMesh::new(
            device,
            (capacity.0 * std::mem::size_of::<V>()) as vk::DeviceSize,
            (capacity.1 * std::mem::size_of::<u32>()) as vk::DeviceSize,
        )?);
        slot.capacity = capacity;
    }
    if let Some(buffers) = &slot.buffers {
        buffers.upload(vertices, indices)?;
    }
    slot.version = version;
    Ok(())
}

/// The fine grid over one tile: 65 × 65 vertices across 8 m.
fn fine_grid() -> (Vec<FineVertex>, Vec<u32>) {
    let extent = CHUNK_COLUMNS as f32 * COLUMN_SIZE;
    let step = extent / (FINE_SIDE - 1) as f32;
    let mut vertices = Vec::with_capacity(FINE_SIDE * FINE_SIDE);
    for k in 0..FINE_SIDE {
        for i in 0..FINE_SIDE {
            vertices.push(FineVertex {
                local: Vector2::new(i as f32 * step, k as f32 * step),
            });
        }
    }
    let at = |i: usize, k: usize| (k * FINE_SIDE + i) as u32;
    let mut indices = Vec::with_capacity((FINE_SIDE - 1) * (FINE_SIDE - 1) * 6);
    for k in 0..FINE_SIDE - 1 {
        for i in 0..FINE_SIDE - 1 {
            let (a, b, c, d) = (at(i, k), at(i + 1, k), at(i + 1, k + 1), at(i, k + 1));
            indices.extend_from_slice(&[a, d, c, a, c, b]);
        }
    }
    (vertices, indices)
}

/// Helper to cast a slice of f32 to bytes.
fn bytemuck_cast_slice(slice: &[f32]) -> &[u8] {
    unsafe {
        std::slice::from_raw_parts(
            slice.as_ptr() as *const u8,
            slice.len() * std::mem::size_of::<f32>(),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rendering::water::FallVertex;

    #[test]
    fn falling_water_is_drawn_farthest_first() {
        // Bodies of falling water a metre apart along x: three of one surface,
        // one of the next, and one of a surface out of view.
        let (near, next, hidden) = (SurfaceId(1), SurfaceId(2), SurfaceId(3));
        let mut mesh = RiverMesh::default();
        for (i, surface) in [near, near, near, next, hidden].into_iter().enumerate() {
            mesh.falls.push(FallVertex {
                position: Point3::new(i as f32, 0.0, 0.0),
                ..FallVertex::default()
            });
            let first = mesh.fall_indices.len() as u32;
            mesh.fall_indices.extend([i as u32; 6]);
            mesh.add_sheet(surface, first, i as u32);
        }
        let seen = FxHashSet::from_iter([near, next]);
        let from = |x: f32| -> Vec<(SurfaceId, u32, u32)> {
            far_to_near(&mesh, &seen, Vector3::new(x, 0.0, 0.0))
                .iter()
                .map(|run| (run.surface, run.first_index, run.index_count))
                .collect()
        };
        assert_eq!(
            from(-5.0),
            [(next, 18, 6), (near, 12, 6), (near, 6, 6), (near, 0, 6)]
        );
        assert_eq!(
            from(5.0),
            [(near, 0, 18), (next, 18, 6)],
            "one run a surface"
        );
    }
}
