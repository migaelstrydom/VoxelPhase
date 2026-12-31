//! The shallow-water field's surface, drawn through the river pipeline: one
//! surface per 8 m chunk, laid over every column of it.
//!
//! ```text
//!   DrawnWater ──▶ the chunk and the columns round it (`hood`)
//!              ──▶ which waters meet at each corner of the lattice (`corners`):
//!                  each lays the corner once, for every piece that touches it
//!   a column with water ──▶ a square between its corners, and a curtain hung
//!                           from each edge its water falls over (`lips`,
//!                           `curtain`)
//!   a dry one beside it ──▶ the water carried out over it (`shores`)
//!   a source landing    ──▶ a tube along its jet's arc, down to the water it
//!                           lands in (`jet`)
//! ```
//!
//! The mesher does not decide where a shore is: the draw does, to the pixel.
//! Nor does it decide where water falls: the field does, and what it says is
//! in the snapshot (`water::drawn`) everything here is laid from.
//!
//! Each vertex carries the water's own height there, its depth, its flow and
//! its foam, the means of the cells its corner joins, so the river shader's
//! flow mapping runs on the field's currents and runs smoothly across cells.
//! A surface is laid out when its shape changes; while only its water moves,
//! every vertex is read again from the cells it was laid from (`sources`).
//! Past the map's open edges, the sea runs out to the horizon as a ring.

use nalgebra::Vector2;
use rustc_hash::FxHashMap;
use smallvec::SmallVec;

use crate::water::drawn::{DrawnFall, DrawnWater};
use crate::water::field::{Fall, WaterField};
use crate::water::geometry::{Column, SpanIndex};
use crate::water::ids::SurfaceId;
use crate::water::surface::{Swell, WindExposure};
use crate::water::waves::{still_level, Sea, SurfaceWaves};
use crate::water::WaterWorld;

use super::corners::{Corners, ROUND};
use super::curtain::Lip;
use super::divide::WaterPatch;
use super::hood::Hood;
use super::ocean_ring::{append_ring, occupied_bounds, MapRect};
use super::river_mesh::RiverMesh;
use super::scene::{MeshKey, RippleTileView, WaterMesh, WaterScene};
use super::sources::{lay_falling, refresh, CurtainSource, Stand, VertexSource};

/// The sea past the map's edges, among the still surfaces: the only one.
const SEA_RING: SurfaceId = SurfaceId(0);

/// The field, as the water renderer sees it.
pub struct FieldScene<'a> {
    pub field: &'a WaterField,
    /// What its surface shows.
    pub drawn: &'a DrawnWater,
    /// Seconds simulated: the clock the drawn currents run on.
    pub clock: f32,
    /// The ripples and swell over the field, if it has any.
    pub waves: Option<&'a SurfaceWaves>,
}

impl<'a> FieldScene<'a> {
    /// The game's water, as drawn.
    pub fn of(world: &'a WaterWorld) -> Self {
        Self {
            field: world.field(),
            drawn: world.drawn(),
            clock: world.clock(),
            waves: Some(world.waves()),
        }
    }

    /// Each awake tile, drawn on its chunk's surface.
    fn ripple_views(&self) -> Vec<RippleTileView<'a>> {
        let Some(waves) = self.waves else {
            return Vec::new();
        };
        let ripples = waves.ripples();
        (ripples.active())
            .filter_map(|(&tile, _)| {
                let slot = self.field.cells().slot_of(tile)?;
                Some(RippleTileView {
                    tile,
                    surface: SurfaceId(slot as u32),
                    ripples,
                })
            })
            .collect()
    }
}

/// One chunk's surface, as it is laid.
pub(super) struct Laying<'a> {
    pub hood: Hood<'a>,
    pub corners: Corners,
    pub mesh: RiverMesh,
    /// The vertices at the corners laid so far, by corner and by the first
    /// cell of the water there.
    laid: FxHashMap<((i32, i32), SpanIndex), u32>,
}

impl Laying<'_> {
    /// Lay the surface of the chunk in `slot` out.
    fn chunk(scene: &FieldScene, slot: usize) -> RiverMesh {
        let hood = Hood::round(scene.field, scene.drawn, slot);
        let mut laying = Laying {
            corners: Corners::of(&hood),
            hood,
            mesh: RiverMesh::default(),
            laid: FxHashMap::default(),
        };
        laying.mesh.sources.shape = scene.drawn.shape(slot);
        if !laying.hood.is_dry() {
            for column in Hood::own_columns() {
                let cells: SmallVec<[SpanIndex; 2]> = laying.hood.cells(column.0, column.1).into();
                for cell in cells {
                    laying.square(column, cell);
                }
                laying.shores(column);
            }
        }
        // Water with no surface of its own still falls: a hole run full. Its
        // curtain hangs from its own arc.
        for DrawnFall { fall, .. } in scene.drawn.falls(slot) {
            if scene.drawn.cell(fall.from).surface.is_none() {
                laying.hang(fall, None);
            }
        }
        lay_falling(&mut laying.mesh, scene.field, scene.drawn, slot);
        laying.mesh
    }

    /// The surface's vertex where the water of `cell` lies at `corner`.
    ///
    /// # Panics
    ///
    /// If the cell is not drawn, or does not touch the corner.
    pub(super) fn corner(&mut self, corner: (i32, i32), cell: SpanIndex) -> u32 {
        let cells = (self.corners.water(corner, cell)).expect("a drawn cell touching the corner");
        if let Some(&vertex) = self.laid.get(&(corner, cells[0])) {
            return vertex;
        }
        let layout = self.hood.field.cells();
        let first = cells[0];
        let wet: SmallVec<[_; 4]> = cells.iter().map(|&at| layout.span(at).column).collect();
        // The dry ground this water stands over or against in the columns it
        // does not reach.
        let mut dry = SmallVec::new();
        for (di, dk) in ROUND {
            let column = self.hood.column(corner.0 + di, corner.1 + dk);
            if wet.contains(&column) {
                continue;
            }
            let Some(ground) = self.ground_under(first, column) else {
                continue;
            };
            let water = self.hood.drawn.cell(ground);
            if water.surface.is_none() && !water.full {
                dry.push(layout.bed(ground));
            }
        }
        let xz = self.hood.corner(corner.0, corner.1);
        let vertex = self.vertex(xz, VertexSource::Corner { cells, dry });
        self.laid.insert((corner, first), vertex);
        vertex
    }

    /// The cell of `column` whose span is at the height of `cell`'s water: over
    /// that water if it is open there, or resting on the rock it meets.
    pub(super) fn ground_under(&mut self, cell: SpanIndex, column: Column) -> Option<SpanIndex> {
        let (cells, graph) = (self.hood.field.cells(), self.hood.field.graph());
        let level = self.hood.drawn.cell(cell).surface?;
        let (span, within) = graph.band_at(column, level);
        self.stands(cell, None, within);
        cells.index(graph, column, span?.ordinal)
    }

    /// Whether the water of `cell` stands `by` over that of `other` or, with
    /// none, over that height.
    pub(super) fn stands_over(
        &mut self,
        cell: SpanIndex,
        other: Option<SpanIndex>,
        by: f32,
    ) -> bool {
        let surface = |at| self.hood.drawn.cell(at).surface.unwrap_or_default();
        let over = surface(cell) - other.map_or(0.0, surface) >= by;
        let within = if over {
            [by, f32::INFINITY]
        } else {
            [f32::NEG_INFINITY, by]
        };
        self.stands(cell, other, within);
        over
    }

    /// Note that the surface is laid out for water standing so.
    fn stands(&mut self, cell: SpanIndex, over: Option<SpanIndex>, within: [f32; 2]) {
        if within != [f32::NEG_INFINITY, f32::INFINITY] {
            self.mesh.sources.stands.push(Stand { cell, over, within });
        }
    }

    /// A new vertex of the surface at `xz`.
    pub(super) fn vertex(&mut self, xz: Vector2<f32>, source: VertexSource) -> u32 {
        let water = source.read(&self.mesh.vertices, self.hood.drawn);
        self.mesh.vertices.push(water.vertex(xz));
        self.mesh.sources.vertices.push(source);
        self.mesh.vertices.len() as u32 - 1
    }

    /// A new vertex midway between vertices `a` and `b`.
    pub(super) fn between(&mut self, a: u32, b: u32) -> u32 {
        let at = |v: u32| self.mesh.vertices[v as usize].xz;
        let xz = 0.5 * (at(a) + at(b));
        self.vertex(xz, VertexSource::Between([a, b]))
    }

    /// The triangles of a convex piece of surface with its vertices in order
    /// round it, fanned from the first, facing up.
    pub(super) fn polygon(&mut self, ring: &[u32]) {
        for pair in ring[1..].windows(2) {
            self.face_up([ring[0], pair[0], pair[1]]);
        }
    }

    /// Add a triangle of surface, wound to face up; nothing if it has no
    /// area.
    pub(super) fn face_up(&mut self, [a, b, c]: [u32; 3]) {
        let at = |v: u32| self.mesh.vertices[v as usize].xz;
        let (p, q, r) = (at(a), at(b), at(c));
        // The upward part of (q − p) × (r − p), with z for the second axis.
        let up = (q.y - p.y) * (r.x - p.x) - (q.x - p.x) * (r.y - p.y);
        if up > 1.0e-9 {
            self.mesh.indices.extend_from_slice(&[a, b, c]);
        } else if up < -1.0e-9 {
            self.mesh.indices.extend_from_slice(&[a, c, b]);
        }
    }

    /// Hang the curtain of `fall` from the surface's vertices along its lip.
    pub(super) fn hang(&mut self, fall: &Fall, lip: Option<Lip<u32>>) {
        self.mesh.sources.curtains.push(CurtainSource {
            fall: (fall.from, fall.direction),
            lip,
        });
    }
}

impl WaterScene for FieldScene<'_> {
    fn mesh_key(&self) -> MeshKey {
        Vec::new()
    }

    fn build_mesh(&self) -> WaterMesh {
        WaterMesh::default()
    }

    /// The sea's level, for its ring past the map's edges.
    fn level(&self, body: SurfaceId) -> Option<f32> {
        self.field
            .sea()
            .filter(|_| body == SEA_RING)
            .map(|sea| sea.level)
    }

    fn clock(&self) -> f32 {
        self.clock
    }

    /// The sea's swell, for its ring past the map's edges.
    fn swell(&self, body: SurfaceId) -> Swell {
        self.sea()
            .filter(|_| body == SEA_RING)
            .map_or(Swell::default(), |sea| sea.swell)
    }

    fn sea(&self) -> Option<Sea> {
        self.waves?.sea()
    }

    fn ripple_tiles(&self) -> Vec<RippleTileView<'_>> {
        self.ripple_views()
    }

    fn wind(&self) -> Option<&WindExposure> {
        self.waves.map(SurfaceWaves::exposure)
    }

    /// The chunk's tile at its level if its water stands still, else every
    /// drawn column at its surface.
    fn surface_patches(&self, id: SurfaceId) -> Vec<WaterPatch> {
        let (slot, cells) = (id.0 as usize, self.field.cells());
        if slot >= cells.len() {
            return Vec::new();
        }
        let chunk = cells.ground(slot);
        if let Some(level) = still_level(self.field, chunk.coord) {
            return vec![WaterPatch::tile(chunk.coord.x, chunk.coord.z, level)];
        }
        (self.drawn.cells(slot).iter().enumerate())
            .filter_map(|(flat, cell)| {
                let column = chunk.coord.column(chunk.column_of(flat).0);
                Some(WaterPatch::column(column, cell.surface?))
            })
            .collect()
    }

    fn ocean_key(&self) -> MeshKey {
        self.field
            .sea()
            .map(|_| (SEA_RING, 0))
            .into_iter()
            .collect()
    }

    /// The ring past the map's open edges only: the sea inside them is the
    /// field's own water.
    fn build_ocean(&self) -> WaterMesh {
        let mut mesh = WaterMesh::default();
        let graph = self.field.graph();
        if let (Some(sea), Some((min, max))) = (self.field.sea(), occupied_bounds(graph)) {
            let map = MapRect {
                i0: min.i,
                k0: min.k,
                i1: max.i + 1,
                k1: max.k + 1,
            };
            // The sea's edges run +x, +z, −x, −z; the ring's −x, +x, −z, +z.
            let open = [sea.open[2], sea.open[0], sea.open[3], sea.open[1]];
            append_ring(&mut mesh, SEA_RING, sea.level, map, open);
        }
        mesh
    }

    /// One surface per chunk, by slot.
    fn river_key(&self) -> MeshKey {
        (0..self.drawn.len())
            .map(|slot| (SurfaceId(slot as u32), self.drawn.version(slot)))
            .collect()
    }

    fn build_river(&self, id: SurfaceId) -> RiverMesh {
        let mut mesh = Laying::chunk(self, id.0 as usize);
        mesh.close(id);
        mesh
    }

    fn refresh_river(&self, id: SurfaceId, mesh: &mut RiverMesh) -> bool {
        refresh(mesh, self.field, self.drawn, id.0 as usize)
    }
}

impl WaterScene for WaterWorld {
    fn mesh_key(&self) -> MeshKey {
        FieldScene::of(self).mesh_key()
    }

    fn build_mesh(&self) -> WaterMesh {
        FieldScene::of(self).build_mesh()
    }

    fn level(&self, body: SurfaceId) -> Option<f32> {
        FieldScene::of(self).level(body)
    }

    fn clock(&self) -> f32 {
        FieldScene::of(self).clock()
    }

    fn swell(&self, body: SurfaceId) -> Swell {
        FieldScene::of(self).swell(body)
    }

    fn sea(&self) -> Option<Sea> {
        FieldScene::of(self).sea()
    }

    fn ripple_tiles(&self) -> Vec<RippleTileView<'_>> {
        FieldScene::of(self).ripple_views()
    }

    fn wind(&self) -> Option<&WindExposure> {
        Some(self.waves().exposure())
    }

    fn surface_patches(&self, id: SurfaceId) -> Vec<WaterPatch> {
        FieldScene::of(self).surface_patches(id)
    }

    fn ocean_key(&self) -> MeshKey {
        FieldScene::of(self).ocean_key()
    }

    fn build_ocean(&self) -> WaterMesh {
        FieldScene::of(self).build_ocean()
    }

    fn river_key(&self) -> MeshKey {
        FieldScene::of(self).river_key()
    }

    fn build_river(&self, id: SurfaceId) -> RiverMesh {
        FieldScene::of(self).build_river(id)
    }

    fn refresh_river(&self, id: SurfaceId, mesh: &mut RiverMesh) -> bool {
        FieldScene::of(self).refresh_river(id, mesh)
    }
}
