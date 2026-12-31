//! The field's cells, one per span, and the water in them and over the faces
//! between them, chunk by chunk.
//!
//! ```text
//!   ground     floors, roofs, and which cells each face joins: an edit lays
//!              it, a step only reads it
//!   water      each cell's depth, foam and current
//!   flow       each face's discharge, and what falls over it
//!   activity   which chunks a step steps
//! ```
//!
//! The four are held apart so that a pass can write one of them chunk by
//! chunk while it reads the others: a step's passes each write only their
//! chunk's own, and gather what crosses its borders from the faces that
//! reach into it (`ChunkGround::inbound`).
//!
//! Cells lie as the chunk's spans do, so an edit that rebuilds a chunk
//! rebuilds only that chunk's cells. The ground is the field's own copy, so
//! that the water can be carried across a rebuild after the graph has already
//! replaced the chunk.

use nalgebra::Vector2;
use smallvec::SmallVec;

use crate::water::geometry::{
    Column, SpanChunkCoord, SpanGraph, SpanIndex, SpanRef, CHUNK_COLUMNS, COLUMN_SIZE,
};

use super::activity::Activity;
use super::conduits::Conduit;
use super::faces::{Face, FaceRef, Flight, Push, Standing, DIP_OPENS};
use super::ground::ChunkGround;

/// Plan area of one cell, m².
pub const CELL_AREA: f64 = (COLUMN_SIZE * COLUMN_SIZE) as f64;

/// How near its ceiling a cell's water must stand for the cell to be full,
/// m.
pub const FULL_SLACK: f64 = 5.0e-3;

/// One chunk's water, by cell.
#[derive(Debug, Clone, Default)]
pub struct ChunkWater {
    /// Over the cell's bed, m.
    pub depth: Vec<f64>,
    /// Foam riding the water (`super::foam`): 0 for none, 1 for water covered
    /// with it, more where it lies thicker.
    pub foam: Vec<f32>,
    /// Depth-averaged velocity, m/s: x and z, as of the last step whose water
    /// moved here.
    pub velocity: Vec<Vector2<f32>>,
}

impl ChunkWater {
    /// No water in any of `cells` cells.
    pub fn dry(cells: usize) -> Self {
        Self {
            depth: vec![0.0; cells],
            foam: vec![0.0; cells],
            velocity: vec![Vector2::zeros(); cells],
        }
    }

    /// Water held by the chunk, m³.
    pub fn volume(&self) -> f64 {
        self.depth.iter().sum::<f64>() * CELL_AREA
    }
}

/// The water running over one chunk's own faces.
#[derive(Debug, Clone, Default)]
pub struct ChunkFlow {
    /// Discharge per metre of face, m²/s, by face: positive from its `a` to
    /// its `b`.
    pub q: Vec<f32>,
    /// ... and by boundary face: positive outwards.
    pub out: Vec<f32>,
    /// By face: where its water goes instead of into the cell across it,
    /// while it falls (`super::falls`): an index into `flights`.
    pub flight: Vec<Option<u32>>,
    /// By face: the conduit it is a face of while its water runs full under
    /// its roof (`super::conduits`), an index into `FieldCells::conduits`.
    /// Its discharge is then the conduit's, not the momentum law's.
    pub conduit: Vec<Option<u32>>,
    /// The water each falling face has sent into the air, as the falls were
    /// last found. An edit that lays the faces again leaves them until the
    /// falls have taken what they hold.
    pub flights: Vec<Flight>,
}

impl ChunkFlow {
    /// Stand all the water still over `faces` faces and `boundary` boundary
    /// faces, laid out afresh.
    pub fn relay(&mut self, faces: usize, boundary: usize) {
        self.q = vec![0.0; faces];
        self.out = vec![0.0; boundary];
        self.flight = vec![None; faces];
        self.conduit = vec![None; faces];
    }
}

/// Every chunk's cells, in the graph's slot order.
#[derive(Debug, Clone)]
pub struct FieldCells {
    pub(super) ground: Vec<ChunkGround>,
    pub(super) water: Vec<ChunkWater>,
    pub(super) flow: Vec<ChunkFlow>,
    pub(super) activity: Vec<Activity>,
    /// The momentum falling water lands with, as the falls were last found.
    pub(super) pushes: Vec<Push>,
    /// The runs of faces whose water moves as one column under a roof
    /// (`ChunkFlow::conduit` counts into these), as they were last found.
    pub(super) conduits: Vec<Conduit>,
    /// Per slot: how many times its chunk's cells have been laid out again,
    /// after which a `SpanIndex` into it means a different cell.
    generations: Vec<u32>,
    /// Coordinate of the first chunk, and the graph's width in chunks.
    origin: SpanChunkCoord,
    width: i32,
}

impl FieldCells {
    /// Dry cells over every span in the graph, their faces still to be laid.
    pub fn build(graph: &SpanGraph) -> Self {
        let ground: Vec<ChunkGround> = graph
            .chunk_coords()
            .enumerate()
            .map(|(slot, coord)| ChunkGround::from_spans(coord, graph.chunk_at_slot(slot)))
            .collect();
        let (min, max) = graph.column_bounds();
        let count = ground.len();
        Self {
            water: (ground.iter())
                .map(|chunk| ChunkWater::dry(chunk.len()))
                .collect(),
            flow: vec![ChunkFlow::default(); count],
            activity: (ground.iter())
                .map(|chunk| Activity::asleep(&vec![0.0; chunk.len()]))
                .collect(),
            pushes: Vec::new(),
            conduits: Vec::new(),
            generations: vec![0; count],
            origin: ground.first().map_or(min.chunk(), |c| c.coord),
            width: (max.i - min.i + 1) / CHUNK_COLUMNS,
            ground,
        }
    }

    /// The graph's width in chunks.
    pub fn width(&self) -> i32 {
        self.width
    }

    /// How many chunks there are.
    pub fn len(&self) -> usize {
        self.ground.len()
    }

    pub fn is_empty(&self) -> bool {
        self.ground.is_empty()
    }

    /// The ground of the chunk in a slot.
    pub fn ground(&self, slot: usize) -> &ChunkGround {
        &self.ground[slot]
    }

    /// The water of the chunk in a slot.
    pub fn water(&self, slot: usize) -> &ChunkWater {
        &self.water[slot]
    }

    /// The water running over the faces of the chunk in a slot.
    pub fn flow(&self, slot: usize) -> &ChunkFlow {
        &self.flow[slot]
    }

    /// The slots of the chunks to a chunk's +x and +z, which its own faces
    /// reach into.
    pub fn beyond(&self, slot: usize) -> impl Iterator<Item = usize> {
        let width = self.width.max(1) as usize;
        let east = (slot % width + 1 < width).then_some(slot + 1);
        let north = Some(slot + width).filter(|&north| north < self.len());
        [east, north].into_iter().flatten()
    }

    /// The slots of the chunks to a chunk's −z and −x, whose faces reach into
    /// it.
    pub fn behind(&self, slot: usize) -> impl Iterator<Item = usize> {
        let width = self.width.max(1) as usize;
        let west = (slot % width > 0).then(|| slot - 1);
        [slot.checked_sub(width), west].into_iter().flatten()
    }

    /// Whether the flow law steps a face: one side of it is awake.
    pub fn steps(&self, at: FaceRef) -> bool {
        self.awake(at.slot as usize) || self.awake(self.face(at).b.slot as usize)
    }

    /// Whether a face may carry water: the flow law steps it, or a conduit
    /// drives it.
    pub fn runs(&self, at: FaceRef) -> bool {
        self.in_conduit(at) || self.steps(at)
    }

    /// Whether a step steps the chunk in a slot.
    pub fn awake(&self, slot: usize) -> bool {
        self.activity[slot].awake
    }

    /// The slots of the chunks awake.
    pub fn awake_slots(&self) -> impl Iterator<Item = usize> + '_ {
        (0..self.len()).filter(|&slot| self.awake(slot))
    }

    /// Wake a chunk, by slot.
    pub fn wake(&mut self, slot: usize) {
        self.activity[slot].wake();
    }

    /// How many times a slot's cells have been laid out again.
    pub fn generation(&self, slot: usize) -> u32 {
        self.generations[slot]
    }

    /// Put fresh ground in a slot, dry, as an edit lays it out again. Returns
    /// the ground and the water that were there.
    pub fn relay(&mut self, slot: usize, fresh: ChunkGround) -> (ChunkGround, ChunkWater) {
        self.generations[slot] = self.generations[slot].wrapping_add(1);
        let dry = ChunkWater::dry(fresh.len());
        (
            std::mem::replace(&mut self.ground[slot], fresh),
            std::mem::replace(&mut self.water[slot], dry),
        )
    }

    /// The slot of a chunk coordinate, if it is in the field.
    pub fn slot_of(&self, coord: SpanChunkCoord) -> Option<usize> {
        let x = coord.x - self.origin.x;
        let z = coord.z - self.origin.z;
        let depth = self.len() as i32 / self.width.max(1);
        (x >= 0 && z >= 0 && x < self.width && z < depth).then(|| (z * self.width + x) as usize)
    }

    /// The cell of a span in a column, if there is one.
    pub fn index(&self, graph: &SpanGraph, column: Column, ordinal: u8) -> Option<SpanIndex> {
        let slot = graph.slot(column.chunk())?;
        let flat = self.ground[slot].flat(column.local_index(), ordinal)?;
        Some(SpanIndex {
            slot: slot as u32,
            flat: flat as u32,
        })
    }

    /// The span a cell is.
    pub fn span(&self, at: SpanIndex) -> SpanRef {
        let chunk = &self.ground[at.slot as usize];
        let (local, ordinal) = chunk.column_of(at.flat as usize);
        SpanRef::key(chunk.coord.column(local), ordinal)
    }

    pub fn depth(&self, at: SpanIndex) -> f64 {
        self.water[at.slot as usize].depth[at.flat as usize]
    }

    pub(super) fn depth_mut(&mut self, at: SpanIndex) -> &mut f64 {
        &mut self.water[at.slot as usize].depth[at.flat as usize]
    }

    pub fn bed(&self, at: SpanIndex) -> f32 {
        self.ground[at.slot as usize].bed[at.flat as usize]
    }

    pub fn ceiling(&self, at: SpanIndex) -> f32 {
        self.ground[at.slot as usize].ceiling[at.flat as usize]
    }

    pub fn surface(&self, at: SpanIndex) -> f64 {
        self.bed(at) as f64 + self.depth(at)
    }

    /// How a cell's water stands.
    pub fn standing(&self, at: SpanIndex) -> Standing {
        let depth = self.depth(at);
        Standing {
            surface: self.bed(at) as f64 + depth,
            depth,
        }
    }

    /// How high the water of a cell stands against `face`, one of its own, m:
    /// at its surface, but where the face opens below the cell's bed no higher
    /// than it fills the dip there. A dry ledge over a hole puts no head on it.
    pub fn level_at(&self, at: SpanIndex, face: &Face) -> f64 {
        let filled = face.floor as f64 + self.depth(at) / DIP_OPENS as f64;
        self.surface(at).min(filled)
    }

    /// Foam riding a cell's water (`ChunkWater::foam`).
    pub fn foam(&self, at: SpanIndex) -> f32 {
        self.water[at.slot as usize].foam[at.flat as usize]
    }

    /// Depth-averaged velocity in a cell, m/s, x and z.
    pub fn velocity(&self, at: SpanIndex) -> Vector2<f32> {
        self.water[at.slot as usize].velocity[at.flat as usize]
    }

    /// How much deeper a cell's water can stand before it meets its
    /// ceiling, m: without end under open sky, and none, or less, where it
    /// is pressed against its roof.
    pub fn room(&self, at: SpanIndex) -> f64 {
        self.ground[at.slot as usize].headroom(at.flat as usize) - self.depth(at)
    }

    /// Whether a cell's water is pressed against its ceiling: it has no
    /// surface, and no air for water to fall into.
    pub fn full(&self, at: SpanIndex) -> bool {
        self.room(at) <= FULL_SLACK
    }

    /// Every face the chunk in a slot owns.
    pub fn faces(&self, slot: usize) -> impl Iterator<Item = FaceRef> {
        (0..self.ground[slot].faces.len() as u32).map(move |index| FaceRef {
            slot: slot as u32,
            index,
        })
    }

    /// Every face round the cells of the chunk in a slot: those it owns, and
    /// those that reach into it.
    pub fn faces_round(&self, slot: usize) -> impl Iterator<Item = FaceRef> + '_ {
        let inbound = self.ground[slot].inbound.iter();
        self.faces(slot).chain(inbound.map(|inbound| inbound.face))
    }

    /// A face, which must be one of those laid now.
    pub fn face(&self, at: FaceRef) -> &Face {
        &self.ground[at.slot as usize].faces[at.index as usize]
    }

    /// The cell that owns a face.
    pub fn owner(&self, at: FaceRef) -> SpanIndex {
        SpanIndex {
            slot: at.slot,
            flat: self.face(at).a,
        }
    }

    /// How deep water flows through a face (`Face::flow_depth`).
    pub fn flow_depth(&self, at: FaceRef) -> f32 {
        let face = self.face(at);
        face.flow_depth(self.standing(self.owner(at)), self.standing(face.b))
    }

    /// Whether a face is one of a conduit's (`Conduit`).
    pub fn in_conduit(&self, at: FaceRef) -> bool {
        self.flow[at.slot as usize].conduit[at.index as usize].is_some()
    }

    /// The discharge over a face, m²/s: positive from its `a` to its `b`.
    pub fn q(&self, at: FaceRef) -> f32 {
        self.flow[at.slot as usize].q[at.index as usize]
    }

    pub(super) fn q_mut(&mut self, at: FaceRef) -> &mut f32 {
        &mut self.flow[at.slot as usize].q[at.index as usize]
    }

    /// Water held by every cell, m³.
    pub fn volume(&self) -> f64 {
        self.water.iter().map(ChunkWater::volume).sum()
    }

    /// Pour `volume` m³ into the cells `into`, each an equal share, but no
    /// more into a cell under a roof than it has room for: what one cannot
    /// take, the others share. Returns what none of them had room for.
    pub(super) fn pour_into(&mut self, into: &[SpanIndex], volume: f64) -> f64 {
        self.pour_up_to(into, volume, f64::INFINITY)
    }

    /// `pour_into`, but no cell taking more than `most` m deep.
    pub(super) fn pour_up_to(&mut self, into: &[SpanIndex], volume: f64, most: f64) -> f64 {
        let mut left = volume.max(0.0);
        // Each cell, and how deep it may still take, m.
        let mut taking: SmallVec<[(SpanIndex, f64); 8]> = (into.iter())
            .map(|&cell| (cell, self.room(cell).max(0.0).min(most)))
            .collect();
        while left > 0.0 && !taking.is_empty() {
            let each = left / taking.len() as f64 / CELL_AREA;
            let offered = taking.len();
            let mut given = 0.0;
            taking.retain(|(cell, room)| {
                let taken = each.min(*room);
                *room -= taken;
                *self.depth_mut(*cell) += taken;
                given += taken * CELL_AREA;
                taken == each
            });
            if taking.len() == offered {
                return 0.0;
            }
            left -= given;
        }
        left.max(0.0)
    }
}

#[cfg(test)]
mod tests {
    use crate::water::field::testing::{cell, chunk_of, open, roofed};

    #[test]
    fn water_poured_under_a_roof_stands_no_deeper_than_it_has_room_for() {
        let (_, mut cells) = chunk_of(|i, _| if i == 5 { roofed(0.0, 1.0) } else { open(0.0) });
        // 1 m³ over two cells is 2 m in each; the roofed one has room for 1.
        let left = cells.pour_into(&[cell(5, 5), cell(6, 5)], 1.0);
        assert_eq!(left, 0.0);
        assert!((cells.depth(cell(5, 5)) - 1.0).abs() < 1.0e-9);
        assert!(
            (cells.depth(cell(6, 5)) - 3.0).abs() < 1.0e-9,
            "the open one takes what the other could not"
        );
        let left = cells.pour_into(&[cell(5, 5)], 0.5);
        assert!((left - 0.5).abs() < 1.0e-9, "none where there is no room");
        assert!(cells.full(cell(5, 5)) && cells.room(cell(5, 5)).abs() < 1.0e-9);
    }
}
