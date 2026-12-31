//! Hand-laid fields for the field's own tests: most of them one chunk, one
//! span to a column.

use crate::water::geometry::{
    Column, RemapEntry, Span, SpanChunk, SpanChunkCoord, SpanGraph, SpanIndex, SpanRef, SpanRemap,
    CHUNK_COLUMNS, COLUMNS_PER_CHUNK,
};

use super::activity;
use super::cells::FieldCells;
use super::conduits;
use super::faces::{lay_faces, link_faces, Axis, FaceRef, SeaBoundary};
use super::open_sea;
use super::remap::{carry, Carried};
use super::solver::FieldSolver;

/// Ground no water in a test reaches the top of.
pub const RIM: f32 = 100.0;

/// A span under open sky, its floor level at `bed`.
pub fn open(bed: f32) -> Span {
    Span {
        floor_c: bed,
        bed,
        quarters: [bed; 4],
        floor_min: bed,
        floor_max: bed,
        ceiling: f32::INFINITY,
    }
}

/// A span under a roof at `ceiling`, its floor level at `bed`.
pub fn roofed(bed: f32, ceiling: f32) -> Span {
    Span {
        ceiling,
        ..open(bed)
    }
}

/// One chunk whose column (i, k) holds `span(i, k)`, awake, with faces
/// laid. Its edges give onto the void.
pub fn chunk_of(span: impl Fn(i32, i32) -> Span) -> (SpanGraph, FieldCells) {
    stacked(|i, k| vec![span(i, k)])
}

/// `chunk_of`, with column (i, k) holding every span of `spans(i, k)`,
/// bottom to top: ground over a cave. `cell` does not find its cells;
/// `FieldCells::index` does.
pub fn stacked(spans: impl Fn(i32, i32) -> Vec<Span>) -> (SpanGraph, FieldCells) {
    chunks_of(1, 1, None, spans)
}

/// `stacked` over `width` by `length` chunks, every one of them awake, with
/// the `sea`, if any, beyond their edges.
pub fn chunks_of(
    width: i32,
    length: i32,
    sea: Option<SeaBoundary>,
    spans: impl Fn(i32, i32) -> Vec<Span>,
) -> (SpanGraph, FieldCells) {
    let first = SpanChunkCoord { x: 0, z: 0 };
    let last = SpanChunkCoord {
        x: width - 1,
        z: length - 1,
    };
    let mut graph = SpanGraph::new(first, last);
    for (z, x) in (0..length).flat_map(|z| (0..width).map(move |x| (z, x))) {
        let coord = SpanChunkCoord { x, z };
        let columns: Vec<Vec<Span>> = (0..COLUMNS_PER_CHUNK)
            .map(|local| coord.column(local))
            .map(|column| spans(column.i, column.k))
            .collect();
        graph.replace_chunk(coord, SpanChunk::from_columns(&columns, 1));
    }
    let mut cells = FieldCells::build(&graph);
    let all: Vec<usize> = (0..cells.len()).collect();
    for &slot in &all {
        lay_faces(&mut cells, slot, &graph, sea);
        cells.wake(slot);
    }
    link_faces(&mut cells, &all);
    open_sea::chart(&mut cells, sea);
    (graph, cells)
}

/// What came of running a field.
pub struct Ran {
    /// How many times each chunk woke.
    pub woke: Vec<u32>,
    /// The volume let out of it, m³.
    pub sunk: f64,
}

/// Step the water of `cells` for `seconds`, putting to sleep what comes to
/// rest, with `each` acting on it before every step of `dt` seconds.
pub fn run(cells: &mut FieldCells, seconds: f32, each: impl Fn(&mut FieldCells, f32)) -> Ran {
    let dt = 1.0 / 60.0;
    let mut solver = FieldSolver::default();
    let mut ran = Ran {
        woke: vec![0; cells.len()],
        sunk: 0.0,
    };
    for _ in 0..(seconds / dt) as usize {
        each(cells, dt);
        let was: Vec<bool> = (0..cells.len()).map(|slot| cells.awake(slot)).collect();
        let stepped = solver.step(cells, dt);
        ran.sunk += stepped.stats.boundary_out + activity::settle(cells, dt);
        conduits::find(cells, &stepped.pressed);
        for (slot, was) in was.into_iter().enumerate() {
            ran.woke[slot] += (cells.awake(slot) && !was) as u32;
        }
    }
    ran
}

/// `chunk_of`, walled in: the columns round its edge are high ground,
/// unless `open_east`, which leaves its +x edge onto the void.
pub fn basin(open_east: bool, span: impl Fn(i32, i32) -> Span) -> (SpanGraph, FieldCells) {
    let last = CHUNK_COLUMNS - 1;
    chunk_of(|i, k| {
        let rim = i == 0 || k == 0 || k == last || (i == last && !open_east);
        if rim {
            open(RIM)
        } else {
            span(i, k)
        }
    })
}

/// Carry the one chunk of `chunk_of` across an edit that opens a cave under
/// its first column. No other ground changes, but the chunk is laid out
/// again, and every cell comes one later in it than it was.
pub fn undermine(graph: &mut SpanGraph, cells: &mut FieldCells) -> Carried {
    let first = Column::new(0, 0);
    let old = *graph.span(SpanRef::key(first, 0));
    let columns: Vec<Vec<Span>> = (0..COLUMNS_PER_CHUNK)
        .map(|local| first.chunk().column(local))
        .map(|column| {
            let cave = (column == first).then(|| roofed(old.bed - 3.0, old.bed - 1.0));
            (cave.into_iter())
                .chain(graph.spans(column).iter().copied())
                .collect()
        })
        .collect();
    graph.replace_chunk(first.chunk(), SpanChunk::from_columns(&columns, 2));
    let remap = SpanRemap {
        columns: vec![first],
        entries: vec![RemapEntry {
            column: first,
            old_ordinal: 0,
            old,
            new_ordinal: Some(1),
            rests: true,
        }],
        chunks: vec![first.chunk()],
    };
    carry(cells, graph, &remap, None)
}

/// The cell of column (i, k) of the one chunk.
pub fn cell(i: i32, k: i32) -> SpanIndex {
    SpanIndex {
        slot: 0,
        flat: (k * CHUNK_COLUMNS + i) as u32,
    }
}

/// Stand water `depth` deep in the cell `at`.
pub fn stand(cells: &mut FieldCells, at: SpanIndex, depth: f64) {
    *cells.depth_mut(at) = depth;
}

/// Every face of the one chunk.
pub fn every_face(cells: &FieldCells) -> Vec<FaceRef> {
    (0..cells.ground[0].faces.len() as u32)
        .map(|index| FaceRef { slot: 0, index })
        .collect()
}

/// The +x face of the cell `at`.
pub fn face_east_of(cells: &FieldCells, at: SpanIndex) -> FaceRef {
    (every_face(cells).into_iter())
        .find(|&face| cells.owner(face) == at && cells.face(face).axis == Axis::X)
        .expect("a face to the +x side")
}

/// The +x face of the cell of column (i, k) of the one chunk.
pub fn face_east(cells: &FieldCells, i: i32, k: i32) -> FaceRef {
    face_east_of(cells, cell(i, k))
}
