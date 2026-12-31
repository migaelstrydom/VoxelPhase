//! A chunk and the ring of columns round it: every column its surface is laid
//! from, and the cells drawn in each.
//!
//! Columns are named from the chunk's own first one: 0 to 15 along each axis
//! are the chunk's, −1 and 16 its neighbours'.

use nalgebra::Vector2;
use smallvec::SmallVec;

use crate::water::drawn::DrawnWater;
use crate::water::field::{Axis, WaterField};
use crate::water::geometry::{
    Column, SpanChunkCoord, SpanIndex, CHUNK_COLUMNS, COLUMNS_PER_CHUNK, COLUMN_SIZE,
};

/// Columns along each side of the hood.
const SIDE: i32 = CHUNK_COLUMNS + 2;

/// The columns in and round one chunk.
pub(super) struct Hood<'a> {
    pub field: &'a WaterField,
    pub drawn: &'a DrawnWater,
    /// The chunk's coordinate.
    chunk: SpanChunkCoord,
    /// By column, row by row from (−1, −1): the cells drawn there, from the
    /// lowest up.
    cells: Vec<SmallVec<[SpanIndex; 2]>>,
}

impl<'a> Hood<'a> {
    /// The hood of the chunk in `slot`.
    pub fn round(field: &'a WaterField, drawn: &'a DrawnWater, slot: usize) -> Self {
        let chunk = field.cells().chunks[slot].coord;
        let mut hood = Self {
            field,
            drawn,
            chunk,
            cells: vec![SmallVec::new(); (SIDE * SIDE) as usize],
        };
        for (near, locals) in hood.strips() {
            let layout = &field.cells().chunks[near];
            for local in locals {
                let (i, k) = hood.place(near, local);
                let cells = (layout.offsets[local]..layout.offsets[local + 1])
                    .map(|flat| SpanIndex {
                        slot: near as u32,
                        flat,
                    })
                    .filter(|&at| drawn.cell(at).surface.is_some())
                    .collect();
                hood.cells[Self::index(i, k)] = cells;
            }
        }
        hood
    }

    /// The chunk itself and those round it, each with those of its columns,
    /// by chunk-local index, that lie in the hood.
    fn strips(&self) -> Vec<(usize, Vec<usize>)> {
        let last = CHUNK_COLUMNS - 1;
        let range = |side: i32| match side {
            -1 => last..last + 1,
            0 => 0..CHUNK_COLUMNS,
            _ => 0..1,
        };
        let mut strips = Vec::with_capacity(9);
        for (dx, dz) in (-1..=1).flat_map(|dz| (-1..=1).map(move |dx| (dx, dz))) {
            let near = SpanChunkCoord {
                x: self.chunk.x + dx,
                z: self.chunk.z + dz,
            };
            if let Some(slot) = self.field.cells().slot_of(near) {
                let locals = range(dz)
                    .flat_map(|k| range(dx).map(move |i| (k * CHUNK_COLUMNS + i) as usize))
                    .collect();
                strips.push((slot, locals));
            }
        }
        strips
    }

    /// The hood's name for a column of the chunk in `slot`.
    fn place(&self, slot: usize, local: usize) -> (i32, i32) {
        let near = self.field.cells().chunks[slot].coord;
        let local = local as i32;
        (
            (near.x - self.chunk.x) * CHUNK_COLUMNS + local % CHUNK_COLUMNS,
            (near.z - self.chunk.z) * CHUNK_COLUMNS + local / CHUNK_COLUMNS,
        )
    }

    fn index(i: i32, k: i32) -> usize {
        ((k + 1) * SIDE + i + 1) as usize
    }

    /// The cells drawn in column (i, k), from the lowest up.
    pub fn cells(&self, i: i32, k: i32) -> &[SpanIndex] {
        &self.cells[Self::index(i, k)]
    }

    /// Whether no water is drawn in the chunk nor right beside it.
    pub fn is_dry(&self) -> bool {
        self.cells.iter().all(|cells| cells.is_empty())
    }

    /// Column (i, k) on the world's lattice.
    pub fn column(&self, i: i32, k: i32) -> Column {
        Column::new(
            self.chunk.x * CHUNK_COLUMNS + i,
            self.chunk.z * CHUNK_COLUMNS + k,
        )
    }

    /// Where the corner at the least end of column (i, k) lies, x and z, m.
    pub fn corner(&self, i: i32, k: i32) -> Vector2<f32> {
        let (x, z) = self.column(i, k).min_corner();
        Vector2::new(x, z)
    }

    /// The columns of the chunk itself.
    pub fn own_columns() -> impl Iterator<Item = (i32, i32)> {
        (0..COLUMNS_PER_CHUNK as i32).map(|local| (local % CHUNK_COLUMNS, local / CHUNK_COLUMNS))
    }

    /// Every face between two columns of the hood that the surface runs on
    /// across: the cells it joins, the column of the first, and which way the
    /// second lies.
    pub fn joins(&self) -> impl Iterator<Item = (SpanIndex, SpanIndex, (i32, i32), Axis)> + '_ {
        self.strips().into_iter().flat_map(move |(slot, locals)| {
            let chunk = &self.field.cells().chunks[slot];
            let runs_on = self.drawn.runs_on(slot);
            locals.into_iter().flat_map(move |local| {
                let (i, k) = self.place(slot, local);
                let first = chunk
                    .faces
                    .partition_point(|face| face.a < chunk.offsets[local]);
                (chunk.faces[first..].iter().zip(&runs_on[first..]))
                    .take_while(move |(face, _)| face.a < chunk.offsets[local + 1])
                    .filter(move |(face, &on)| {
                        on && match face.axis {
                            Axis::X => i < SIDE - 2,
                            Axis::Z => k < SIDE - 2,
                        }
                    })
                    .map(move |(face, _)| {
                        let a = SpanIndex {
                            slot: slot as u32,
                            flat: face.a,
                        };
                        (a, face.b, (i, k), face.axis)
                    })
            })
        })
    }
}

/// The corners of a column's square, counter-clockwise from its least, in
/// columns from it.
pub(super) const CORNERS: [(i32, i32); 4] = [(0, 0), (1, 0), (1, 1), (0, 1)];

/// How wide a column is, m.
pub(super) const WIDE: f32 = COLUMN_SIZE;
