//! One chunk's ground, as the water lies on it: its cells' floors and roofs
//! and the faces between them. An edit lays it out again (`remap`); a step
//! only reads it.

use crate::water::geometry::{SpanChunk, SpanChunkCoord, COLUMNS_PER_CHUNK};

use super::faces::{BoundaryFace, Face, Inbound};

#[derive(Debug, Clone)]
pub struct ChunkGround {
    pub coord: SpanChunkCoord,
    /// `offsets[c]..offsets[c + 1]` are column `c`'s cells, bottom to top, as
    /// the chunk's spans were when the cells were built.
    pub offsets: Vec<u32>,
    /// The floor water rests on, per cell (`Span::bed`): that under most of the
    /// column.
    pub bed: Vec<f32>,
    /// Ceiling at the column centre, per cell; infinite under open sky.
    pub ceiling: Vec<f32>,
    /// Faces to the +x and +z neighbours, each owned by the cell on its −
    /// side, so every face between two cells is held exactly once. They lie
    /// in the order of their owners.
    pub faces: Vec<Face>,
    /// Faces through which water leaves the field: open map edges onto the
    /// sea, and edges onto the void.
    pub boundary: Vec<BoundaryFace>,
    /// The faces of the chunks to its −z and −x that reach into its cells, in
    /// that order and then their own. With its own faces, all the water that
    /// comes into its cells or leaves them.
    pub inbound: Vec<Inbound>,
    /// Whether any of its cells lies under a roof.
    pub roofed: bool,
    /// The most faces any one of its cells has, the map's edge among them.
    pub crowd: u32,
    /// The level of the sea, m, where the chunk is open sea (`open_sea`).
    pub sea: Option<f64>,
}

impl ChunkGround {
    /// The ground of a span chunk, its faces still to be laid.
    pub fn from_spans(coord: SpanChunkCoord, chunk: &SpanChunk) -> Self {
        let mut offsets = Vec::with_capacity(COLUMNS_PER_CHUNK + 1);
        let mut bed = Vec::with_capacity(chunk.span_count());
        let mut ceiling = Vec::with_capacity(chunk.span_count());
        offsets.push(0);
        for local in 0..COLUMNS_PER_CHUNK {
            for span in chunk.column_spans(local) {
                bed.push(span.bed);
                ceiling.push(span.ceiling);
            }
            offsets.push(bed.len() as u32);
        }
        Self {
            coord,
            offsets,
            roofed: ceiling.iter().any(|ceiling| ceiling.is_finite()),
            bed,
            ceiling,
            faces: Vec::new(),
            boundary: Vec::new(),
            inbound: Vec::new(),
            crowd: 0,
            sea: None,
        }
    }

    /// How many cells it has.
    pub fn len(&self) -> usize {
        self.bed.len()
    }

    pub fn is_empty(&self) -> bool {
        self.bed.is_empty()
    }

    /// The flat index of a column's `ordinal`-th cell.
    pub fn flat(&self, local: usize, ordinal: u8) -> Option<usize> {
        let column = self.column(local);
        let index = column.start + ordinal as usize;
        column.contains(&index).then_some(index)
    }

    /// The cells of a column, bottom to top, by flat index.
    pub fn column(&self, local: usize) -> std::ops::Range<usize> {
        self.offsets[local] as usize..self.offsets[local + 1] as usize
    }

    /// The column-local index and ordinal of every cell, in flat order.
    pub fn cell_columns(&self) -> impl Iterator<Item = (usize, u8)> + '_ {
        (0..COLUMNS_PER_CHUNK).flat_map(move |local| {
            let count = self.column(local).len();
            (0..count).map(move |ordinal| (local, ordinal as u8))
        })
    }

    /// The column-local index and ordinal of a cell.
    pub fn column_of(&self, flat: usize) -> (usize, u8) {
        let local = self.offsets.partition_point(|&o| o as usize <= flat) - 1;
        (local, (flat - self.offsets[local] as usize) as u8)
    }

    /// The height between a cell's floor and its roof, m.
    pub fn headroom(&self, flat: usize) -> f64 {
        (self.ceiling[flat] - self.bed[flat]) as f64
    }
}
