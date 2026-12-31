//! What a fall goes over: a face, the map's edge, or, once its water has
//! stopped, nothing.

use crate::water::field::cells::FieldCells;
use crate::water::field::faces::{face_between, Axis, FaceRef};
use crate::water::field::remap::Renames;
use crate::water::geometry::SpanIndex;

/// What a fall goes over.
#[derive(Debug, Clone, Copy)]
pub(super) enum Edge {
    /// A face (by its owning chunk's slot and its place there), to the cell
    /// across it, sending its water into `flight` (an index into its chunk's
    /// `ChunkFlow::flights`) once it is followed down.
    Face {
        slot: u32,
        index: u32,
        below: SpanIndex,
        flight: Option<u32>,
    },
    /// The map's edge, down to the water at `level`, or into the void
    /// where there is none.
    Map { level: f32, void: bool },
    /// Nothing any more: it is spent.
    Spent,
}

impl Edge {
    /// The flight of the face it is, once its fall has been followed down:
    /// the slot of its chunk, and its place in `ChunkFlow::flights` there.
    pub(super) fn flight(&self) -> Option<(u32, u32)> {
        match *self {
            Edge::Face { slot, flight, .. } => Some((slot, flight?)),
            Edge::Map { .. } | Edge::Spent => None,
        }
    }

    /// The same edge of the cell now called `from`, as an edit has left it:
    /// spent, where the face it was is gone.
    pub(super) fn renamed(self, cells: &FieldCells, from: SpanIndex, renames: &Renames) -> Self {
        let Edge::Face { below, .. } = self else {
            return self;
        };
        let face = |below| Some((below, face_between(cells, from, below)?));
        match renames.now(below).and_then(face) {
            Some((below, FaceRef { slot, index })) => Edge::Face {
                slot,
                index,
                below,
                flight: None,
            },
            None => Edge::Spent,
        }
    }
}

/// The index into `ORTHOGONAL` of the step along `axis` in the way of
/// `sign`.
pub(super) fn direction_of(axis: Axis, sign: f32) -> u8 {
    match (axis, sign > 0.0) {
        (Axis::X, true) => 0,
        (Axis::Z, true) => 1,
        (Axis::X, false) => 2,
        (Axis::Z, false) => 3,
    }
}
