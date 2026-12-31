//! Which chunks round a chunk draw a change in it.

use crate::water::geometry::{SpanChunkCoord, CHUNK_COLUMNS, ORTHOGONAL};

/// A chunk's coordinate and the eight round it, each with the side it lies
/// on, −1 to 1 along each axis.
pub(super) fn around(coord: SpanChunkCoord) -> impl Iterator<Item = ((i32, i32), SpanChunkCoord)> {
    (-1..=1).flat_map(move |dz| {
        (-1..=1).map(move |dx| {
            let near = SpanChunkCoord {
                x: coord.x + dx,
                z: coord.z + dz,
            };
            ((dx, dz), near)
        })
    })
}

/// The four chunks a chunk shares an edge with.
pub(super) fn beside(coord: SpanChunkCoord) -> impl Iterator<Item = SpanChunkCoord> {
    ORTHOGONAL.iter().map(move |step| SpanChunkCoord {
        x: coord.x + step.di,
        z: coord.z + step.dk,
    })
}

/// Which of the chunks round a chunk draw a change in it: the chunk itself,
/// and those whose border it reaches.
#[derive(Debug, Clone, Copy)]
pub(super) struct Sides {
    /// Indexed by `d + 1` for d in −1..=1, per axis: whether a changed
    /// column lies on that border (index 1, the chunk itself, always does).
    x: [bool; 3],
    z: [bool; 3],
}

impl Sides {
    /// The chunk alone.
    pub(super) const OWN: Self = Self {
        x: [false, true, false],
        z: [false, true, false],
    };
    pub(super) const ALL: Self = Self {
        x: [true, true, true],
        z: [true, true, true],
    };

    /// Where the column at chunk-local index `local` lies, along each axis.
    fn place(local: usize) -> (usize, usize) {
        let across = CHUNK_COLUMNS as usize;
        (local % across, local / across)
    }

    /// Whether that column lies on a border.
    pub(super) fn on_border(local: usize) -> bool {
        let (i, k) = Self::place(local);
        let last = CHUNK_COLUMNS as usize - 1;
        i == 0 || k == 0 || i == last || k == last
    }

    /// Note a change in that column.
    pub(super) fn add(&mut self, local: usize) {
        let (i, k) = Self::place(local);
        let last = CHUNK_COLUMNS as usize - 1;
        self.x[0] |= i == 0;
        self.x[2] |= i == last;
        self.z[0] |= k == 0;
        self.z[2] |= k == last;
    }

    /// Whether the chunk on side `(dx, dz)` draws a change.
    pub(super) fn reaches(&self, (dx, dz): (i32, i32)) -> bool {
        self.x[(dx + 1) as usize] && self.z[(dz + 1) as usize]
    }
}
