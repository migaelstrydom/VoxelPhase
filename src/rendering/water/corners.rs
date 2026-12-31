//! Which waters meet at each corner of the lattice.
//!
//! ```text
//!   four columns meet at a corner, up to a cell or more in each:
//!
//!     A │ B      the surface runs on from A to B and from B to C, and over
//!     ──●──      the edge between A and D water falls: A, B and C are one
//!     D │ C      water, D is another, and each lays the corner once
//! ```
//!
//! Every square and shore of a water that touches the corner is laid to that
//! one place, so they meet; and two waters that part there are parted for
//! all their cells alike, whichever of them is asked.

use smallvec::SmallVec;

use crate::water::field::Axis;
use crate::water::geometry::{SpanIndex, CHUNK_COLUMNS};

use super::hood::Hood;

/// Corners along each side of a chunk.
const SIDE: i32 = CHUNK_COLUMNS + 1;

/// The four columns round a corner, going round it, from the corner.
pub(super) const ROUND: [(i32, i32); 4] = [(-1, -1), (0, -1), (0, 0), (-1, 0)];

/// The cells drawn round one corner, and which of them are one water there.
#[derive(Debug, Clone, Default)]
struct Meeting {
    cells: SmallVec<[SpanIndex; 4]>,
    /// By cell: its water, named by the first of its cells.
    water: SmallVec<[u8; 4]>,
}

impl Meeting {
    fn place(&self, cell: SpanIndex) -> Option<usize> {
        self.cells.iter().position(|&c| c == cell)
    }

    /// The surface runs on between `a` and `b`: they are one water.
    fn join(&mut self, a: SpanIndex, b: SpanIndex) {
        let (Some(a), Some(b)) = (self.place(a), self.place(b)) else {
            return;
        };
        let (a, b) = (self.water[a], self.water[b]);
        let (first, other) = (a.min(b), a.max(b));
        for water in &mut self.water {
            if *water == other {
                *water = first;
            }
        }
    }
}

/// Every corner of a chunk's lattice.
pub(super) struct Corners {
    /// Row by row.
    meetings: Vec<Meeting>,
}

impl Corners {
    pub fn of(hood: &Hood) -> Self {
        let mut corners = Self {
            meetings: vec![Meeting::default(); (SIDE * SIDE) as usize],
        };
        for k in 0..SIDE {
            for i in 0..SIDE {
                let meeting = &mut corners.meetings[Self::index((i, k))];
                for (di, dk) in ROUND {
                    meeting.cells.extend_from_slice(hood.cells(i + di, k + dk));
                }
                meeting.water.extend(0..meeting.cells.len() as u8);
            }
        }
        for (a, b, (i, k), axis) in hood.joins() {
            // The corners at the two ends of the edge between them.
            let ends = match axis {
                Axis::X => [(i + 1, k), (i + 1, k + 1)],
                Axis::Z => [(i, k + 1), (i + 1, k + 1)],
            };
            for corner in ends {
                if (0..SIDE).contains(&corner.0) && (0..SIDE).contains(&corner.1) {
                    corners.meetings[Self::index(corner)].join(a, b);
                }
            }
        }
        corners
    }

    fn index((i, k): (i32, i32)) -> usize {
        (k * SIDE + i) as usize
    }

    /// The cells of `cell`'s water at `corner`, itself among them, in the
    /// field's order: whoever asks gets the same list. None if the cell does
    /// not touch the corner, or is not drawn.
    pub fn water(&self, corner: (i32, i32), cell: SpanIndex) -> Option<SmallVec<[SpanIndex; 4]>> {
        let meeting = &self.meetings[Self::index(corner)];
        let water = meeting.water[meeting.place(cell)?];
        let mut cells: SmallVec<[SpanIndex; 4]> = (meeting.cells.iter().zip(&meeting.water))
            .filter(|(_, &of)| of == water)
            .map(|(&cell, _)| cell)
            .collect();
        cells.sort_unstable_by_key(|at| (at.slot, at.flat));
        Some(cells)
    }
}
