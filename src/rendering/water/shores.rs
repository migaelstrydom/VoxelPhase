//! The shores: water carried out over the dry columns beside it.
//!
//! Nothing here decides where a shore is. The surface reaches past it, over
//! the whole of each dry column beside water, and the draw finds it to the
//! pixel: the terrain hides the surface wherever the ground stands above the
//! water, and where the water is shallow `water.frag` fades it as the ground
//! behind it, read from the scene's depth, comes up to it.
//!
//! ```text
//!   ●───────●─ ─ ─ ─○      ● where the water beside the column lays the
//!   │ water │  dry  ┆        surface, on a square's own corners
//!   ●───────●─ ─ ─ ─○      ○ no water comes there: as at the ● beside it
//! ```
//!
//! A dry column is one piece for each water that washes it, laid from the
//! column's own corners as that water lays them, so it meets every square
//! and every other shore round it. Two waters far apart in height beside one
//! column, as on either side of a dyke, are two pieces.
//!
//! Where the middle of a column, or most of it, is rock at the water's height,
//! the water is carried just past the middle, to end in the rock and not come
//! out through the far side of a thin wall or over a drop beside it. Where the
//! ground slopes up from under it, or lies just under it and it has yet to run
//! out over it, it goes all the way across. Over ground further down it is not
//! carried at all: it is about to fall there, and would hang in the air. It
//! thins to nothing on its way.

use smallvec::{smallvec, SmallVec};

use crate::water::geometry::{SpanIndex, ORTHOGONAL};

use super::corners::ROUND;
use super::field_mesher::Laying;
use super::hood::CORNERS;
use super::lips::EDGE_CORNERS;
use super::sources::VertexSource;

/// How near in height two waters beside a dry column stand for one piece to
/// cover it, from the one to the other, m.
const ONE_WATER: f32 = 0.2;

/// How far below the water beside it the highest ground of a dry column may
/// lie for the water to be carried out over it, m.
const DROP: f32 = 0.5;

/// How far across a dry column water is carried, as a share of its width: all
/// the way, or, where the middle is rock, just past it.
const ACROSS: f32 = 1.0;
const INTO_ROCK: f32 = 0.6;

/// For each corner of a column's square, the step to the column diagonal to
/// it there.
const DIAGONALS: [(i32, i32); 4] = [(-1, -1), (1, -1), (1, 1), (-1, 1)];

/// A shore over a dry column.
#[derive(Debug, Clone)]
struct Piece {
    /// The surface's vertices at the column's corners, where its water comes.
    corners: [Option<u32>; 4],
    /// The cells whose water it is.
    cells: SmallVec<[SpanIndex; 4]>,
    /// How far across the column it goes, as a share of the column's width.
    reach: f32,
}

impl Piece {
    /// Whether the two are laid to one vertex at some corner, if they meet at
    /// any; none if they do not.
    fn shares(&self, other: &Self) -> Option<bool> {
        let mut both = (self.corners.iter().zip(&other.corners)).filter_map(|(a, b)| a.zip(*b));
        let (a, b) = both.next()?;
        Some(a == b && both.all(|(a, b)| a == b))
    }

    fn add(&mut self, other: Self) {
        for (corner, from) in self.corners.iter_mut().zip(other.corners) {
            *corner = corner.or(from);
        }
        self.cells.extend(other.cells);
        self.reach = self.reach.max(other.reach);
    }
}

impl Laying<'_> {
    /// Carry the water round column (i, k) out over it, where it is dry.
    pub(super) fn shores(&mut self, (i, k): (i32, i32)) {
        let mut pieces: SmallVec<[Piece; 2]> = SmallVec::new();
        for (direction, step) in ORTHOGONAL.iter().enumerate() {
            // The column's edge towards the water, whose corners the water's
            // own square has too. Its water goes over it the other way.
            let (ends, over) = (EDGE_CORNERS[direction], (direction + 2) % 4);
            let beside: SmallVec<[SpanIndex; 2]> = self.hood.cells(i + step.di, k + step.dk).into();
            for cell in beside {
                if self.pours(cell, over) {
                    continue;
                }
                if let Some(reach) = self.reach((i, k), &ends, cell) {
                    self.wash((i, k), &ends, cell, reach, &mut pieces);
                }
            }
        }
        for (corner, (di, dk)) in DIAGONALS.into_iter().enumerate() {
            let beside: SmallVec<[SpanIndex; 2]> = self.hood.cells(i + di, k + dk).into();
            for cell in beside {
                if self.lip_ends_at((i, k), corner, cell) {
                    continue;
                }
                if let Some(reach) = self.reach((i, k), &[corner], cell) {
                    self.wash((i, k), &[corner], cell, reach, &mut pieces);
                }
            }
        }
        for piece in pieces {
            self.lay((i, k), &piece);
        }
    }

    /// Lay a shore over column (i, k): from each corner its water comes to, as
    /// far as it reaches towards those it does not.
    ///
    /// ```text
    ///   all the way        from one side      from two sides     from a corner
    ///   ●─ ─ ─ ─○          ○─ ─ ─ ─○          ●─ ─○              ○─ ─○
    ///   │       ┆          ┆       ┆          │   ┆              ┆   ┆
    ///   │       ┆          │       │          │   ○─ ─○          │   ┆
    ///   ●───────●          ●───────●          ●───────●          ●─ ─○
    /// ```
    fn lay(&mut self, (i, k): (i32, i32), piece: &Piece) {
        let lattice = CORNERS.map(|(di, dk)| self.hood.corner(i + di, k + dk));
        let came = |corner: usize| piece.corners[corner % 4];
        // The vertex `reach` of the way out from one corner to another.
        let mut out = |from: usize, to: usize, near: SmallVec<[u32; 2]>| {
            let (from, to) = (lattice[from % 4], lattice[to % 4]);
            let xz = from + (to - from) * piece.reach;
            self.vertex(xz, VertexSource::Shore { near })
        };
        let mut ring: SmallVec<[u32; 8]> = SmallVec::new();
        // The corner every other can be seen from.
        let mut first = None;
        for corner in 0..4 {
            if let Some(vertex) = came(corner) {
                ring.push(vertex);
                continue;
            }
            let (before, across, after) = (corner + 3, corner + 2, corner + 1);
            if piece.reach == ACROSS {
                let beside = [before, after].into_iter().filter_map(came).collect();
                let near = Some(beside).filter(|beside: &SmallVec<_>| !beside.is_empty());
                let near = near.unwrap_or_else(|| came(across).into_iter().collect());
                ring.push(out(across, corner, near));
                continue;
            }
            if let Some(near) = came(before) {
                ring.push(out(before, corner, smallvec![near]));
            }
            // Between two sides, and opposite a corner alone.
            if let Some(near) = came(across) {
                if came(before).is_some() == came(after).is_some() {
                    first = Some(near);
                    ring.push(out(across, corner, smallvec![near]));
                }
            }
            if let Some(near) = came(after) {
                ring.push(out(after, corner, smallvec![near]));
            }
        }
        let first = ring.iter().position(|&vertex| Some(vertex) == first);
        ring.rotate_left(first.unwrap_or(0));
        self.polygon(&ring);
    }

    /// Carry `cell`'s water out over column (i, k) from its `corners` as far as
    /// `reach`, as one with those of `pieces` it is one with.
    fn wash(
        &mut self,
        (i, k): (i32, i32),
        corners: &[usize],
        cell: SpanIndex,
        reach: f32,
        pieces: &mut SmallVec<[Piece; 2]>,
    ) {
        let mut piece = Piece {
            corners: [None; 4],
            cells: SmallVec::from_slice(&[cell]),
            reach,
        };
        for &corner in corners {
            let (di, dk) = CORNERS[corner];
            piece.corners[corner] = Some(self.corner((i + di, k + dk), cell));
        }
        let mut at = 0;
        while at < pieces.len() {
            if self.are_one(&piece, &pieces[at]) {
                piece.add(pieces.remove(at));
                at = 0;
            } else {
                at += 1;
            }
        }
        pieces.push(piece);
    }

    /// Whether two shores of a column are one: laid to the same vertices, or,
    /// where they do not meet, standing about as high.
    fn are_one(&mut self, piece: &Piece, other: &Piece) -> bool {
        piece.shares(other).unwrap_or_else(|| {
            piece.cells.iter().any(|&a| {
                (other.cells.iter()).any(|&b| {
                    !self.stands_over(a, Some(b), ONE_WATER)
                        && !self.stands_over(b, Some(a), ONE_WATER)
                })
            })
        })
    }

    /// How far across column `over` the water of `cell`, which touches it at
    /// its `corners`, is carried, as a share of the column's width; none where
    /// it is not: over its own water, over other water, and over a drop.
    fn reach(&mut self, over: (i32, i32), corners: &[usize], cell: SpanIndex) -> Option<f32> {
        let runs_on = corners.iter().any(|&corner| {
            let (di, dk) = CORNERS[corner];
            let water = self.corners.water((over.0 + di, over.1 + dk), cell);
            let there = self.hood.cells(over.0, over.1);
            there
                .iter()
                .any(|at| water.as_ref().is_some_and(|water| water.contains(at)))
        });
        if runs_on {
            return None;
        }
        let graph = self.hood.field.graph();
        let column = self.hood.column(over.0, over.1);
        let Some(at) = self.ground_under(cell, column) else {
            // Rock; or no ground there nor anywhere under it, the void past a
            // floating island's rim, where no bank stands and nothing would
            // hide one.
            let rock = !graph.spans(column).is_empty()
                && self.stands_over(cell, None, graph.underside(column));
            return rock.then_some(INTO_ROCK);
        };
        let water = *self.hood.drawn.cell(at);
        if water.full {
            return Some(ACROSS);
        }
        let ground = *graph.span(self.hood.field.cells().span(at));
        if !self.stands_over(cell, None, ground.floor_c.max(ground.bed)) {
            return Some(INTO_ROCK);
        }
        let near = !self.stands_over(cell, None, ground.floor_max + DROP);
        (water.surface.is_none() && near).then_some(ACROSS)
    }

    /// Whether `cell`'s water goes over its edge in `direction`.
    fn pours(&self, cell: SpanIndex, direction: usize) -> bool {
        let fall = self.hood.drawn.fall(cell, direction);
        fall.is_some_and(|fall| fall.fall.spent.is_none())
    }

    /// Whether the water of `cell`, which touches column (i, k) at its
    /// `corner` alone, goes over an edge that ends there: it ends at that lip,
    /// and the column is beside the fall.
    fn lip_ends_at(&self, (i, k): (i32, i32), corner: usize, cell: SpanIndex) -> bool {
        let (ci, ck) = (i + CORNERS[corner].0, k + CORNERS[corner].1);
        let Some(water) = self.corners.water((ci, ck), cell) else {
            return false;
        };
        ROUND.into_iter().any(|(di, dk)| {
            // The edges of that column that end at the corner.
            let edges = [if di < 0 { 0 } else { 2 }, if dk < 0 { 1 } else { 3 }];
            let there = self.hood.cells(ci + di, ck + dk);
            (there.iter().filter(|at| water.contains(at)))
                .any(|&at| edges.iter().any(|&direction| self.pours(at, direction)))
        })
    }
}
