//! The grid a skin is cut from: where its points are, and the stretches it is
//! taken in.
//!
//! A form has hundreds of lumps, of which a few make a difference in any one
//! place, and most of its grid is nowhere near its surface. So a grid is taken
//! a tract at a time, and each tract a block at a time, with only the lumps
//! that count there ([`Clay::near`](super::Clay::near)).

use nalgebra::Vector3;

use super::region::Region;

/// Cells to a side of a block.
pub(super) const BLOCK: usize = 4;
/// Blocks to a side of a tract.
pub(super) const TRACT: usize = 4;
/// Cells to a side of a tract.
pub(super) const TRACT_CELLS: usize = TRACT * BLOCK;

/// Most samples a skin's grid may span: past this the spacing is opened up.
const MOST_SAMPLES: usize = 60_000_000;

/// A cell of a grid, by the indices of its low corner.
pub(super) type Cell = (usize, usize, usize);

/// Where the points of a grid are.
pub(super) struct Grid {
    /// Its low corner.
    origin: Vector3<f32>,
    /// The side of a cell, m.
    pub h: f32,
    /// Cells along each axis: a whole number of blocks.
    pub cells: Vector3<usize>,
}

impl Grid {
    /// The grid of cells of `h` metres over the box from `low` to `high`,
    /// with a block or more to spare all round.
    pub fn over((low, high): (Vector3<f32>, Vector3<f32>), h: f32) -> Self {
        Self {
            origin: low - Vector3::repeat(BLOCK as f32 * h),
            h,
            cells: Self::cells_over(high - low, h).map(|n| n.div_ceil(BLOCK) * BLOCK),
        }
    }

    /// `h`, or if a grid of it over `extent` would be too big, the spacing
    /// of one that would not.
    pub fn opened(extent: Vector3<f32>, mut h: f32) -> f32 {
        let samples = |h| {
            Self::cells_over(extent, h)
                .iter()
                .map(|n| n + 1)
                .product::<usize>()
        };
        while samples(h) > MOST_SAMPLES {
            h *= 1.15;
        }
        h
    }

    /// Cells of `h` metres along each axis to span `extent` with a block to
    /// spare at either end.
    fn cells_over(extent: Vector3<f32>, h: f32) -> Vector3<usize> {
        extent.map(|side| (side / h).ceil() as usize + 2 * BLOCK)
    }

    pub fn point(&self, (x, y, z): Cell) -> Vector3<f32> {
        self.origin + Vector3::new(x as f32, y as f32, z as f32) * self.h
    }

    /// Tracts along each axis: enough to hold the points on the grid's high
    /// sides too.
    pub fn tracts(&self) -> Vector3<usize> {
        self.cells.map(|n| n / TRACT_CELLS + 1)
    }

    /// The region round the `side` cells to a side from `low`, and a cell
    /// more all round: whatever crosses an edge of those cells does it in
    /// here. A block's lies within its tract's.
    pub fn region_round(&self, low: Cell, side: usize) -> Region {
        let middle = Vector3::repeat(0.5 * side as f32 * self.h);
        Region::round_cube(self.point(low) + middle, (side + 2) as f32 * self.h)
    }
}

/// The low corner of the box that `cell` is in, of those of `side` cells to a
/// side that a grid is made up of.
pub(super) fn low_corner((x, y, z): Cell, side: usize) -> Cell {
    let low = |at: usize| at - at % side;
    (low(x), low(y), low(z))
}

/// The low corners of the `count` boxes to a side, each of `side` cells to a
/// side, from `low`: along x first, then y.
pub(super) fn boxes(low: Cell, side: usize, count: usize) -> impl Iterator<Item = Cell> {
    (0..count.pow(3)).map(move |index| {
        let (x, y, z) = place(index, count, count);
        (low.0 + x * side, low.1 + y * side, low.2 + z * side)
    })
}

/// Where the `index`th of what is laid out in rows of `row`, `rows` to a
/// slab, is.
pub(super) fn place(index: usize, row: usize, rows: usize) -> Cell {
    (index % row, index / row % rows, index / (row * rows))
}

/// Which of what is laid out in rows of `row`, `rows` to a slab, is at a
/// place: [`place`] undone.
pub(super) fn index_of((x, y, z): Cell, row: usize, rows: usize) -> usize {
    x + (y + z * rows) * row
}
