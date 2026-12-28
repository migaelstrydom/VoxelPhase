//! A form's distances at the points of a grid, wherever its surface may be.
//!
//! ```text
//!   form ──near(tract)──▶ form there ──near(block)──▶ form there ──▶ a sample
//!             │                          │                          at each point
//!             └─ no surface ─▶ clear     └─ no surface ─▶ clear     of the block
//! ```

use rayon::prelude::*;

use super::form::Nearby;
use super::grid::{boxes, index_of, place, Cell, Grid, BLOCK, TRACT, TRACT_CELLS};
use super::Clay;

/// Part of a grid: clear of the surface, all of it inside the form if
/// `solid` and outside if not, or holding `T` of what is there.
enum Part<T> {
    Clear { solid: bool },
    Crossed(T),
}

/// The distances at a block's points, along x first, then y.
type Block = Part<Box<[f32; BLOCK.pow(3)]>>;

/// A tract's blocks, along x first, then y.
type Tract = Part<Vec<Block>>;

/// A form's distances at the points of a grid: exact wherever the surface
/// passes between a point and the next, and elsewhere only of the right
/// sign.
pub(super) struct Samples<'a> {
    pub grid: &'a Grid,
    /// Along x first, then y.
    tracts: Vec<Tract>,
}

impl<'a> Samples<'a> {
    /// `clay`'s at `grid`'s points.
    pub fn of(clay: &Clay, grid: &'a Grid) -> Self {
        let along = grid.tracts();
        let tracts = (0..along.product())
            .into_par_iter()
            .map(|index| {
                let (x, y, z) = place(index, along.x, along.y);
                let low = (x * TRACT_CELLS, y * TRACT_CELLS, z * TRACT_CELLS);
                let (near, span) = clay.near(&grid.region_round(low, TRACT_CELLS));
                if let Some(solid) = span.solid() {
                    return Part::Clear { solid };
                }
                let blocks = boxes(low, BLOCK, TRACT);
                Part::Crossed(blocks.map(|low| Self::block(&near, grid, low)).collect())
            })
            .collect();
        Self { grid, tracts }
    }

    /// The block from `low` of the grid of `form`.
    fn block(form: &Nearby, grid: &Grid, low: Cell) -> Block {
        let (near, span) = form.near(&grid.region_round(low, BLOCK));
        if let Some(solid) = span.solid() {
            return Part::Clear { solid };
        }
        let mut samples = Box::new([0.0; BLOCK.pow(3)]);
        for (sample, point) in samples.iter_mut().zip(boxes(low, 1, BLOCK)) {
            *sample = near.distance(grid.point(point));
        }
        Part::Crossed(samples)
    }

    /// What is in the block that `cell` is in.
    fn block_of(&self, (x, y, z): Cell) -> Part<&[f32; BLOCK.pow(3)]> {
        let along = self.grid.tracts();
        let tract = (x / TRACT_CELLS, y / TRACT_CELLS, z / TRACT_CELLS);
        let blocks = match &self.tracts[index_of(tract, along.x, along.y)] {
            Part::Clear { solid } => return Part::Clear { solid: *solid },
            Part::Crossed(blocks) => blocks,
        };
        let within = |at: usize| at / BLOCK % TRACT;
        match &blocks[index_of((within(x), within(y), within(z)), TRACT, TRACT)] {
            Part::Clear { solid } => Part::Clear { solid: *solid },
            Part::Crossed(samples) => Part::Crossed(samples),
        }
    }

    /// The distance at a point, exact or only of the right sign.
    pub fn at(&self, (x, y, z): Cell) -> f32 {
        match self.block_of((x, y, z)) {
            Part::Clear { solid: true } => -1.0,
            Part::Clear { solid: false } => 1.0,
            Part::Crossed(samples) => {
                samples[index_of((x % BLOCK, y % BLOCK, z % BLOCK), BLOCK, BLOCK)]
            }
        }
    }

    /// The cells at height `z` that the surface may cross, along x first.
    pub fn cells_at(&self, z: usize) -> impl Iterator<Item = Cell> + '_ {
        let cells = self.grid.cells;
        (0..cells.y).flat_map(move |y| {
            (0..cells.x)
                .step_by(BLOCK)
                .filter(move |&x| matches!(self.block_of((x, y, z)), Part::Crossed(_)))
                .flat_map(move |x| (x..x + BLOCK).map(move |x| (x, y, z)))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::super::form::tests::knotted;
    use super::*;

    #[test]
    fn samples_are_exact_at_the_surface_and_on_the_right_side_of_it_elsewhere() {
        let clay = knotted();
        let grid = Grid::over(clay.bounds(), 0.02);
        let samples = Samples::of(&clay, &grid);
        let cells = grid.cells;
        let whole = |point| clay.distance(grid.point(point));
        let (mut crossed, mut clear) = (0, 0);
        for index in 0..cells.product() {
            let (x, y, z) = place(index, cells.x, cells.y);
            let here = whole((x, y, z));
            assert_eq!(samples.at((x, y, z)) < 0.0, here < 0.0);
            clear += usize::from(samples.at((x, y, z)) != here);
            for next in [(x + 1, y, z), (x, y + 1, z), (x, y, z + 1)] {
                if (here < 0.0) != (whole(next) < 0.0) {
                    crossed += 1;
                    assert_eq!(samples.at((x, y, z)), here);
                    assert_eq!(samples.at(next), whole(next));
                }
            }
        }
        assert!(crossed > 1000, "only {crossed} edges cross the surface");
        assert!(
            clear > cells.product() / 2,
            "{clear} of {} points not sampled",
            cells.product()
        );
    }
}
