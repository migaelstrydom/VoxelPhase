//! The grid a skin is cut from: a form's distances at its points, wherever
//! the surface may be, and the net drawn through them.
//!
//! ```text
//!   form ──near(tract)──▶ form there ──near(block)──▶ form there ──▶ a sample
//!             │                          │                          at each point
//!             └─ no surface ─▶ clear     └─ no surface ─▶ clear     of the block
//! ```
//!
//! A form has hundreds of lumps, of which a few make a difference in any one
//! place, and most of its grid is nowhere near its surface. So the grid is
//! taken a tract at a time, and each tract a block at a time, with only the
//! lumps that count there.

use nalgebra::Vector3;
use rayon::prelude::*;
use rustc_hash::FxHashMap;

use super::region::Region;
use super::Clay;

/// Cells to a side of a block, and blocks to a side of a tract.
const BLOCK: usize = 4;
const TRACT: usize = 4;
const TRACT_CELLS: usize = TRACT * BLOCK;

/// Most samples a skin's grid may span: past this the spacing is opened up.
const MOST_SAMPLES: usize = 60_000_000;

/// A cell of a grid, by the indices of its low corner.
pub(super) type Cell = (usize, usize, usize);

/// Where the points of a grid are.
pub(super) struct Grid {
    /// Its low corner.
    origin: Vector3<f32>,
    /// The side of a cell, m.
    h: f32,
    /// Cells along each axis: a whole number of blocks.
    cells: Vector3<usize>,
}

impl Grid {
    /// The grid of cells of `h` metres over the box from `low` to `high`,
    /// with a block or more to spare all round.
    pub fn over((low, high): (Vector3<f32>, Vector3<f32>), h: f32) -> Self {
        Self {
            origin: low - Vector3::repeat(BLOCK as f32 * h),
            h,
            cells: Self::cells(high - low, h).map(|n| n.div_ceil(BLOCK) * BLOCK),
        }
    }

    /// `h`, or if a grid of it over `extent` would be too big, the spacing
    /// of one that would not.
    pub fn opened(extent: Vector3<f32>, mut h: f32) -> f32 {
        let samples = |h| {
            Self::cells(extent, h)
                .iter()
                .map(|n| n + 1)
                .product::<usize>()
        };
        while samples(h) > MOST_SAMPLES {
            h *= 1.15;
        }
        h
    }

    fn cells(extent: Vector3<f32>, h: f32) -> Vector3<usize> {
        extent.map(|side| (side / h).ceil() as usize + 2 * BLOCK)
    }

    fn point(&self, (x, y, z): Cell) -> Vector3<f32> {
        self.origin + Vector3::new(x as f32, y as f32, z as f32) * self.h
    }

    /// Tracts along each axis: enough to hold the points on the grid's high
    /// sides too.
    fn tracts(&self) -> Vector3<usize> {
        self.cells.map(|n| n / TRACT_CELLS + 1)
    }

    /// A ball round the `side` cells to a side from `low`, and a cell more
    /// all round: whatever crosses an edge of those cells does it in here.
    fn round(&self, low: Cell, side: usize) -> Region {
        let middle = Vector3::repeat(0.5 * side as f32 * self.h);
        Region::round_cube(self.point(low) + middle, (side + 2) as f32 * self.h)
    }
}

/// The low corners of the `count` boxes to a side, each of `side` cells to a
/// side, from `low`: along x first, then y.
fn boxes(low: Cell, side: usize, count: usize) -> impl Iterator<Item = Cell> {
    (0..count.pow(3)).map(move |index| {
        let (x, y, z) = place(index, count, count);
        (low.0 + x * side, low.1 + y * side, low.2 + z * side)
    })
}

/// Where the `index`th of what is laid out in rows of `row`, `rows` to a
/// slab, is.
fn place(index: usize, row: usize, rows: usize) -> Cell {
    (index % row, index / row % rows, index / (row * rows))
}

/// Part of a grid: clear of the surface, all of it inside the form if
/// `solid` and outside if not, or holding `T` of what is there.
enum Part<T> {
    Clear { solid: bool },
    Crossed(T),
}

/// The distances at a block's points, along x first, then y.
type Block = Part<Box<[f32; BLOCK.pow(3)]>>;

/// A stretch of a grid the surface may pass through.
struct Tract {
    /// The form there, and as far round as the skin's shading looks.
    form: Clay,
    /// Its blocks, along x first, then y.
    blocks: Vec<Block>,
}

/// A form's distances at the points of a grid: exact wherever the surface
/// passes between a point and the next, and elsewhere only of the right
/// sign.
pub(super) struct Samples {
    grid: Grid,
    /// Along x first, then y.
    tracts: Vec<Part<Tract>>,
}

impl Samples {
    /// `clay`'s at `grid`'s points, for a skin whose shading looks up to
    /// `sight` metres from it.
    pub fn of(clay: &Clay, grid: Grid, sight: f32) -> Self {
        let along = grid.tracts();
        let tracts = (0..along.product())
            .into_par_iter()
            .map(|index| {
                let (x, y, z) = place(index, along.x, along.y);
                let low = (x * TRACT_CELLS, y * TRACT_CELLS, z * TRACT_CELLS);
                let region = grid.round(low, TRACT_CELLS);
                let (form, _) = clay.near(&region.widened(sight));
                let (near, span) = form.near(&region);
                if let Some(solid) = span.solid() {
                    return Part::Clear { solid };
                }
                let blocks = boxes(low, BLOCK, TRACT)
                    .map(|low| Self::block(&near, &grid, low))
                    .collect();
                Part::Crossed(Tract { form, blocks })
            })
            .collect();
        Self { grid, tracts }
    }

    /// The block from `low` of the grid of `clay`.
    fn block(clay: &Clay, grid: &Grid, low: Cell) -> Block {
        let (near, span) = clay.near(&grid.round(low, BLOCK));
        if let Some(solid) = span.solid() {
            return Part::Clear { solid };
        }
        let mut samples = Box::new([0.0; BLOCK.pow(3)]);
        for (sample, point) in samples.iter_mut().zip(boxes(low, 1, BLOCK)) {
            *sample = near.distance(grid.point(point));
        }
        Part::Crossed(samples)
    }

    /// The tract that `cell` is in.
    fn tract(&self, (x, y, z): Cell) -> &Part<Tract> {
        let along = self.grid.tracts();
        let (x, y, z) = (x / TRACT_CELLS, y / TRACT_CELLS, z / TRACT_CELLS);
        &self.tracts[x + (y + z * along.y) * along.x]
    }

    /// What is in the block that `cell` is in.
    fn block_of(&self, (x, y, z): Cell) -> Part<&[f32; BLOCK.pow(3)]> {
        let tract = match self.tract((x, y, z)) {
            Part::Clear { solid } => return Part::Clear { solid: *solid },
            Part::Crossed(tract) => tract,
        };
        let [x, y, z] = [x, y, z].map(|at| at / BLOCK % TRACT);
        match &tract.blocks[x + (y + z * TRACT) * TRACT] {
            Part::Clear { solid } => Part::Clear { solid: *solid },
            Part::Crossed(samples) => Part::Crossed(samples),
        }
    }

    /// The distance at a point, exact or only of the right sign.
    fn at(&self, (x, y, z): Cell) -> f32 {
        match self.block_of((x, y, z)) {
            Part::Clear { solid: true } => -1.0,
            Part::Clear { solid: false } => 1.0,
            Part::Crossed(samples) => {
                let [x, y, z] = [x, y, z].map(|at| at % BLOCK);
                samples[x + (y + z * BLOCK) * BLOCK]
            }
        }
    }

    /// The cells at height `z` that the surface may cross, along x first.
    fn cells_at(&self, z: usize) -> impl Iterator<Item = Cell> + '_ {
        let cells = self.grid.cells;
        (0..cells.y).flat_map(move |y| {
            (0..cells.x)
                .step_by(BLOCK)
                .filter(move |&x| matches!(self.block_of((x, y, z)), Part::Crossed(_)))
                .flat_map(move |x| (x..x + BLOCK).map(move |x| (x, y, z)))
        })
    }

    /// The block `cell` is in, by its low corner.
    pub fn block_low((x, y, z): Cell) -> Cell {
        let low = |at: usize| at - at % BLOCK;
        (low(x), low(y), low(z))
    }

    /// The form as anything has it that is within `reach` of the surface in
    /// the block from `low`, or of a point a cell from that: `reach` no more
    /// than the shading's sight.
    pub fn form_near(&self, low: Cell, reach: f32) -> Clay {
        let Part::Crossed(tract) = self.tract(low) else {
            unreachable!("there is surface in the block, and so in its tract");
        };
        let region = self.grid.round(low, BLOCK).widened(reach);
        tract.form.near(&region).0
    }

    /// The surface as a net: a vertex in every cell the surface crosses,
    /// where its crossings of the cell's edges average, and a quad round
    /// every edge of the grid it crosses.
    pub fn net(&self) -> (Vec<(Cell, Vector3<f32>)>, Vec<u32>) {
        let at = |x: usize, y: usize, z: usize| self.at((x, y, z));
        const CORNERS: [(usize, usize, usize); 8] = [
            (0, 0, 0),
            (1, 0, 0),
            (0, 1, 0),
            (1, 1, 0),
            (0, 0, 1),
            (1, 0, 1),
            (0, 1, 1),
            (1, 1, 1),
        ];
        const EDGES: [(usize, usize); 12] = [
            (0, 1),
            (2, 3),
            (4, 5),
            (6, 7),
            (0, 2),
            (1, 3),
            (4, 6),
            (5, 7),
            (0, 4),
            (1, 5),
            (2, 6),
            (3, 7),
        ];

        // Vertices, a slab of cells to a core.
        let found: Vec<Vec<(Cell, Vector3<f32>)>> = (0..self.grid.cells.z)
            .into_par_iter()
            .map(|z| {
                let mut slab_vertices = Vec::new();
                for (x, y, z) in self.cells_at(z) {
                    let corner = CORNERS.map(|(dx, dy, dz)| at(x + dx, y + dy, z + dz));
                    let inside = corner.iter().filter(|d| **d < 0.0).count();
                    if inside == 0 || inside == 8 {
                        continue;
                    }
                    let (mut sum, mut crossings) = (Vector3::zeros(), 0.0);
                    for (a, b) in EDGES {
                        let (da, db) = (corner[a], corner[b]);
                        if (da < 0.0) == (db < 0.0) {
                            continue;
                        }
                        let t = da / (da - db);
                        let (pa, pb) = (CORNERS[a], CORNERS[b]);
                        let from = Vector3::new(pa.0 as f32, pa.1 as f32, pa.2 as f32);
                        let to = Vector3::new(pb.0 as f32, pb.1 as f32, pb.2 as f32);
                        sum += from + (to - from) * t;
                        crossings += 1.0;
                    }
                    let within = sum / crossings;
                    let cell = (x, y, z);
                    slab_vertices.push((cell, self.grid.point(cell) + within * self.grid.h));
                }
                slab_vertices
            })
            .collect();

        let vertices: Vec<(Cell, Vector3<f32>)> = found.into_iter().flatten().collect();
        let vertex_of: FxHashMap<Cell, u32> = vertices
            .iter()
            .enumerate()
            .map(|(index, (cell, _))| (*cell, index as u32))
            .collect();

        // A quad round each crossed edge, joining the four cells that share
        // it, wound to face out of the solid.
        let mut indices = Vec::new();
        let mut quad = |cells: [Cell; 4], flipped: bool| {
            let Some(corners) = cells
                .iter()
                .map(|cell| vertex_of.get(cell).copied())
                .collect::<Option<Vec<u32>>>()
            else {
                return;
            };
            let [a, b, c, d] = [corners[0], corners[1], corners[2], corners[3]];
            if flipped {
                indices.extend([a, c, b, a, d, c]);
            } else {
                indices.extend([a, b, c, a, c, d]);
            }
        };
        for (x, y, z) in (1..self.grid.cells.z).flat_map(|z| self.cells_at(z)) {
            if x == 0 || y == 0 {
                continue;
            }
            let here = at(x, y, z) < 0.0;
            if here != (at(x + 1, y, z) < 0.0) {
                quad(
                    [(x, y - 1, z - 1), (x, y, z - 1), (x, y, z), (x, y - 1, z)],
                    !here,
                );
            }
            if here != (at(x, y + 1, z) < 0.0) {
                quad(
                    [(x - 1, y, z - 1), (x - 1, y, z), (x, y, z), (x, y, z - 1)],
                    !here,
                );
            }
            if here != (at(x, y, z + 1) < 0.0) {
                quad(
                    [(x - 1, y - 1, z), (x, y - 1, z), (x, y, z), (x - 1, y, z)],
                    !here,
                );
            }
        }
        (vertices, indices)
    }
}

#[cfg(test)]
mod tests {
    use super::super::form::tests::knotted;
    use super::*;

    #[test]
    fn samples_are_exact_at_the_surface_and_on_the_right_side_of_it_elsewhere() {
        let clay = knotted();
        let grid = || Grid::over(clay.bounds(), 0.02);
        let samples = Samples::of(&clay, grid(), 0.1);
        let cells = grid().cells;
        let whole = |point| clay.distance(grid().point(point));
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
