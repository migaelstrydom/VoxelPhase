//! A boulder's samples divided into cells, each near enough convex to collide
//! as one hull, or, for a shape too intricate for one body, the parts to crack
//! it into.
//!
//! ```text
//!   Occupancy + mesh vertices + what no hull may hold ──▶ one cell round every sample
//!     │  split every cell whose bounds hold air or ground, however many cells
//!     │  that takes, each where its halves' boxes shrink most
//!     ├── more than max_cells ──▶ Shape::Parts: the fragment cracked into
//!     │                           connected pieces (`Cracker`), one body each
//!     ▼
//!   Shape::Whole(cells) ──▶ `HullWrapper`: a hull round what is drawn of each
//! ```
//!
//! Terrain takes any shape, and some (a hollow dome, a ring) need more convex
//! pieces than any one body should carry. A cell never holds air, so such a
//! shape is not covered over: it cracks into pieces, as many as its cells
//! fill bodies, each shaped in turn (and cracked again if it still needs
//! more than one body's hulls).
//!
//! A cell is judged by its bounds, 26 planes (box, edge bevels, corner bevels)
//! round its samples, the mesh vertices on their edges, and the midpoints to
//! its neighbour cells' samples, where it meets them. A hull round what is
//! drawn of it can be told from them without being built.
//!
//! A hull is convex and the fragment need not be: a piece that broke off
//! around a knuckle of ground would have its hull reach into the ground, and
//! the solver would throw it out on its first step. The ground's samples and
//! the midpoints to their neighbours stand for its surface, and a cell whose
//! bounds hold one is split. A cell one sample across that still holds one is
//! left to [`Ground::clear`](super::clearance::Ground::clear).

use nalgebra::{Point3, Vector3};

use super::crack::Cracker;
use crate::terrain::{Occupancy, Sample};

/// Most hulls one body is given.
pub const MAX_HULLS: usize = 16;
/// Thinnest a cell's bounds may be against their longest side.
const MIN_ASPECT: f32 = 0.05;
/// Thinnest a cell's bounds may be at all, in voxels.
const MIN_EXTENT: f32 = 0.25;
/// How far past its samples a cell's bounds can reach, in voxels: to the mesh
/// vertices on their edges, never a whole voxel out.
const REACH: f32 = 1.0;

/// Some of a fragment's samples: all those in a box of its lattice.
#[derive(Debug, Clone)]
pub struct Cell {
    /// Their indices: at least one.
    pub samples: Vec<[usize; 3]>,
    /// The planes across the lattice that part it from the other cells.
    pub cuts: Vec<CellCut>,
}

/// A plane across a lattice axis, and which side of it a cell is.
#[derive(Debug, Clone, Copy)]
pub struct CellCut {
    pub axis: usize,
    /// Where along the axis, as an index.
    pub at: f32,
    /// Whether the cell is on the side of lower indices.
    pub below: bool,
}

impl Cell {
    /// It cut in two where its halves' boxes shrink most. It must have two
    /// samples.
    pub fn halves(self) -> [Self; 2] {
        let (axis, mid) = best_split(&self.samples);
        let (near, far): (Vec<_>, Vec<_>) = self.samples.into_iter().partition(|s| s[axis] <= mid);
        [(near, true), (far, false)].map(|(samples, below)| {
            let at = mid as f32 + 0.5;
            let mut cuts = self.cuts.clone();
            cuts.push(CellCut { axis, at, below });
            Self { samples, cuts }
        })
    }

    /// The lowest and highest indices of its samples along each axis.
    pub fn span(&self) -> [[usize; 3]; 2] {
        let all = Span::of(&self.samples);
        [all.lo, all.hi]
    }

    /// How many samples it spans along its longest axis.
    pub fn longest_span(&self) -> usize {
        let [lo, hi] = self.span();
        (0..3).map(|a| hi[a] - lo[a] + 1).max().unwrap_or(0)
    }
}

/// What a fragment is shaped as.
pub enum Shape {
    /// One body, of a hull for each of these cells.
    Whole(Vec<Cell>),
    /// More convex pieces than one body carries: these sets of the
    /// fragment's sample indices, each to be cut out and shaped as a body of
    /// its own.
    Parts(Vec<Vec<[usize; 3]>>),
}

/// How a fragment is divided into cells.
#[derive(Debug, Clone, Copy)]
pub struct CellShaper {
    /// Most cells one body is given.
    pub max_cells: usize,
    /// How far each cell's bounds stand in from what they enclose, in voxels:
    /// how deep one may hold ground or the air of a hole before it is split.
    pub inset: f32,
    /// How a fragment too intricate for one body is cracked into parts.
    pub cracker: Cracker,
}

impl Default for CellShaper {
    fn default() -> Self {
        Self {
            max_cells: MAX_HULLS,
            inset: 0.1,
            cracker: Cracker::default(),
        }
    }
}

/// A point on the fragment's surface, in sample indices, and the sample whose
/// edge it lies on.
#[derive(Clone, Copy)]
struct SurfacePoint {
    at: Vector3<f32>,
    owner: [usize; 3],
}

/// A cell that may yet be split.
struct Draft {
    cell: Cell,
    /// The surface on its samples' edges.
    surface: Vec<SurfacePoint>,
    /// What no hull may hold, near enough that its bounds, or its halves',
    /// could.
    nearby: Forbidden,
    /// Whether its bounds hold any of that.
    blocked: bool,
}

/// The 26 planes round a cell, in sample indices: its box, and the bevels on
/// its edges and corners.
struct Bounds {
    centre: Vector3<f32>,
    /// Half the box's size along each axis.
    extent: Vector3<f32>,
    /// Each bevel's unit normal and how far along it the cell reaches.
    bevels: Vec<(Vector3<f32>, f32)>,
}

impl Bounds {
    /// Whether `point` lies strictly inside every plane.
    fn hold(&self, point: &Vector3<f32>) -> bool {
        let off = point - self.centre;
        (0..3).all(|a| off[a].abs() < self.extent[a])
            && self.bevels.iter().all(|(n, reach)| n.dot(point) < *reach)
    }
}

/// What no hull of a fragment may hold, in sample indices.
#[derive(Debug, Default)]
pub struct Forbidden {
    /// What the fragment broke from, stood for by each of its samples and the
    /// point halfway to each of its 26 neighbours that is not one of them.
    pub ground: Vec<Vector3<f32>>,
    /// Every air sample in a hole, gap or hollow of the fragment
    /// (`Occupancy::enclosed`), so that a hull does not span one. Air
    /// outside a convex surface is left out: every cell's bevels skim some.
    air: Vec<Vector3<f32>>,
}

impl Forbidden {
    /// What no hull of the fragment whose samples are `occupancy` may hold.
    pub fn of(occupancy: &Occupancy) -> Self {
        let [nx, ny, nz] = occupancy.dims();
        let mut forbidden = Self {
            ground: Vec::new(),
            air: occupancy.enclosed().iter().map(as_vector).collect(),
        };
        for x in 0..nx {
            for y in 0..ny {
                for z in 0..nz {
                    let o = [x, y, z];
                    match occupancy.sample(o) {
                        Sample::Solid | Sample::Air => {}
                        Sample::Obstacle => {
                            forbidden.ground.push(as_vector(&o));
                            // Halfway to every neighbour that is not more of it,
                            // across faces, edges and corners: a hull can slip
                            // past face midpoints alone into the corner of a
                            // tooth of a sibling part's ragged seam.
                            for d in (0..27).map(|n| [n / 9, n / 3 % 3, n % 3]) {
                                if d == [1, 1, 1] {
                                    continue;
                                }
                                let n = [0, 1, 2].map(|a| (o[a] + d[a]).checked_sub(1));
                                let beyond = n
                                    .iter()
                                    .zip(occupancy.dims())
                                    .any(|(i, dim)| i.is_none_or(|i| i >= dim));
                                if beyond
                                    || occupancy.sample(n.map(|i| i.unwrap())) != Sample::Obstacle
                                {
                                    let step = Vector3::new(d[0] as f32, d[1] as f32, d[2] as f32)
                                        - Vector3::repeat(1.0);
                                    forbidden.ground.push(as_vector(&o) + step / 2.0);
                                }
                            }
                        }
                    }
                }
            }
        }
        forbidden
    }
    /// The points within `margin` of the box from `lo` to `hi`.
    fn near(&self, lo: Vector3<f32>, hi: Vector3<f32>, margin: f32) -> Self {
        let inside =
            |p: &&Vector3<f32>| (0..3).all(|a| p[a] >= lo[a] - margin && p[a] <= hi[a] + margin);
        Self {
            ground: self.ground.iter().filter(inside).copied().collect(),
            air: self.air.iter().filter(inside).copied().collect(),
        }
    }
}

impl CellShaper {
    /// The shape of the fragment whose samples are `occupancy`, whose hulls
    /// may hold nothing `forbidden`, and whose mesh has its vertices at
    /// `surface`, world positions at the blast. A fragment with no samples is
    /// a whole of no cells.
    pub fn shape(
        &self,
        occupancy: &Occupancy,
        forbidden: &Forbidden,
        surface: impl IntoIterator<Item = Point3<f32>>,
    ) -> Shape {
        let [nx, ny, nz] = occupancy.dims();
        let samples: Vec<[usize; 3]> = (0..nx)
            .flat_map(|x| (0..ny).flat_map(move |y| (0..nz).map(move |z| [x, y, z])))
            .filter(|&index| occupancy.is_solid(index))
            .collect();
        if samples.is_empty() {
            return Shape::Whole(Vec::new());
        }
        let surface: Vec<SurfacePoint> = surface
            .into_iter()
            .filter_map(|world| {
                let at = occupancy.index_position(world);
                owner_of(occupancy, at).map(|owner| SurfacePoint { at, owner })
            })
            .collect();
        let whole = Cell {
            samples,
            cuts: Vec::new(),
        };
        let mut drafts = vec![self.draft(whole, surface, occupancy, forbidden)];
        while let Some(worst) = drafts
            .iter()
            .position(|d| d.blocked && d.cell.longest_span() >= 2)
        {
            let draft = drafts.swap_remove(worst);
            drafts.extend(self.split(draft, occupancy));
        }
        let cells = drafts.len();
        if cells > self.max_cells {
            let samples: Vec<[usize; 3]> =
                drafts.into_iter().flat_map(|d| d.cell.samples).collect();
            let pieces = cells.div_ceil(self.max_cells).max(2);
            return Shape::Parts(self.cracker.crack(&samples, pieces));
        }
        Shape::Whole(drafts.into_iter().map(|d| d.cell).collect())
    }

    /// `draft` cut in two.
    fn split(&self, draft: Draft, occupancy: &Occupancy) -> [Draft; 2] {
        let [near, far] = draft.cell.halves();
        let (axis, mid) = near
            .cuts
            .last()
            .map(|cut| (cut.axis, cut.at))
            .expect("a half is cut from its other half");
        let (near_surface, far_surface): (Vec<_>, Vec<_>) = draft
            .surface
            .into_iter()
            .partition(|p| (p.owner[axis] as f32) < mid);
        [
            self.draft(near, near_surface, occupancy, &draft.nearby),
            self.draft(far, far_surface, occupancy, &draft.nearby),
        ]
    }

    fn draft(
        &self,
        cell: Cell,
        surface: Vec<SurfacePoint>,
        occupancy: &Occupancy,
        forbidden: &Forbidden,
    ) -> Draft {
        let [lo, hi] = cell.span().map(|end| as_vector(&end));
        let nearby = forbidden.near(lo, hi, REACH);
        let bounds = self.bounds(&cell.samples, &surface, occupancy);
        let blocked = nearby
            .ground
            .iter()
            .chain(&nearby.air)
            .any(|p| bounds.hold(p));
        Draft {
            cell,
            surface,
            nearby,
            blocked,
        }
    }

    /// The 26 planes round what a cell holds, stood in by
    /// `inset`.
    fn bounds(
        &self,
        samples: &[[usize; 3]],
        surface: &[SurfacePoint],
        occupancy: &Occupancy,
    ) -> Bounds {
        let mut points: Vec<Vector3<f32>> = surface.iter().map(|p| p.at).collect();
        points.extend(samples.iter().map(as_vector));
        // Where the cell meets another, its bounds reach halfway to the
        // other's samples, and the two meet there. Cells are cut from the
        // fragment by planes across the lattice's axes, so a cell is every
        // solid sample in its box, and a solid sample outside it is another's.
        let lo: [usize; 3] =
            std::array::from_fn(|a| samples.iter().map(|s| s[a]).min().unwrap_or(0));
        let hi: [usize; 3] =
            std::array::from_fn(|a| samples.iter().map(|s| s[a]).max().unwrap_or(0));
        let own = |n: &[usize; 3]| (0..3).all(|a| (lo[a]..=hi[a]).contains(&n[a]));
        for s in samples {
            for neighbour in neighbours(occupancy, *s) {
                if occupancy.is_solid(neighbour) && !own(&neighbour) {
                    points.push((as_vector(s) + as_vector(&neighbour)) / 2.0);
                }
            }
        }
        // How far the cell reaches along unit `n`, in sample indices.
        let reach = |n: &Vector3<f32>| {
            points
                .iter()
                .map(|p| n.dot(p))
                .fold(f32::NEG_INFINITY, f32::max)
                - self.inset
        };

        let low = -Vector3::from_fn(|a, _| reach(&-Vector3::ith(a, 1.0)));
        let high = Vector3::from_fn(|a, _| reach(&Vector3::ith(a, 1.0)));
        let centre = (low + high) / 2.0;
        let extent = (high - low) / 2.0;
        let floor = (extent.max() * MIN_ASPECT).max(MIN_EXTENT);
        Bounds {
            centre,
            extent: extent.map(|e| e.max(floor)),
            bevels: bevels().map(|n| (n, reach(&n))).collect(),
        }
    }
}

fn as_vector(s: &[usize; 3]) -> Vector3<f32> {
    Vector3::new(s[0] as f32, s[1] as f32, s[2] as f32)
}

/// The face neighbours of `s` inside the block.
fn neighbours(occupancy: &Occupancy, s: [usize; 3]) -> impl Iterator<Item = [usize; 3]> {
    let dims = occupancy.dims();
    (0..3).flat_map(move |axis| {
        [-1i64, 1].into_iter().filter_map(move |step| {
            let along = s[axis] as i64 + step;
            (0..dims[axis] as i64).contains(&along).then(|| {
                let mut n = s;
                n[axis] = along as usize;
                n
            })
        })
    })
}

/// The solid sample nearest `at`, among the corners of the lattice cell it is
/// in. A marching-cubes vertex lies on an edge between one solid sample and
/// one air sample, so this is the sample it was placed against.
fn owner_of(occupancy: &Occupancy, at: Vector3<f32>) -> Option<[usize; 3]> {
    let dims = occupancy.dims();
    let corner = |pick: usize| -> Option<[usize; 3]> {
        let mut c = [0usize; 3];
        for axis in 0..3 {
            let v = if pick >> axis & 1 == 0 {
                at[axis].floor()
            } else {
                at[axis].ceil()
            };
            if v < 0.0 || v >= dims[axis] as f32 {
                return None;
            }
            c[axis] = v as usize;
        }
        Some(c)
    };
    (0..8)
        .filter_map(corner)
        .filter(|&c| occupancy.is_solid(c))
        .min_by(|a, b| {
            (as_vector(a) - at)
                .norm_squared()
                .total_cmp(&(as_vector(b) - at).norm_squared())
        })
}

/// The twenty unit directions that bevel a box: its twelve edges and eight
/// corners.
fn bevels() -> impl Iterator<Item = Vector3<f32>> {
    (-1..=1)
        .flat_map(|x| (-1..=1).flat_map(move |y| (-1..=1).map(move |z| [x, y, z])))
        .filter(|d: &[i32; 3]| d.iter().filter(|&&c| c != 0).count() >= 2)
        .map(|[x, y, z]| Vector3::new(x as f32, y as f32, z as f32).normalize())
}

/// Where to cut `samples` in two: the axis, and the last index along it that
/// goes to the near half. The cut that leaves the two halves' boxes smallest
/// in total, so a deck is parted from what hangs under it, and a slab from
/// either side of a hole, before anything is cut in the middle.
fn best_split(samples: &[[usize; 3]]) -> (usize, usize) {
    // (total box volume, distance off centre, axis, last near index)
    let mut best = (usize::MAX, usize::MAX, 0, 0);
    let whole = Span::of(samples);
    for axis in 0..3 {
        let (lo, hi) = (whole.lo[axis], whole.hi[axis]);
        // The box of each slice across the axis, and of it and all after it.
        let mut slices = vec![Span::EMPTY; hi.saturating_sub(lo) + 1];
        for s in samples {
            let slice = &mut slices[s[axis] - lo];
            *slice = slice.with(*s);
        }
        let mut far = slices.clone();
        for k in (1..far.len()).rev() {
            far[k - 1] = far[k - 1].and(far[k]);
        }
        let mut near = Span::EMPTY;
        for mid in lo..hi {
            near = near.and(slices[mid - lo]);
            let total = near.volume() + far[mid - lo + 1].volume();
            // Ties go to the cut nearest the middle, so a solid block is
            // halved rather than shaved.
            let off_centre = (2 * mid + 1).abs_diff(lo + hi);
            if (total, off_centre) < (best.0, best.1) {
                best = (total, off_centre, axis, mid);
            }
        }
    }
    (best.2, best.3)
}

/// The box round some samples, by index.
#[derive(Debug, Clone, Copy)]
struct Span {
    lo: [usize; 3],
    hi: [usize; 3],
}

impl Span {
    fn of(samples: &[[usize; 3]]) -> Self {
        samples.iter().fold(Self::EMPTY, |span, s| span.with(*s))
    }

    const EMPTY: Self = Self {
        lo: [usize::MAX; 3],
        hi: [0; 3],
    };

    fn with(self, s: [usize; 3]) -> Self {
        self.and(Self { lo: s, hi: s })
    }

    fn and(self, other: Self) -> Self {
        Self {
            lo: std::array::from_fn(|a| self.lo[a].min(other.lo[a])),
            hi: std::array::from_fn(|a| self.hi[a].max(other.hi[a])),
        }
    }

    /// How many samples it has room for.
    fn volume(&self) -> usize {
        if self.lo[0] > self.hi[0] {
            return 0;
        }
        (0..3).map(|a| self.hi[a] - self.lo[a] + 1).product()
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use nalgebra::UnitQuaternion;
    use rand::rngs::StdRng;
    use rand::{Rng, SeedableRng};

    use super::*;

    const SPACING: f32 = 0.5;

    fn occupancy(dims: [usize; 3], solid: impl Fn([usize; 3]) -> bool) -> Occupancy {
        Occupancy::new(
            dims,
            SPACING,
            Point3::new(3.0, -2.0, 7.0),
            UnitQuaternion::from_euler_angles(0.0, 0.7, 0.0),
            |index| {
                if solid(index) {
                    Sample::Solid
                } else {
                    Sample::Air
                }
            },
        )
    }

    fn samples(occupancy: &Occupancy) -> Vec<[usize; 3]> {
        let [nx, ny, nz] = occupancy.dims();
        (0..nx)
            .flat_map(|x| (0..ny).flat_map(move |y| (0..nz).map(move |z| [x, y, z])))
            .filter(|&s| occupancy.is_solid(s))
            .collect()
    }

    /// A stand-in for the mesh: a vertex halfway along every edge from a
    /// solid sample to air, as marching cubes places it where the densities
    /// are ±1.
    fn surface(occupancy: &Occupancy) -> Vec<Point3<f32>> {
        samples(occupancy)
            .into_iter()
            .flat_map(|s| {
                neighbours(occupancy, s)
                    .filter(|&n| !occupancy.is_solid(n))
                    .map(move |n| occupancy.world_position((as_vector(&s) + as_vector(&n)) / 2.0))
                    .collect::<Vec<_>>()
            })
            .collect()
    }

    fn shaped(shaper: &CellShaper, occupancy: &Occupancy) -> Shape {
        shaper.shape(occupancy, &Forbidden::of(occupancy), surface(occupancy))
    }

    fn cells(shaper: &CellShaper, occupancy: &Occupancy) -> Vec<Cell> {
        match shaped(shaper, occupancy) {
            Shape::Whole(cells) => cells,
            Shape::Parts(parts) => panic!("cut into {} parts", parts.len()),
        }
    }

    /// Whether the bounds of `cell` hold anything no hull may.
    fn is_blocked(shaper: &CellShaper, occupancy: &Occupancy, cell: &Cell) -> bool {
        let own: HashSet<[usize; 3]> = cell.samples.iter().copied().collect();
        let surface: Vec<SurfacePoint> = surface(occupancy)
            .into_iter()
            .filter_map(|world| {
                let at = occupancy.index_position(world);
                let owner = owner_of(occupancy, at).filter(|owner| own.contains(owner))?;
                Some(SurfacePoint { at, owner })
            })
            .collect();
        shaper
            .draft(cell.clone(), surface, occupancy, &Forbidden::of(occupancy))
            .blocked
    }

    /// Every sample in one cell, on its side of the cell's cuts, within the
    /// budget, and no cell that could be split round anything no hull may
    /// hold.
    fn assert_sound(occupancy: &Occupancy, shaper: &CellShaper, cells: &[Cell]) {
        assert!((1..=shaper.max_cells).contains(&cells.len()));
        let mut held: Vec<[usize; 3]> = cells.iter().flat_map(|c| c.samples.clone()).collect();
        held.sort_unstable();
        let mut all = samples(occupancy);
        all.sort_unstable();
        assert_eq!(held, all, "the cells do not hold every sample once");
        for cell in cells {
            for cut in &cell.cuts {
                for s in &cell.samples {
                    assert_eq!((s[cut.axis] as f32) < cut.at, cut.below);
                }
            }
        }
        for cell in cells.iter().filter(|c| c.longest_span() >= 2) {
            assert!(!is_blocked(shaper, occupancy, cell));
        }
    }

    /// Shape `occupancy`; where it comes back in parts, cut each out as the
    /// planner does, the others its obstacles, and shape it in turn. Every
    /// body that results is sound, and the parts take every sample once.
    fn assert_sound_in_parts(occupancy: &Occupancy, shaper: &CellShaper) {
        match shaped(shaper, occupancy) {
            Shape::Whole(cells) => assert_sound(occupancy, shaper, &cells),
            Shape::Parts(parts) => {
                let mut taken: Vec<[usize; 3]> = parts.iter().flatten().copied().collect();
                taken.sort_unstable();
                let mut all = samples(occupancy);
                all.sort_unstable();
                assert_eq!(taken, all, "the parts do not take every sample once");
                for part in &parts {
                    let own: HashSet<[usize; 3]> = part.iter().copied().collect();
                    let cut = Occupancy::new(
                        occupancy.dims(),
                        SPACING,
                        occupancy.world_position(Vector3::zeros()),
                        occupancy.rotation(),
                        |s| match occupancy.sample(s) {
                            Sample::Solid if own.contains(&s) => Sample::Solid,
                            Sample::Air => Sample::Air,
                            _ => Sample::Obstacle,
                        },
                    );
                    assert_sound_in_parts(&cut, shaper);
                }
            }
        }
    }

    #[test]
    fn a_block_is_one_cell() {
        let block = occupancy([10, 8, 9], |[x, y, z]| {
            (2..8).contains(&x) && (2..6).contains(&y) && (2..7).contains(&z)
        });
        let shaper = CellShaper::default();
        let cells = cells(&shaper, &block);
        assert_eq!(cells.len(), 1);
        assert_sound(&block, &shaper, &cells);
    }

    #[test]
    fn an_l_is_halved_where_it_turns() {
        let l = occupancy([18, 18, 6], |[x, y, z]| {
            (2..4).contains(&z) && (2..16).contains(&x) && (2..16).contains(&y) && (x < 4 || y < 4)
        });
        let whole = Cell {
            samples: samples(&l),
            cuts: Vec::new(),
        };
        let boxes: usize = whole
            .halves()
            .iter()
            .map(|half| Span::of(&half.samples).volume())
            .sum();
        assert_eq!(boxes, samples(&l).len(), "a half is not a box");
    }

    #[test]
    fn a_hole_through_a_slab_stays_open() {
        let slab = occupancy([20, 6, 20], |[x, y, z]| {
            let hole = (8..12).contains(&x) && (8..12).contains(&z);
            (2..18).contains(&x) && (2..4).contains(&y) && (2..18).contains(&z) && !hole
        });
        let shaper = CellShaper::default();
        assert_sound(&slab, &shaper, &cells(&shaper, &slab));
    }

    #[test]
    fn stalactites_under_a_slab_are_not_boxed_in() {
        let slab = occupancy([20, 12, 20], |[x, y, z]| {
            let deck = (2..18).contains(&x) && (8..10).contains(&y) && (2..18).contains(&z);
            let spike = |cx: usize, cz: usize, len: usize| {
                (cx..cx + 2).contains(&x) && (cz..cz + 2).contains(&z) && (8 - len..8).contains(&y)
            };
            deck || spike(4, 4, 5) || spike(12, 5, 4) || spike(6, 13, 6) || spike(14, 14, 3)
        });
        let shaper = CellShaper::default();
        assert_sound(&slab, &shaper, &cells(&shaper, &slab));
    }

    /// A hollow dome, a shell two samples thick, needs more convex pieces
    /// than one body carries: it is cut into parts that take every sample
    /// once, each a lump of neighbours.
    #[test]
    fn a_hollow_dome_comes_down_in_parts() {
        let dome = occupancy([26, 15, 26], |[x, y, z]| {
            let d = Vector3::new(x as f32, y as f32, z as f32) - Vector3::new(12.5, 2.0, 12.5);
            (2..14).contains(&y) && (9.0..=11.0).contains(&d.norm())
        });
        let shaper = CellShaper::default();
        let Shape::Parts(parts) = shaped(&shaper, &dome) else {
            panic!("a dome is shaped as one body");
        };
        assert!(parts.len() >= 2);
        let mut taken: Vec<[usize; 3]> = parts.iter().flatten().copied().collect();
        taken.sort_unstable();
        let before = taken.len();
        taken.dedup();
        assert_eq!(taken.len(), before, "a sample is in two parts");
        assert_eq!(taken, {
            let mut all = samples(&dome);
            all.sort_unstable();
            all
        });
        for part in &parts {
            let lo = [0, 1, 2].map(|a| part.iter().map(|s| s[a]).min().unwrap());
            let hi = [0, 1, 2].map(|a| part.iter().map(|s| s[a]).max().unwrap());
            let spread = (0..3).map(|a| hi[a] - lo[a]).max().unwrap();
            assert!(spread < 26, "a part spans the dome: {lo:?}..{hi:?}");
        }
    }

    /// Seeded lumpy blobs: every one shapes soundly.
    #[test]
    fn random_lumps_shape_soundly() {
        let mut rng = StdRng::seed_from_u64(7);
        let shaper = CellShaper::default();
        for _ in 0..300 {
            let dims = [0; 3].map(|_| rng.gen_range(6..22));
            let lumps: Vec<(Vector3<f32>, f32)> = (0..rng.gen_range(1..5))
                .map(|_| {
                    let centre = Vector3::from_fn(|a, _| rng.gen_range(2.0..dims[a] as f32 - 2.0));
                    (centre, rng.gen_range(1.5..6.0))
                })
                .collect();
            let lump = occupancy(dims, |[x, y, z]| {
                let p = Vector3::new(x as f32, y as f32, z as f32);
                (1..dims[0] - 1).contains(&x)
                    && (1..dims[1] - 1).contains(&y)
                    && (1..dims[2] - 1).contains(&z)
                    && lumps.iter().any(|(c, r)| (p - c).norm() <= *r)
            });
            if samples(&lump).is_empty() {
                continue;
            }
            assert_sound_in_parts(&lump, &shaper);
        }
    }
}
