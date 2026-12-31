//! Do the pieces of the water's surface meet?
//!
//! The surface is laid in pieces: a square over each cell, the shore carried
//! out over the dry columns beside it, the falls hung from its lips. Where
//! two that should meet do not, one looks through the water. This walks every
//! edge that no second triangle of the surface shares, a quarter of a metre
//! at a time, and asks what lies on its other side:
//!
//! ```text
//!   another piece at its height, or the top of a fall ──▶ closed
//!   ground at its height, or water standing over it   ──▶ closed
//!   ground at its height on this side: it ends there  ──▶ closed
//!   the map's edge                                    ──▶ closed
//!   nothing ──▶ open, from the edge down to the next water or ground
//! ```
//!
//! It reads triangles alone and knows nothing of how they were laid. The
//! surface is taken at rest; pieces that meet at rest but not at the same
//! vertices are parted by the first ripple, which lifts each vertex where it
//! stands, so those are found too.

use nalgebra::{Point3, Vector2};
use rustc_hash::FxHashMap;
use smallvec::SmallVec;

use crate::rendering::water::river_mesh::RiverMesh;
use crate::rendering::water::vertex::FallVertex;
use crate::terrain::TerrainWorld;
use crate::water::geometry::{Column, COLUMN_SIZE};
use crate::water::WaterWorld;

/// Furthest apart two pieces may lie and still meet, m.
const MEET: f32 = 1.0e-3;

/// Water thinner than this is all but faded out by the draw, m: where it is
/// so for this far in from an edge, m, nothing is seen of where it ends.
const SEEN_DEPTH: f32 = 0.045;
const FADED_FOR: f32 = 0.05;

/// The lattice an edge along the columns is walked by, m.
const STRETCH: f32 = 0.5 * COLUMN_SIZE;

/// How far past an edge, and under it, the ground that would close it is
/// looked for, m.
const PAST: f32 = 0.02;
const UNDER: f32 = 0.03;

/// How far down an open edge is followed to the next ground, m, and by what
/// steps.
const DEEPEST: f32 = 3.0;
const DOWN: f32 = 0.05;

/// What is wrong at an edge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GapKind {
    /// The surface ends in the air.
    Open,
    /// Two pieces meet, but a vertex of one lies along an edge of the other:
    /// a ripple lifts it off.
    Loose,
}

/// A stretch of edge where the surface does not run on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gap {
    pub kind: GapKind,
    /// The middle of the stretch, at the surface's height.
    pub at: Point3<f32>,
    /// How long it is, m.
    pub wide: f32,
    /// How far down one looks through it, m; nothing for a loose one.
    pub tall: f32,
}

/// Two points of the plan, to a 256th of a metre, the lesser first.
type Stretch = [(i32, i32); 2];

/// A stretch of a piece's edge.
#[derive(Debug, Clone, Copy)]
struct Side {
    /// How high it stands at each end, and how deep its water is `FADED_FOR`
    /// in from there.
    height: [f32; 2],
    depth: [f32; 2],
    /// Whether a vertex stands at each end.
    vertex: [bool; 2],
    /// The way out of the piece, level; none for the top of a fall.
    out: Option<Vector2<f32>>,
}

/// Every stretch where the surface of `mesh`, `water`'s drawn over `terrain`,
/// does not run on where it should, in no order.
pub fn gaps(mesh: &RiverMesh, water: &WaterWorld, terrain: &TerrainWorld) -> Vec<Gap> {
    let mut sides: FxHashMap<Stretch, SmallVec<[Side; 2]>> = FxHashMap::default();
    for (a, b, c) in edges_of_one(&mesh.indices) {
        let at = |v: u32| &mesh.vertices[v as usize];
        let (p, q) = (at(a), at(b));
        let along = q.xz - p.xz;
        let square = Vector2::new(-along.y, along.x);
        let inward = (at(c).xz - p.xz).dot(&square);
        let Some(out) = (square * -inward.signum()).try_normalize(1.0e-6) else {
            continue;
        };
        // The water deepens evenly from the edge to the third corner.
        let across = (at(c).xz - p.xz).dot(&-out).max(MEET);
        let deepens = (at(c).depth - 0.5 * (p.depth + q.depth)) / across;
        let ends = [p, q].map(|v| (v.xz, v.surface, v.depth + deepens * FADED_FOR));
        walk(ends, Some(out), &mut sides);
    }
    for (p, q) in lips(mesh) {
        let ends = [p, q].map(|v| (v.position.xz().coords, v.position.y, 1.0));
        walk(ends, None, &mut sides);
    }
    (sides.iter())
        .flat_map(|(stretch, sides)| {
            (sides.iter()).filter_map(move |side| gap(*stretch, side, sides, water, terrain))
        })
        .collect()
}

/// The edges of the triangles `indices` that belong to one triangle alone,
/// with that triangle's third corner.
fn edges_of_one(indices: &[u32]) -> Vec<(u32, u32, u32)> {
    let mut edges: Vec<(u32, u32, u32)> = (indices.chunks_exact(3))
        .flat_map(|t| [(t[0], t[1], t[2]), (t[1], t[2], t[0]), (t[2], t[0], t[1])])
        .map(|(a, b, c)| (a.min(b), a.max(b), c))
        .collect();
    edges.sort_unstable();
    edges
        .chunk_by(|p, q| (p.0, p.1) == (q.0, q.1))
        .filter(|same| same.len() == 1)
        .map(|same| same[0])
        .collect()
}

/// The edges of the falling water's triangles that run along the lips of falls
/// still pouring, by their vertices.
fn lips(mesh: &RiverMesh) -> impl Iterator<Item = (&FallVertex, &FallVertex)> {
    let at_lip = |v: &FallVertex| v.sheet.x == 0.0 && v.life.y == FallVertex::ALWAYS.y;
    (mesh.fall_indices.chunks_exact(3))
        .flat_map(|t| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])])
        .map(|(a, b)| (&mesh.falls[a as usize], &mesh.falls[b as usize]))
        .filter(move |(p, q)| at_lip(p) && at_lip(q))
}

/// Note the edge between two points, each its place, height and depth, as
/// stretches: along the columns, those of the lattice; across them, itself.
fn walk(
    [(from, h0, d0), (to, h1, d1)]: [(Vector2<f32>, f32, f32); 2],
    out: Option<Vector2<f32>>,
    sides: &mut FxHashMap<Stretch, SmallVec<[Side; 2]>>,
) {
    let along = to - from;
    let level = along.x.abs() < MEET || along.y.abs() < MEET;
    let length = along.norm();
    // Where the lattice cuts it, as shares of its length.
    let mut cuts: SmallVec<[f32; 6]> = smallvec::smallvec![0.0, 1.0];
    if level && length > MEET {
        let start = if along.x.abs() > along.y.abs() {
            from.x
        } else {
            from.y
        };
        let run = along.x + along.y;
        let (low, high) = (start.min(start + run), start.max(start + run));
        let mut line = (low / STRETCH).floor() * STRETCH + STRETCH;
        while line < high - MEET {
            if line > low + MEET {
                cuts.push((line - start) / run);
            }
            line += STRETCH;
        }
        cuts.sort_by(f32::total_cmp);
    }
    let place = |s: f32| {
        let p = from + along * s;
        ((p.x * 256.0).round() as i32, (p.y * 256.0).round() as i32)
    };
    for pair in cuts.windows(2) {
        let mut ends = [pair[0], pair[1]];
        if place(ends[0]) > place(ends[1]) {
            ends.reverse();
        }
        let stretch = ends.map(place);
        if stretch[0] == stretch[1] {
            continue;
        }
        sides.entry(stretch).or_default().push(Side {
            height: ends.map(|s| h0 + (h1 - h0) * s),
            depth: ends.map(|s| d0 + (d1 - d0) * s),
            vertex: ends.map(|s| s == 0.0 || s == 1.0),
            out,
        });
    }
}

/// How high the water of a column with its bed under `height` stands, as it
/// is drawn: over `height`, it is what is seen there; under it, it is what one
/// looks down on.
fn stands_beside(water: &WaterWorld, column: Column, height: f32) -> Option<f32> {
    let (cells, graph) = (water.field().cells(), water.field().graph());
    (0..graph.spans(column).len())
        .filter_map(|ordinal| cells.index(graph, column, ordinal as u8))
        .filter(|&at| cells.bed(at) < height)
        .filter_map(|at| {
            let cell = water.drawn().cell(at);
            let roof = cell.full.then(|| cells.ceiling(at));
            roof.or(cell.surface)
        })
        .reduce(f32::max)
}

/// What is wrong at `side`, one of the `sides` along `stretch`, if anything.
fn gap(
    stretch: Stretch,
    side: &Side,
    sides: &[Side],
    water: &WaterWorld,
    terrain: &TerrainWorld,
) -> Option<Gap> {
    let out = side.out?;
    let middle = |ends: [f32; 2]| 0.5 * (ends[0] + ends[1]);
    if middle(side.depth) <= SEEN_DEPTH {
        return None;
    }
    let [from, to] = stretch.map(|(x, z)| Vector2::new(x as f32, z as f32) / 256.0);
    let (xz, height) = (0.5 * (from + to), middle(side.height));
    let found = |kind, tall| Gap {
        kind,
        at: Point3::new(xz.x, height, xz.y),
        wide: (to - from).norm(),
        tall,
    };
    // Whatever runs on from its other side, how far under it.
    let mut below = DEEPEST;
    for other in sides {
        if other.out.is_some_and(|way| way.dot(&out) > 0.0) {
            continue;
        }
        let under = [0, 1].map(|i| side.height[i] - other.height[i]);
        if under.iter().all(|u| u.abs() <= MEET) {
            return (side.vertex != other.vertex).then(|| found(GapKind::Loose, 0.0));
        }
        // Seen from the higher of the two.
        if middle(under) < 0.0 {
            return None;
        }
        below = below.min(under[0].max(under[1]));
    }
    let beyond = xz + out * PAST;
    let column = Column::containing(beyond.x, beyond.y);
    let graph = water.field().graph();
    if !graph.contains_column(column) || graph.spans(column).is_empty() {
        return None;
    }
    match stands_beside(water, column, height) {
        Some(top) if top >= height => return None,
        top => below = below.min(top.map_or(DEEPEST, |top| height - top)),
    }
    let solid = |at: Vector2<f32>, down: f32| terrain.is_mesh_solid_at(at.x, height - down, at.y);
    let ground = |down: f32| solid(beyond, down);
    let lip = UNDER.min(0.5 * below);
    if ground(lip) || solid(xz - out * PAST, lip) {
        return None;
    }
    let mut tall = DOWN;
    while tall < below && !ground(tall) {
        tall += DOWN;
    }
    Some(found(GapKind::Open, tall.min(below)))
}
