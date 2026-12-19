//! Laying an outcrop's stone in tiles: convex pieces that between them
//! hold what the form holds, and leave its hollows and openings open.
//!
//! ```text
//!   the form's field ──sampled on a grid──▶ points inside the stone
//!        │
//!        ├─ each limb's: ahead of its neck and its own ─┐
//!        └─ the base's: the rest ───────────────────────┤
//!                                                       ▼
//!   split: while a piece's hull stands off the stone further than it may,
//!   a plane through its middle, across the way it is spread furthest
//!        │                         ──▶ a tree of cuts, its leaves the tiles
//!        ├─▶ each tile: the cuts that bound it, the corners of its hull,
//!        │   and whether it stands on the floor (welded there)
//!        └─▶ joints: tiles whose stone meets, and where
//! ```
//!
//! One hull round a hollow shell is a solid ball, filling the hollow and
//! stopping every hole; one round a curved horn spans its curve; one round
//! a lumpy plinth bridges every fold between its lumps. Split until one
//! hull fits each tile: a tile across a wall curved to radius R bridges
//! it by its chord squared over 8R, so how far a hull may stand off its
//! stone, in metres on the ground, sets how wide a tile may be. A big
//! outcrop is laid in more tiles than a small one of the same form, and
//! tiles step round its openings. A hull is judged over its faces and
//! inside it: a shell closed all round has every face of its one hull on
//! stone. The look is cut along the same tree
//! ([`Tiling::looks`]), so neighbouring tiles meet exactly where they were
//! cut, and a tile's collider is a hull round its share of the look.

use std::f32::consts::PI;

use nalgebra::{Matrix3, SymmetricEigen, Vector3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;

use super::cutting::{Cutter, Takes};
use super::design::Limb;
use crate::collision::hull_split::Plane;
use crate::geometry::convex_hull;
use crate::shape::Clay;

/// Spacing of the grid the stone is sampled on, m at scale 1: fine enough
/// to find a 0.2 m shell's both faces.
const SPACING: f32 = 0.05;
/// How far a tile's hull may stand off its stone, m on the ground, before
/// the tile is split: what is left for a thing lying in a shard's hollow
/// to float by, and how far a tile reaches over an opening's rim.
///
/// Set by what tiles cost, not by the tolerance: the skin's lumps alone
/// stand 5 cm under any hull, 8 cm takes half as many tiles again and
/// 3 cm three to four times as many (the table in
/// `docs/COLLIDER_FIT.md`, phase 2), and at this a blast's rubble already
/// reads as thick stone.
const STRAY: f32 = 0.12;
/// The least share of how far a point stands off the stone that the form's
/// field reads, in a fold between masses blended together.
const READS_SHORT: f32 = 0.4;
/// How far apart a hull's inside is probed for a hollow, in grid spacings:
/// a hollow shows if it is deeper than a hull may stand off the stone by
/// about this much.
const HOLLOW_PROBE: f32 = 2.0;
/// Fewest grid points a tile may hold: a piece smaller than this is a
/// sliver, so a cut that would leave one is not made.
const LEAST_POINTS: usize = 20;
/// Deepest the cuts go.
const DEEPEST: usize = 9;
/// Directions a piece's hull is judged along while it is being cut: its
/// extreme point along each.
const DIRECTIONS: usize = 60;
/// Corners a tile's collider takes spread over its faces, besides its
/// extremes: a gently curved face holds few extremes along directions
/// spread over the sphere, and its hull would cut its curve in long chords.
const SPREAD_CORNERS: usize = 40;
/// How near two corners of a tile's collider may come, in grid spacings:
/// nearer, and the hull's faces between them are slivers.
const WELD: f32 = 0.5;
/// How near two tiles' points must be to count as meeting, in grid
/// spacings.
const MEETING: f32 = 1.5;
/// Pairs of grid points that meet across a cut, to each grid point's worth
/// of the cut's area: a point's own neighbour across it and the four
/// beside that.
const PAIRS_A_POINT: f32 = 5.0;
/// How near the floor a tile's point must be to stand on it, in spacings.
const ON_FLOOR: f32 = 1.5;

/// One tile of an outcrop's stone, at scale 1 in the outcrop's frame.
pub(super) struct Tile {
    /// The cuts that bound it, each facing away from it.
    pub cuts: Vec<Plane>,
    /// The corners of a hull round its stone, as the form has it: what it
    /// was laid by, and collides as if its look gives no hull. None for
    /// stone too slight for the grid to have found.
    pub corners: Vec<Vector3<f32>>,
    /// Where it stands on the floor, if it does: the middle of its foot.
    pub foot: Option<Vector3<f32>>,
}

/// Two tiles whose stone meets, and the middle of where it does.
pub(super) struct Joint {
    pub a: usize,
    pub b: usize,
    pub at: Vector3<f32>,
    /// About how much stone they meet over, m² at scale 1.
    pub area: f32,
}

/// The cuts stone was laid by.
enum Node {
    /// A tile, by its index; `None` for a side the cut left no stone on.
    Leaf(Option<usize>),
    /// A cut, and the pieces behind and ahead of it.
    Cut {
        plane: Plane,
        behind: Box<Node>,
        ahead: Box<Node>,
    },
}

/// Stone laid in tiles: a base's, or one limb's.
pub(super) struct Tiling {
    cuts: Node,
    pub tiles: Vec<Tile>,
    pub joints: Vec<Joint>,
}

/// A limb's stone laid in tiles.
pub(super) struct LimbTiling {
    pub tiling: Tiling,
    /// Where its tiles meet the base's across its neck: `a` a tile of the
    /// limb, `b` one of the base.
    pub roots: Vec<Joint>,
}

/// An outcrop's stone laid in tiles.
pub(super) struct Tilings {
    pub base: Tiling,
    /// Each limb's, in their order.
    pub limbs: Vec<LimbTiling>,
}

impl Tilings {
    /// `form`, an outcrop's whole stone, laid in tiles for an outcrop of
    /// `scale`: each of `limbs` ahead of its neck, and the base as it
    /// stands on a floor at height `floor`.
    pub fn of(form: &Clay, floor: f32, scale: f32, limbs: &[&Limb]) -> Self {
        let (mut low, high) = form.bounds();
        low.y = low.y.max(floor - SPACING);
        let laying = Laying {
            form,
            stray: STRAY / scale,
        };
        let mut rest = stone(form, low, high, floor);
        let limbs: Vec<(Tiling, Vec<Group>)> = limbs
            .iter()
            .map(|limb| {
                let (own, others) = std::mem::take(&mut rest)
                    .into_iter()
                    .partition(|sample| limb.holds(sample.at));
                rest = others;
                // The neck bounds every tile of the limb, facing away
                // from it.
                let neck = Plane {
                    normal: -limb.neck.normal,
                    offset: -limb.neck.offset,
                };
                laying.tiling(own, vec![neck], None)
            })
            .collect();
        let (base, base_groups) = laying.tiling(rest, Vec::new(), Some(floor));
        let limbs = limbs
            .into_iter()
            .map(|(tiling, groups)| LimbTiling {
                tiling,
                roots: meetings(&groups, &base_groups, false),
            })
            .collect();
        Self { base, limbs }
    }
}

impl Tiling {
    /// `whole`, the stone this lays in tiles as an outcrop of `scale` has it,
    /// cut by `cutter` into a piece per tile; `None` for a tile none of it
    /// fell to.
    pub fn deal<C: Cutter>(
        &self,
        cutter: &mut C,
        whole: C::Piece,
        scale: f32,
    ) -> Vec<Option<C::Piece>> {
        let mut dealt: Vec<Option<C::Piece>> = self.tiles.iter().map(|_| None).collect();
        deal(&self.cuts, cutter, whole, scale, &mut dealt);
        dealt
    }
}

/// `plane`, at scale 1, as an outcrop of `scale` has it.
pub(super) fn at_scale(plane: &Plane, scale: f32) -> Plane {
    Plane {
        normal: plane.normal,
        offset: plane.offset * scale,
    }
}

/// Cut `piece` along `node`, handing each tile its share.
fn deal<C: Cutter>(
    node: &Node,
    cutter: &mut C,
    mut piece: C::Piece,
    scale: f32,
    dealt: &mut [Option<C::Piece>],
) {
    match node {
        Node::Leaf(Some(tile)) => dealt[*tile] = Some(piece),
        Node::Leaf(None) => {}
        Node::Cut {
            plane,
            behind,
            ahead,
        } => {
            let off = cutter.cut(&mut piece, &at_scale(plane, scale), Takes::All);
            deal(behind, cutter, piece, scale, dealt);
            if let Some(off) = off {
                deal(ahead, cutter, off, scale, dealt);
            }
        }
    }
}

/// A grid point inside the stone.
#[derive(Clone, Copy)]
struct Sample {
    /// Where it is on the grid.
    at: Vector3<f32>,
    /// Where it is moved out onto the form's surface, kept on or above the
    /// floor, if it lies within a spacing of it: the grid stops short of
    /// the surface by up to a spacing, and a hull of grid points alone
    /// would stand that far inside the look.
    faced: Option<Vector3<f32>>,
}

impl Sample {
    /// Where it stands for a hull's sake: on the surface, if it is near.
    fn out(&self) -> Vector3<f32> {
        self.faced.unwrap_or(self.at)
    }
}

/// The samples of one tile, and the cuts that bound it, each facing away
/// from it.
struct Group {
    /// The grid points inside the stone that the tile holds.
    samples: Vec<Sample>,
    /// The planes the tile lies behind.
    cuts: Vec<Plane>,
}

/// The grid points between `low` and `high` inside the stone of `form`,
/// which stands on a floor at height `floor`.
fn stone(form: &Clay, low: Vector3<f32>, high: Vector3<f32>, floor: f32) -> Vec<Sample> {
    let cells = ((high - low) / SPACING).map(|side| side.ceil() as usize + 1);
    (0..cells.x)
        .into_par_iter()
        .flat_map_iter(|i| {
            (0..cells.y).flat_map(move |j| {
                (0..cells.z).filter_map(move |k| {
                    let at = low + Vector3::new(i as f32, j as f32, k as f32) * SPACING;
                    let depth = form.distance(at);
                    (depth < 0.0).then(|| Sample {
                        at,
                        faced: (depth >= -SPACING)
                            .then(|| {
                                let mut moved = surface_near(form, at);
                                moved.y = moved.y.max(floor);
                                moved
                            })
                            .filter(|moved| *moved != at),
                    })
                })
            })
        })
        .collect()
}

/// What lays stone in tiles.
struct Laying<'a> {
    form: &'a Clay,
    /// How far a tile's hull may stand off the stone, in the form's
    /// metres.
    stray: f32,
}

impl Laying<'_> {
    /// `samples`, which lie within `bounds` (each facing away from them),
    /// laid in tiles; those on the floor at `floor`, if there is one,
    /// standing there: the tiling, and each tile's points. Stone too
    /// slight for the grid to have found is one tile, with no corners
    /// and no points.
    fn tiling(
        &self,
        samples: Vec<Sample>,
        mut bounds: Vec<Plane>,
        floor: Option<f32>,
    ) -> (Tiling, Vec<Group>) {
        if samples.is_empty() {
            let slight = Tiling {
                cuts: Node::Leaf(Some(0)),
                tiles: vec![Tile {
                    cuts: bounds,
                    corners: Vec::new(),
                    foot: None,
                }],
                joints: Vec::new(),
            };
            return (slight, Vec::new());
        }
        let mut groups = Vec::new();
        let cuts = self.laid(samples, &mut bounds, &mut groups);
        let tiles = groups
            .iter()
            .map(|group| Tile {
                cuts: group.cuts.clone(),
                corners: corners(&group.samples, &group.cuts),
                foot: floor.and_then(|floor| foot_of(&group.samples, floor)),
            })
            .collect();
        let tiling = Tiling {
            cuts,
            tiles,
            joints: meetings(&groups, &groups, true),
        };
        (tiling, groups)
    }

    /// `samples`, bounded by `cuts`, laid in tiles, each pushed onto
    /// `groups`: the tree of cuts that did it.
    fn laid(&self, samples: Vec<Sample>, cuts: &mut Vec<Plane>, groups: &mut Vec<Group>) -> Node {
        if samples.is_empty() {
            return Node::Leaf(None);
        }
        let split = (cuts.len() < DEEPEST && self.bridges(&samples, cuts))
            .then(|| best_cut(&samples))
            .flatten();
        let Some(plane) = split else {
            groups.push(Group {
                samples,
                cuts: cuts.clone(),
            });
            return Node::Leaf(Some(groups.len() - 1));
        };
        let (behind, ahead): (Vec<_>, Vec<_>) = samples
            .into_iter()
            .partition(|sample| plane.distance(sample.at) <= 0.0);
        cuts.push(plane);
        let behind = Box::new(self.laid(behind, cuts, groups));
        cuts.pop();
        cuts.push(Plane {
            normal: -plane.normal,
            offset: -plane.offset,
        });
        let ahead = Box::new(self.laid(ahead, cuts, groups));
        cuts.pop();
        Node::Cut {
            plane,
            behind,
            ahead,
        }
    }

    /// Whether the hull of a tile of `samples` stands off the stone
    /// further than it may: anywhere on its faces, across the hollow a
    /// curved wall leaves under its chord, over an opening, or over a
    /// fold between two masses; or inside it, round a hollow that no face
    /// of it spans.
    ///
    /// The form's field says how far, and reads short in a fold, where
    /// two masses are blended: a point it puts well off the stone is
    /// measured against the tile's own points. Those lie a spacing apart
    /// over its surface, so the nearest may be that far to one side of
    /// the point's foot on the stone, and is allowed that.
    fn bridges(&self, samples: &[Sample], cuts: &[Plane]) -> bool {
        let Some((corners, faces)) = convex_hull(&corners(samples, cuts)) else {
            return false;
        };
        // A point off the stone is nearest a point on its surface.
        let surface: Vec<Vector3<f32>> = samples.iter().filter_map(|sample| sample.faced).collect();
        let clear = self.stray * self.stray + SPACING * SPACING;
        let clear_of_its_own =
            |point: Vector3<f32>| surface.iter().all(|on| (on - point).norm_squared() > clear);
        let over_a_face = faces.par_iter().any(|&[a, b, c]| {
            over_face(corners[a], corners[b], corners[c]).any(|point| {
                let read = self.form.distance(point);
                read > self.stray || (read > READS_SHORT * self.stray && clear_of_its_own(point))
            })
        });
        over_a_face || self.holds_a_hollow(&corners, &faces)
    }

    /// Whether the hull of `corners`, its `faces` wound to face outwards,
    /// has air inside it further from the stone than a hull may stand: a
    /// shell closed all round has every face of its one hull on stone,
    /// and that hull is a solid ball.
    fn holds_a_hollow(&self, corners: &[Vector3<f32>], faces: &[[usize; 3]]) -> bool {
        let sides: Vec<(Vector3<f32>, f32)> = faces
            .iter()
            .map(|&[a, b, c]| {
                let normal = (corners[b] - corners[a]).cross(&(corners[c] - corners[a]));
                (normal, normal.dot(&corners[a]))
            })
            .collect();
        let (low, high) = corners
            .iter()
            .fold((corners[0], corners[0]), |(low, high), corner| {
                (low.inf(corner), high.sup(corner))
            });
        let pitch = HOLLOW_PROBE * SPACING;
        let cells = ((high - low) / pitch).map(|side| side.floor() as usize + 1);
        (0..cells.x).into_par_iter().any(|i| {
            (0..cells.y).any(|j| {
                (0..cells.z).any(|k| {
                    let point = low + Vector3::new(i as f32, j as f32, k as f32) * pitch;
                    sides
                        .iter()
                        .all(|(normal, offset)| normal.dot(&point) <= *offset)
                        && self.form.distance(point) > self.stray
                })
            })
        })
    }
}

/// Points over the triangle `a`, `b`, `c`, a grid spacing apart at most.
fn over_face(
    a: Vector3<f32>,
    b: Vector3<f32>,
    c: Vector3<f32>,
) -> impl Iterator<Item = Vector3<f32>> {
    let longest = (b - a).norm().max((c - a).norm()).max((c - b).norm());
    let steps = (longest / SPACING).ceil().max(1.0) as usize;
    (0..=steps).flat_map(move |i| {
        (0..=steps - i).map(move |j| {
            let (u, v) = (i as f32 / steps as f32, j as f32 / steps as f32);
            a + (b - a) * u + (c - a) * v
        })
    })
}

/// The cut through the middle of `samples` across the way they are spread
/// furthest: what bridges is a tile's long chord, and this halves it. If
/// that would leave a sliver, the cut across the next way; `None` if every
/// cut would.
fn best_cut(samples: &[Sample]) -> Option<Plane> {
    let points: Vec<Vector3<f32>> = samples.iter().map(|sample| sample.at).collect();
    let middle = points.iter().sum::<Vector3<f32>>() / points.len() as f32;
    let spread: Matrix3<f32> = points
        .iter()
        .map(|point| (point - middle) * (point - middle).transpose())
        .sum();
    let ways = SymmetricEigen::new(spread);
    let mut by_spread = [0, 1, 2];
    by_spread.sort_by(|&a, &b| ways.eigenvalues[b].total_cmp(&ways.eigenvalues[a]));
    by_spread.into_iter().find_map(|way| {
        let plane = Plane::through(middle, ways.eigenvectors.column(way).into_owned());
        let (behind, ahead): (Vec<_>, Vec<_>) =
            points.iter().partition(|p| plane.distance(**p) <= 0.0);
        // A side of too few points, or points in one layer of the grid,
        // would be a tile with no body to it.
        let sliver = |side: &[Vector3<f32>]| {
            side.len() < LEAST_POINTS
                || hull_volume(side) < LEAST_POINTS as f32 * SPACING.powi(3) / 4.0
        };
        (!sliver(&behind) && !sliver(&ahead)).then_some(plane)
    })
}

/// `count` directions spread evenly over the sphere.
fn directions(count: usize) -> impl Iterator<Item = Vector3<f32>> {
    let golden = PI * (3.0 - 5.0f32.sqrt());
    (0..count).map(move |k| {
        let y = 1.0 - 2.0 * (k as f32 + 0.5) / count as f32;
        let ring = (1.0 - y * y).sqrt();
        let turn = golden * k as f32;
        Vector3::new(ring * turn.cos(), y, ring * turn.sin())
    })
}

/// The points of `points` furthest along each of `count` directions: the
/// corners of a hull close to theirs, and few enough for a collider.
fn extremes_along(points: &[Vector3<f32>], count: usize) -> Vec<Vector3<f32>> {
    let mut corners: Vec<Vector3<f32>> = directions(count)
        .map(|direction| {
            *points
                .iter()
                .max_by(|a, b| a.dot(&direction).total_cmp(&b.dot(&direction)))
                .expect("a tile holds points")
        })
        .collect();
    corners.sort_by(|a, b| {
        (a.x, a.y, a.z)
            .partial_cmp(&(b.x, b.y, b.z))
            .expect("points are finite")
    });
    corners.dedup();
    corners
}

/// The corners of a hull round a tile of `samples` bounded by `cuts`: its
/// extremes, and corners spread over its faces, each on the form's surface
/// where it is near it. The grid stops short of a cut by up to a spacing
/// and the stone does not, so the samples nearest each cut stand on it
/// too.
fn corners(samples: &[Sample], cuts: &[Plane]) -> Vec<Vector3<f32>> {
    let on_cuts = samples.iter().flat_map(|sample| {
        cuts.iter()
            .filter(|cut| cut.distance(sample.at) > -SPACING)
            .map(|cut| {
                let out = sample.out();
                out - cut.normal * cut.distance(out)
            })
    });
    let moved: Vec<Vector3<f32>> = samples.iter().map(Sample::out).chain(on_cuts).collect();
    let faces: Vec<Vector3<f32>> = samples.iter().filter_map(|sample| sample.faced).collect();
    let mut corners: Vec<Vector3<f32>> = Vec::new();
    for candidate in extremes_along(&moved, DIRECTIONS)
        .into_iter()
        .chain(spread(&faces, SPREAD_CORNERS))
    {
        if corners
            .iter()
            .all(|corner| (corner - candidate).norm() > WELD * SPACING)
        {
            corners.push(candidate);
        }
    }
    corners
}

/// Up to `count` of `points`, each the furthest from those taken before.
fn spread(points: &[Vector3<f32>], count: usize) -> Vec<Vector3<f32>> {
    let Some(&first) = points.first() else {
        return Vec::new();
    };
    let mut taken = vec![first];
    let mut nearest: Vec<f32> = points.iter().map(|p| (p - first).norm_squared()).collect();
    while taken.len() < count {
        let Some((index, &far)) = nearest.iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1))
        else {
            break;
        };
        if far == 0.0 {
            break;
        }
        let next = points[index];
        taken.push(next);
        for (distance, point) in nearest.iter_mut().zip(points) {
            *distance = distance.min((point - next).norm_squared());
        }
    }
    taken
}

/// The point on the surface of `form` nearest `point`, found by stepping
/// down its distance; `point` itself if the steps stray.
fn surface_near(form: &Clay, point: Vector3<f32>) -> Vector3<f32> {
    const STEP: f32 = 0.1 * SPACING;
    const ROUNDS: usize = 3;
    let mut moved = point;
    for _ in 0..ROUNDS {
        let along = |axis: Vector3<f32>| {
            form.distance(moved + axis * STEP) - form.distance(moved - axis * STEP)
        };
        let gradient = Vector3::new(
            along(Vector3::x()),
            along(Vector3::y()),
            along(Vector3::z()),
        );
        let Some(outward) = gradient.try_normalize(1.0e-6) else {
            break;
        };
        moved -= outward * form.distance(moved);
    }
    if (moved - point).norm() > 2.0 * SPACING {
        point
    } else {
        moved
    }
}

/// The volume of the hull of `points`, m³; zero for points that hold none.
fn hull_volume(points: &[Vector3<f32>]) -> f32 {
    let corners = extremes_along(points, DIRECTIONS);
    let Some((corners, triangles)) = convex_hull(&corners) else {
        return 0.0;
    };
    let middle = corners.iter().sum::<Vector3<f32>>() / corners.len() as f32;
    triangles
        .iter()
        .map(|&[a, b, c]| {
            let (a, b, c) = (
                corners[a] - middle,
                corners[b] - middle,
                corners[c] - middle,
            );
            a.dot(&b.cross(&c)) / 6.0
        })
        .sum()
}

/// Where `samples` stand on the floor at `floor`, if they do.
fn foot_of(samples: &[Sample], floor: f32) -> Option<Vector3<f32>> {
    let low: Vec<Vector3<f32>> = samples
        .iter()
        .map(|sample| sample.at)
        .filter(|p| p.y < floor + ON_FLOOR * SPACING)
        .collect();
    (!low.is_empty()).then(|| {
        let mut foot = low.iter().sum::<Vector3<f32>>() / low.len() as f32;
        foot.y = floor;
        foot
    })
}

/// A cell of the grid tiles' points are binned in to find where they meet.
type Cell = (i32, i32, i32);

/// Where tiles of `of` meet tiles of `with`: a joint for each pair whose
/// points come near, `a` the tile of `of` and `b` the tile of `with`. If
/// the two are `one_tiling`, each pair of its tiles is told once.
fn meetings(of: &[Group], with: &[Group], one_tiling: bool) -> Vec<Joint> {
    let cell = MEETING * SPACING;
    let key = |p: &Vector3<f32>| {
        (
            (p.x / cell).floor() as i32,
            (p.y / cell).floor() as i32,
            (p.z / cell).floor() as i32,
        )
    };
    let mut grid: FxHashMap<Cell, Vec<(usize, Vector3<f32>)>> = FxHashMap::default();
    for (tile, group) in with.iter().enumerate() {
        for p in group.samples.iter().map(|sample| sample.at) {
            grid.entry(key(&p)).or_default().push((tile, p));
        }
    }
    // Where each pair meets: the sum of the points along it, and how many.
    let mut met: FxHashMap<(usize, usize), (Vector3<f32>, usize)> = FxHashMap::default();
    for (tile, group) in of.iter().enumerate() {
        for p in group.samples.iter().map(|sample| sample.at) {
            let (x, y, z) = key(&p);
            for neighbour in (-1..=1).flat_map(|dx| {
                (-1..=1).flat_map(move |dy| (-1..=1).map(move |dz| (x + dx, y + dy, z + dz)))
            }) {
                for (other, q) in grid.get(&neighbour).into_iter().flatten() {
                    let apart = !one_tiling || *other > tile;
                    if apart && (p - q).norm() <= cell {
                        let meeting = met.entry((tile, *other)).or_default();
                        meeting.0 += 0.5 * (p + q);
                        meeting.1 += 1;
                    }
                }
            }
        }
    }
    let mut joints: Vec<Joint> = met
        .into_iter()
        .map(|((a, b), (sum, count))| Joint {
            a,
            b,
            at: sum / count as f32,
            area: count as f32 * SPACING * SPACING / PAIRS_A_POINT,
        })
        .collect();
    joints.sort_by_key(|joint| (joint.a, joint.b));
    joints
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::convex_hull::MAX_HULL_VERTICES;
    use crate::shape::Lump;

    /// A hollow half ball of radius 1.5, its shell 0.2 thick, standing on
    /// the floor at 0, with a hole of radius 0.35 bored through its flank.
    fn dome() -> (Clay, Vector3<f32>) {
        let hole = Vector3::new(1.5, 0.0, 0.0) * 0.6f32.cos() + Vector3::y() * 1.5 * 0.6f32.sin();
        let clay = Clay::new(0.0)
            .add(Lump::ball(1.5, (0.0, 0.0, 0.0)), (1.0, 1.0, 1.0))
            .hollow(0.2)
            .cut(
                Lump::limb(
                    (hole.x * 0.7, hole.y * 0.7, 0.0),
                    (hole.x * 1.3, hole.y * 1.3, 0.0),
                    (0.35, 0.35),
                ),
                0.0,
            )
            .cut(Lump::half_space(Vector3::zeros(), Vector3::y()), 0.0);
        (clay, hole)
    }

    fn tiling() -> (Tiling, Vector3<f32>) {
        let (clay, hole) = dome();
        let tiling = Tilings::of(&clay, 0.0, 1.0, &[]).base;
        (tiling, hole)
    }

    /// How far the hull of `tile` stands off the stone of `form` at its
    /// worst, in the form's metres.
    fn stands_off(form: &Clay, tile: &Tile) -> f32 {
        let (corners, faces) = convex_hull(&tile.corners).expect("a tile encloses a volume");
        faces
            .iter()
            .flat_map(|&[a, b, c]| over_face(corners[a], corners[b], corners[c]))
            .map(|point| form.distance(point))
            .fold(0.0, f32::max)
    }

    #[test]
    fn no_tile_s_hull_stands_further_off_its_stone_than_it_may() {
        let (clay, _) = dome();
        let (tiling, _) = tiling();
        for (index, tile) in tiling.tiles.iter().enumerate() {
            let off = stands_off(&clay, tile);
            assert!(off <= STRAY, "tile {index} stands {off:.3} m off its stone");
        }
        // One hull round the whole shell bridges its hollow by far more:
        // what the rule is there to stop.
        let whole = Tile {
            cuts: Vec::new(),
            corners: tiling
                .tiles
                .iter()
                .flat_map(|tile| tile.corners.iter().copied())
                .collect(),
            foot: None,
        };
        assert!(stands_off(&clay, &whole) > 1.0);
    }

    #[test]
    fn a_big_outcrop_is_laid_in_more_tiles_than_a_small_one_of_the_same_form() {
        let (clay, _) = dome();
        let small = Tilings::of(&clay, 0.0, 0.6, &[]).base.tiles.len();
        let (plain, _) = tiling();
        let big = Tilings::of(&clay, 0.0, 3.5, &[]).base.tiles.len();
        assert!(
            small < plain.tiles.len() && 2 * plain.tiles.len() < big,
            "{small}, {} and {big} tiles",
            plain.tiles.len()
        );
    }

    #[test]
    fn every_tile_lies_behind_the_cuts_that_bound_it() {
        let (tiling, _) = tiling();
        for (index, tile) in tiling.tiles.iter().enumerate() {
            assert!(!tile.cuts.is_empty());
            for cut in &tile.cuts {
                let ahead = tile
                    .corners
                    .iter()
                    .map(|corner| cut.distance(*corner))
                    .fold(f32::MIN, f32::max);
                // A corner moved onto the surface may step a little past
                // the cut its grid point lay behind.
                assert!(ahead < SPACING, "tile {index} is {ahead:.3} m past a cut");
            }
        }
    }

    /// Whether `point` lies inside the hull of `corners`.
    fn inside(corners: &[Vector3<f32>], point: Vector3<f32>) -> bool {
        let Some((corners, triangles)) = convex_hull(corners) else {
            return false;
        };
        triangles.iter().all(|&[a, b, c]| {
            let normal = (corners[b] - corners[a]).cross(&(corners[c] - corners[a]));
            normal.dot(&(point - corners[a])) <= 0.0
        })
    }

    #[test]
    fn a_shell_is_laid_in_many_tiles_that_all_meet() {
        let (tiling, _) = tiling();
        assert!(tiling.tiles.len() > 6, "{} tiles", tiling.tiles.len());
        // Every tile meets another: the shell holds together.
        for tile in 0..tiling.tiles.len() {
            assert!(
                tiling.joints.iter().any(|j| j.a == tile || j.b == tile),
                "tile {tile} meets nothing"
            );
        }
        assert!(tiling.tiles.iter().any(|tile| tile.foot.is_some()));
    }

    #[test]
    fn no_tile_fills_the_hollow_or_the_hole() {
        let (tiling, hole) = tiling();
        for point in [Vector3::new(0.0, 0.7, 0.0), hole] {
            for (index, tile) in tiling.tiles.iter().enumerate() {
                assert!(
                    !inside(&tile.corners, point),
                    "tile {index} fills {point:?}"
                );
            }
        }
    }

    #[test]
    fn a_shell_closed_all_round_is_laid_in_tiles_too_and_its_hollow_left_open() {
        // A hollow ball: one hull round it has every face on stone.
        let middle = Vector3::new(0.0, 1.2, 0.0);
        let clay = Clay::new(0.0)
            .add(
                Lump::ball(1.0, (middle.x, middle.y, middle.z)),
                (1.0, 1.0, 1.0),
            )
            .hollow(0.2);
        let tiling = Tilings::of(&clay, 0.0, 1.0, &[]).base;
        assert!(tiling.tiles.len() > 8, "{} tiles", tiling.tiles.len());
        for (index, tile) in tiling.tiles.iter().enumerate() {
            assert!(
                !inside(&tile.corners, middle),
                "tile {index} fills the hollow"
            );
            let off = stands_off(&clay, tile);
            assert!(off <= STRAY, "tile {index} stands {off:.3} m off its stone");
        }
    }

    #[test]
    fn every_tile_is_few_enough_corners_to_collide() {
        let (tiling, _) = tiling();
        for tile in &tiling.tiles {
            assert!(tile.corners.len() >= 4 && tile.corners.len() <= MAX_HULL_VERTICES);
        }
    }

    /// How far `point` lies outside the hull of `corners`, m; negative
    /// inside.
    fn outside(corners: &[Vector3<f32>], point: Vector3<f32>) -> f32 {
        let (corners, triangles) = convex_hull(corners).expect("a tile encloses a volume");
        triangles
            .iter()
            .map(|&[a, b, c]| {
                let normal = (corners[b] - corners[a])
                    .cross(&(corners[c] - corners[a]))
                    .normalize();
                normal.dot(&(point - corners[a]))
            })
            .fold(f32::MIN, f32::max)
    }

    #[test]
    fn the_tiles_reach_the_stone_s_outer_face() {
        const LEAST_REACH: f32 = 0.03;
        let (tiling, hole) = tiling();
        let mut worst: f32 = 0.0;
        for direction in directions(400).filter(|d| d.y > 0.05) {
            let point = direction * 1.5;
            if (point - hole).norm() < 0.6 {
                continue;
            }
            let short = tiling
                .tiles
                .iter()
                .map(|tile| outside(&tile.corners, point))
                .fold(f32::MAX, f32::min);
            worst = worst.max(short);
        }
        assert!(
            worst < LEAST_REACH,
            "the face stands {worst:.3} m out of every tile"
        );
    }
}
