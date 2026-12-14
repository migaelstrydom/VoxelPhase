//! Laying a hollow form in tiles: convex pieces of stone that between them
//! hold what the form holds and leave its openings open.
//!
//! ```text
//!   the form's field ──sampled on a grid──▶ points inside the stone
//!        │
//!        ▼  split: while a piece's hull holds much more than its stone
//!   a plane through its middle, along whichever axis leaves the two halves'
//!   hulls smallest ──▶ a tree of cuts, its leaves the tiles
//!        │
//!        ├─▶ each tile: the corners of its hull (its collider), and
//!        │   whether it stands on the floor (welded there)
//!        └─▶ joints: tiles whose stone meets, and where
//! ```
//!
//! A hollow shell's hull is a solid ball, so one collider would fill the
//! hollow and stop every hole. Split until each hull fits its stone and
//! the tiles follow the shell's curve, and step round its openings. The
//! look is cut along the same tree ([`Tiling::looks`]), so neighbouring
//! tiles meet exactly where they were cut.

use std::f32::consts::PI;

use nalgebra::Vector3;
use rayon::prelude::*;
use rustc_hash::FxHashMap;

use crate::collision::hull_split::Plane;
use crate::fracture::{split_look, BreakFace};
use crate::geometry::convex_hull;
use crate::model::Look;
use crate::shape::Clay;

/// Spacing of the grid the stone is sampled on, m at scale 1: fine enough
/// to find a 0.2 m shell's both faces.
const SPACING: f32 = 0.05;
/// How much more than its stone a tile's hull may hold before it is split.
const FILL: f32 = 1.4;
/// Fewest grid points a tile may hold: a piece smaller than this is a
/// sliver, so a cut that would leave one is not made.
const LEAST_POINTS: usize = 40;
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
/// How near the floor a tile's point must be to stand on it, in spacings.
const ON_FLOOR: f32 = 1.5;

/// One tile of a shell, at scale 1 in the outcrop's frame.
pub(super) struct Tile {
    /// The corners of its hull: what it collides as.
    pub corners: Vec<Vector3<f32>>,
    /// Where it stands on the floor, if it does: the middle of its foot.
    pub foot: Option<Vector3<f32>>,
}

/// Two tiles whose stone meets, and the middle of where it does.
pub(super) struct Joint {
    pub a: usize,
    pub b: usize,
    pub at: Vector3<f32>,
}

/// The cuts a shell was laid by.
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

/// A shell laid in tiles.
pub(super) struct Tiling {
    cuts: Node,
    pub tiles: Vec<Tile>,
    pub joints: Vec<Joint>,
}

impl Tiling {
    /// `form` laid in tiles, as it stands on a floor at height `floor`.
    pub fn of(form: &Clay, floor: f32) -> Self {
        let (mut low, high) = form.bounds();
        low.y = low.y.max(floor - SPACING);
        let points = stone(form, low, high);
        let mut groups = Vec::new();
        let cuts = laid(points, 0, &mut groups);
        let tiles = groups
            .iter()
            .map(|points| Tile {
                corners: corners(form, points, floor),
                foot: foot_of(points, floor),
            })
            .collect();
        let joints = joints(&groups);
        Self {
            cuts,
            tiles,
            joints,
        }
    }

    /// `whole`, a look of the form at `scale` in the outcrop's frame, cut
    /// into a look per tile, in that same frame, each break drawn as
    /// `breaks` draws it.
    pub fn looks(&self, whole: &Look, scale: f32, breaks: &BreakFace) -> Vec<Look> {
        let mut looks: Vec<Look> = vec![Look::default(); self.tiles.len()];
        cut(&self.cuts, whole.clone(), scale, breaks, &mut looks);
        looks
    }
}

/// Cut `look` along `node`, handing each tile its share.
fn cut(node: &Node, look: Look, scale: f32, breaks: &BreakFace, looks: &mut [Look]) {
    match node {
        Node::Leaf(Some(tile)) => looks[*tile] = look,
        Node::Leaf(None) => {}
        Node::Cut {
            plane,
            behind,
            ahead,
        } => {
            let (b, a) = split_look(&look, plane.normal, plane.offset * scale, breaks);
            cut(behind, b, scale, breaks, looks);
            cut(ahead, a, scale, breaks, looks);
        }
    }
}

/// The grid points between `low` and `high` inside the stone of `form`.
fn stone(form: &Clay, low: Vector3<f32>, high: Vector3<f32>) -> Vec<Vector3<f32>> {
    let cells = ((high - low) / SPACING).map(|side| side.ceil() as usize + 1);
    (0..cells.x)
        .into_par_iter()
        .flat_map_iter(|i| {
            (0..cells.y).flat_map(move |j| {
                (0..cells.z).filter_map(move |k| {
                    let p = low + Vector3::new(i as f32, j as f32, k as f32) * SPACING;
                    (form.distance(p) < 0.0).then_some(p)
                })
            })
        })
        .collect()
}

/// `points` laid in tiles, each tile's points pushed onto `groups`: the
/// tree of cuts that did it.
fn laid(points: Vec<Vector3<f32>>, depth: usize, groups: &mut Vec<Vec<Vector3<f32>>>) -> Node {
    if points.is_empty() {
        return Node::Leaf(None);
    }
    let held = hull_volume(&points);
    let fits = held <= FILL * filled(&points);
    let split = (!fits && depth < DEEPEST)
        .then(|| best_cut(&points))
        .flatten();
    let Some(plane) = split else {
        groups.push(points);
        return Node::Leaf(Some(groups.len() - 1));
    };
    let (behind, ahead): (Vec<_>, Vec<_>) =
        points.into_iter().partition(|p| plane.distance(*p) <= 0.0);
    Node::Cut {
        plane,
        behind: Box::new(laid(behind, depth + 1, groups)),
        ahead: Box::new(laid(ahead, depth + 1, groups)),
    }
}

/// The cut through the middle of `points` that leaves the smallest hulls,
/// of those that leave no sliver: across one of the axes, or one of the
/// level diagonals.
fn best_cut(points: &[Vector3<f32>]) -> Option<Plane> {
    let middle = points.iter().sum::<Vector3<f32>>() / points.len() as f32;
    let diagonal = std::f32::consts::FRAC_1_SQRT_2;
    let normals = [
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        Vector3::new(diagonal, 0.0, diagonal),
        Vector3::new(diagonal, 0.0, -diagonal),
    ];
    normals
        .iter()
        .filter_map(|&normal| {
            let plane = Plane::through(middle, normal);
            let (behind, ahead): (Vec<_>, Vec<_>) =
                points.iter().partition(|p| plane.distance(**p) <= 0.0);
            // A side of too few points, or points in one layer of the
            // grid, would be a tile with no body to it.
            let (held_behind, held_ahead) = (hull_volume(&behind), hull_volume(&ahead));
            let sliver = |side: &[Vector3<f32>], held: f32| {
                side.len() < LEAST_POINTS || held < LEAST_POINTS as f32 * SPACING.powi(3) / 4.0
            };
            if sliver(&behind, held_behind) || sliver(&ahead, held_ahead) {
                return None;
            }
            Some((held_behind + held_ahead, plane))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, plane)| plane)
}

/// The volume the grid points stand for, m³.
fn filled(points: &[Vector3<f32>]) -> f32 {
    points.len() as f32 * SPACING.powi(3)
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

/// The corners of the collider of a tile of `points`: its extremes, and
/// corners spread over its faces, each on the surface of `form` where it
/// is near it.
fn corners(form: &Clay, points: &[Vector3<f32>], floor: f32) -> Vec<Vector3<f32>> {
    let moved = onto_surface(form, points, floor);
    let faces: Vec<Vector3<f32>> = moved
        .iter()
        .zip(points)
        .filter(|(moved, point)| moved != point)
        .map(|(moved, _)| *moved)
        .collect();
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

/// `points`, grid points inside the stone of `form`, each within a grid
/// spacing of its surface moved out onto it, kept on or above the floor:
/// the grid stops short of the surface by up to a spacing, and a hull of
/// grid points alone would stand that far inside the look.
fn onto_surface(form: &Clay, points: &[Vector3<f32>], floor: f32) -> Vec<Vector3<f32>> {
    points
        .par_iter()
        .map(|&point| match form.distance(point) {
            depth if depth < -SPACING => point,
            _ => {
                let mut moved = surface_near(form, point);
                moved.y = moved.y.max(floor);
                moved
            }
        })
        .collect()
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

/// Where `points` stand on the floor at `floor`, if they do.
fn foot_of(points: &[Vector3<f32>], floor: f32) -> Option<Vector3<f32>> {
    let low: Vec<&Vector3<f32>> = points
        .iter()
        .filter(|p| p.y < floor + ON_FLOOR * SPACING)
        .collect();
    (!low.is_empty()).then(|| {
        let mut foot = low.iter().copied().sum::<Vector3<f32>>() / low.len() as f32;
        foot.y = floor;
        foot
    })
}

/// A cell of the grid tiles' points are binned in to find where they meet.
type Cell = (i32, i32, i32);

/// The tiles of `groups` whose points meet, and where.
fn joints(groups: &[Vec<Vector3<f32>>]) -> Vec<Joint> {
    let cell = MEETING * SPACING;
    let key = |p: &Vector3<f32>| {
        (
            (p.x / cell).floor() as i32,
            (p.y / cell).floor() as i32,
            (p.z / cell).floor() as i32,
        )
    };
    let mut grid: FxHashMap<Cell, Vec<(usize, Vector3<f32>)>> = FxHashMap::default();
    for (tile, points) in groups.iter().enumerate() {
        for p in points {
            grid.entry(key(p)).or_default().push((tile, *p));
        }
    }
    // Where each pair meets: the sum of the points along it, and how many.
    let mut meetings: FxHashMap<(usize, usize), (Vector3<f32>, usize)> = FxHashMap::default();
    for (tile, points) in groups.iter().enumerate() {
        for p in points {
            let (x, y, z) = key(p);
            for neighbour in (-1..=1).flat_map(|dx| {
                (-1..=1).flat_map(move |dy| (-1..=1).map(move |dz| (x + dx, y + dy, z + dz)))
            }) {
                for (other, q) in grid.get(&neighbour).into_iter().flatten() {
                    if *other > tile && (p - q).norm() <= cell {
                        let meeting = meetings.entry((tile, *other)).or_default();
                        meeting.0 += 0.5 * (p + q);
                        meeting.1 += 1;
                    }
                }
            }
        }
    }
    let mut joints: Vec<Joint> = meetings
        .into_iter()
        .map(|((a, b), (sum, count))| Joint {
            a,
            b,
            at: sum / count as f32,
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
        let tiling = Tiling::of(&clay, 0.0);
        (tiling, hole)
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
