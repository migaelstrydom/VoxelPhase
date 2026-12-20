//! Keeps a boulder's hulls out of the ground it broke from.
//!
//! ```text
//!   Occupancy of the whole fragment ──▶ BrokenFrom ──▶ points in the ground
//!   a piece's mesh ──────────────────────────┴───────▶ its break faces
//!                                                          │
//!   a hull ──▶ cut back off every point it holds ──▶ cut where a break face
//!                                                    lies deepest in it, until
//!                                                    none does
//! ```
//!
//! The ground's new surface lies where the piece's break faces do. Their
//! corners alone will not do: planes through two of them can leave a spur of
//! the hull hanging through the edge between.

use nalgebra::{Point3, Vector3};

use super::cells::Forbidden;
use crate::collision::hull_split::{HullDraft, Plane};
use crate::collision::ConvexHull;
use crate::terrain::{FragmentMesh, Occupancy, Sample};

/// How many of a hull's faces are tried to cut it back along.
const FACES_TRIED: usize = 3;
/// How deep a break face may lie in a hull, m: less than the solver corrects.
const SLACK: f32 = 0.002;
/// Most cuts made to clear a hull of the break faces.
const MOST_CUTS: usize = 12;

/// What a fragment, and every piece it cracks into, broke from.
pub struct BrokenFrom {
    occupancy: Occupancy,
    forbidden: Forbidden,
}

impl BrokenFrom {
    /// What the fragment whose samples are `occupancy` broke from.
    pub fn new(occupancy: Occupancy) -> Self {
        Self {
            forbidden: Forbidden::of(&occupancy),
            occupancy,
        }
    }

    /// What no hull of the whole fragment may hold.
    pub fn forbidden(&self) -> &Forbidden {
        &self.forbidden
    }

    /// The ground round a piece of the fragment drawn as `mesh`, each of its
    /// points put through `place`.
    pub fn round(
        &self,
        mesh: &FragmentMesh,
        place: impl Fn(Point3<f32>) -> Vector3<f32>,
    ) -> Ground {
        let on_a_break: Vec<bool> = mesh
            .vertices
            .iter()
            .map(|v| self.faces_ground(mesh.origin + v.pos))
            .collect();
        let at = |i: u32| place(mesh.origin + mesh.vertices[i as usize].pos);
        // Where only an edge of a triangle faces ground, the ground comes to a
        // ridge there: the edge alone, as a triangle of no area.
        let breaks = mesh.indices.chunks_exact(3).filter_map(|t| {
            let facing: Vec<u32> = t
                .iter()
                .copied()
                .filter(|&i| on_a_break[i as usize])
                .collect();
            match facing[..] {
                [a, b, c] => Some([at(a), at(b), at(c)]),
                [a, b] => Some([at(a), at(b), at(b)]),
                _ => None,
            }
        });
        Ground {
            points: self
                .forbidden
                .ground
                .iter()
                .map(|p| place(self.occupancy.world_position(*p)))
                .collect(),
            breaks: breaks.collect(),
        }
    }

    /// Whether the surface at `at`, a corner of the mesh, parts the fragment
    /// from ground: the corner lies on a lattice edge, between a sample of its
    /// own and one that is not.
    fn faces_ground(&self, at: Point3<f32>) -> bool {
        let index = self.occupancy.index_position(at);
        let dims = self.occupancy.dims();
        let off = index.map(|i| (i - i.round()).abs());
        let along = off.imax();
        [index[along].floor(), index[along].ceil()]
            .into_iter()
            .any(|end| {
                let mut s = index.map(|i| i.round());
                s[along] = end;
                (0..3).all(|a| s[a] >= 0.0 && s[a] < dims[a] as f32)
                    && self.occupancy.sample([0, 1, 2].map(|a| s[a] as usize)) == Sample::Obstacle
            })
    }
}

/// The ground round one piece, in the frame its hulls are made in.
pub struct Ground {
    points: Vec<Vector3<f32>>,
    /// Where the piece broke off it: triangles, and edges as triangles of no
    /// area.
    breaks: Vec<[Vector3<f32>; 3]>,
}

impl Ground {
    /// `hull`, about `centre`, cut back `inset` clear of the ground.
    pub fn clear(&self, mut hull: ConvexHull, centre: Vector3<f32>, inset: f32) -> ConvexHull {
        for point in &self.points {
            let point = point - centre;
            if point.norm_squared() < hull.bounding_radius.powi(2) && holds(&hull, point) {
                hull = cut_back(&hull, point, inset).unwrap_or(hull);
            }
        }
        let reach = hull.bounding_radius;
        let near: Vec<[Vector3<f32>; 3]> = self
            .breaks
            .iter()
            .map(|corners| corners.map(|p| p - centre))
            .filter(|[a, b, c]| {
                let (low, high) = (a.inf(b).inf(c), a.sup(b).sup(c));
                (0..3).all(|axis| low[axis] < reach && high[axis] > -reach)
            })
            .collect();
        for _ in 0..MOST_CUTS {
            let deepest = near
                .iter()
                .filter_map(|triangle| deepest_in(&hull, triangle))
                .max_by(|a, b| a.0.total_cmp(&b.0));
            let Some((_, point)) = deepest.filter(|(depth, _)| *depth > SLACK) else {
                break;
            };
            let Some(less) = cut_back(&hull, point, inset) else {
                break;
            };
            hull = less;
        }
        hull
    }
}

/// `hull` cut back `inset` clear of `point`, which it holds, by whichever plane
/// leaves most of it: across the way to the point from its middle, or along
/// one of the faces the point is least far behind. `None` if no plane leaves a
/// hull.
fn cut_back(hull: &ConvexHull, point: Vector3<f32>, inset: f32) -> Option<ConvexHull> {
    let mut faces: Vec<(f32, Vector3<f32>)> = planes(hull)
        .map(|face| (-face.distance(point), face.normal))
        .collect();
    faces.sort_by(|a, b| a.0.total_cmp(&b.0));
    let whole = HullDraft::of(hull);
    faces
        .iter()
        .take(FACES_TRIED)
        .map(|(_, normal)| *normal)
        .chain(point.try_normalize(1e-6))
        .filter_map(|normal| {
            let plane = Plane::through(point - normal * inset, normal);
            let cut = whole.trim(plane)?;
            Some((cut.volume(), cut))
        })
        .max_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, cut)| cut.build())
}

/// The point of `triangle` that lies deepest in `hull`, and how deep; `None` if
/// they are clear of each other.
pub(crate) fn deepest_in(
    hull: &ConvexHull,
    triangle: &[Vector3<f32>; 3],
) -> Option<(f32, Vector3<f32>)> {
    let clear = planes(hull).any(|face| triangle.iter().all(|p| face.distance(*p) >= 0.0));
    if clear {
        return None;
    }
    let mut inside = triangle.to_vec();
    for face in planes(hull) {
        let mut kept = Vec::with_capacity(inside.len() + 1);
        for (k, a) in inside.iter().enumerate() {
            let b = inside[(k + 1) % inside.len()];
            let (from, to) = (face.distance(*a), face.distance(b));
            if from <= 0.0 {
                kept.push(*a);
            }
            if (from < 0.0 && to > 0.0) || (from > 0.0 && to < 0.0) {
                kept.push(a + (b - a) * (from / (from - to)));
            }
        }
        if kept.is_empty() {
            return None;
        }
        inside = kept;
    }
    // Depth is concave over the part inside: its middle is deeper than most
    // of its corners, which lie on faces.
    inside.push(inside.iter().sum::<Vector3<f32>>() / inside.len() as f32);
    inside
        .into_iter()
        .map(|p| {
            let depth = planes(hull)
                .map(|face| -face.distance(p))
                .fold(f32::MAX, f32::min);
            (depth, p)
        })
        .max_by(|a, b| a.0.total_cmp(&b.0))
}

/// Whether `hull` holds `point`.
fn holds(hull: &ConvexHull, point: Vector3<f32>) -> bool {
    planes(hull).all(|face| face.distance(point) < 0.0)
}

fn planes(hull: &ConvexHull) -> impl Iterator<Item = Plane> + '_ {
    hull.faces
        .iter()
        .map(|face| Plane::through(hull.vertices[face.vertex_indices[0] as usize], face.normal))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::convex_hull::cube_hull;

    fn lowest(hull: &ConvexHull) -> f32 {
        hull.vertices.iter().map(|v| v.y).fold(f32::MAX, f32::min)
    }

    #[test]
    fn a_hull_is_cut_back_off_a_point_of_the_ground() {
        let ground = Ground {
            points: vec![Vector3::new(0.2, -0.8, 0.0)],
            breaks: Vec::new(),
        };
        let hull = ground.clear(cube_hull(Vector3::repeat(1.0)), Vector3::zeros(), 0.01);
        assert!(!holds(&hull, ground.points[0]));
        assert!(hull.compute_volume() > 0.85 * 8.0);
    }

    /// A ridge of ground whose ends lie outside a hull it runs through: no
    /// corner of the break is in the hull, and it is cut back all the same.
    #[test]
    fn a_hull_is_cut_back_off_a_ridge_that_passes_under_it() {
        let ends = [Vector3::new(0.0, -0.9, -1.5), Vector3::new(0.0, -0.9, 1.5)];
        let ridge = [ends[0], ends[1], ends[1]];
        let ground = Ground {
            points: ends.to_vec(),
            breaks: vec![ridge],
        };
        let whole = cube_hull(Vector3::repeat(1.0));
        let deep = |hull: &ConvexHull| deepest_in(hull, &ridge).map_or(0.0, |(depth, _)| depth);
        assert!(deep(&whole) > 0.09);
        let hull = ground.clear(whole, Vector3::zeros(), 0.01);
        assert!(deep(&hull) <= SLACK, "{} m deep", deep(&hull));
        assert!(lowest(&hull) >= -0.9);
    }

    #[test]
    fn a_triangle_beside_a_hull_is_not_in_it() {
        let hull = cube_hull(Vector3::repeat(1.0));
        let beside = [[1.1, 0.0, 0.0], [2.0, 1.0, 0.0], [2.0, 0.0, 1.0]].map(Vector3::from);
        assert!(deepest_in(&hull, &beside).is_none());
        let through = [[-3.0, 0.5, -3.0], [3.0, 0.5, -3.0], [0.0, 0.5, 6.0]].map(Vector3::from);
        let (depth, _) = deepest_in(&hull, &through).expect("it passes through");
        assert!((depth - 0.5).abs() < 1e-4, "{depth}");
    }
}
