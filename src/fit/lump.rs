//! A piece of a drawn surface, as the fitter cuts it up: its triangles,
//! and how they fall to either side of a plane and into connected pieces.

use nalgebra::{Point3, Vector3};
use rustc_hash::FxHashMap;
use smallvec::SmallVec;

use crate::collision::hull_split::Plane;
use crate::collision::ray_triangle::ray_triangle;
use crate::collision::sphere_triangle::closest_point_on_triangle;
use crate::collision::Triangle;

/// How near two corners are one, m.
const WELD: f32 = 1e-4;
/// How near a plane a corner is on it, m.
const ON_THE_PLANE: f32 = 1e-6;
/// How far along a ray it must go before what it meets counts, m: a ray
/// from a point on the surface does not meet it there.
const OFF_THE_START: f32 = 1e-4;

/// Triangles of a drawn surface that hang together.
#[derive(Debug, Clone)]
pub(super) struct Lump {
    pub triangles: Vec<Triangle>,
}

impl Lump {
    /// `triangles` as the pieces they hang together in: triangles that
    /// share a corner are of one piece.
    pub fn pieces(triangles: Vec<Triangle>) -> Vec<Lump> {
        let mut corners: FxHashMap<[i32; 3], usize> = FxHashMap::default();
        let mut owner: Vec<usize> = Vec::new();
        fn root(owner: &mut [usize], mut index: usize) -> usize {
            while owner[index] != index {
                owner[index] = owner[owner[index]];
                index = owner[index];
            }
            index
        }
        let mut first_corner = Vec::with_capacity(triangles.len());
        for triangle in &triangles {
            let ids = [triangle.v0, triangle.v1, triangle.v2].map(|p| {
                let next = owner.len();
                let id = *corners.entry(welded(p)).or_insert(next);
                if id == next {
                    owner.push(next);
                }
                id
            });
            let a = root(&mut owner, ids[0]);
            for id in &ids[1..] {
                let b = root(&mut owner, *id);
                owner[b] = a;
            }
            first_corner.push(ids[0]);
        }
        let mut pieces: FxHashMap<usize, Vec<Triangle>> = FxHashMap::default();
        for (triangle, corner) in triangles.into_iter().zip(first_corner) {
            pieces
                .entry(root(&mut owner, corner))
                .or_default()
                .push(triangle);
        }
        let mut pieces: Vec<(usize, Vec<Triangle>)> = pieces.into_iter().collect();
        pieces.sort_unstable_by_key(|(root, _)| *root);
        pieces
            .into_iter()
            .map(|(_, triangles)| Lump { triangles })
            .collect()
    }

    /// Its corners, each once.
    pub fn corners(&self) -> Vec<Vector3<f32>> {
        let mut seen: FxHashMap<[i32; 3], ()> = FxHashMap::default();
        let mut corners = Vec::new();
        for triangle in &self.triangles {
            for p in [triangle.v0, triangle.v1, triangle.v2] {
                if seen.insert(welded(p), ()).is_none() {
                    corners.push(p.coords);
                }
            }
        }
        corners
    }

    /// The point of it nearest `p`; `None` if it has no triangles.
    pub fn nearest(&self, p: Point3<f32>) -> Option<Point3<f32>> {
        self.triangles
            .iter()
            .map(|triangle| closest_point_on_triangle(p, triangle))
            .min_by(|a, b| (a - p).norm_squared().total_cmp(&(b - p).norm_squared()))
    }

    /// Where a ray from `from` along `direction` first meets it; `None` if
    /// it never does.
    pub fn first_met(&self, from: Point3<f32>, direction: Vector3<f32>) -> Option<Point3<f32>> {
        self.triangles
            .iter()
            .filter_map(|triangle| ray_triangle(from, direction, triangle, f32::INFINITY))
            .map(|hit| hit.t)
            .filter(|&along| along > OFF_THE_START)
            .min_by(f32::total_cmp)
            .map(|along| from + direction * along)
    }

    /// It and `other` as one.
    pub fn with(&self, other: &Lump) -> Lump {
        let mut triangles = self.triangles.clone();
        triangles.extend_from_slice(&other.triangles);
        Lump { triangles }
    }

    /// The pieces it falls into when cut along `plane`: those in front of
    /// it, then those behind. A triangle that crosses the plane is cut
    /// along it.
    pub fn cut(&self, plane: &Plane) -> (Vec<Lump>, Vec<Lump>) {
        let (front, back) = cut_triangles(&self.triangles, plane);
        (Lump::pieces(front), Lump::pieces(back))
    }
}

/// What of `triangles` lies in front of `plane`, and what behind, those that
/// cross it cut along it.
pub fn cut_triangles(triangles: &[Triangle], plane: &Plane) -> (Vec<Triangle>, Vec<Triangle>) {
    let (mut front, mut back) = (Vec::new(), Vec::new());
    for triangle in triangles {
        cut_triangle(triangle, plane, &mut front, &mut back);
    }
    (front, back)
}

/// The cell of the weld grid `p` falls in.
fn welded(p: Point3<f32>) -> [i32; 3] {
    [0, 1, 2].map(|axis| (p[axis] / WELD).round() as i32)
}

/// `triangle` as what of it lies in front of `plane` and what behind.
fn cut_triangle(
    triangle: &Triangle,
    plane: &Plane,
    front: &mut Vec<Triangle>,
    back: &mut Vec<Triangle>,
) {
    let corners = [triangle.v0, triangle.v1, triangle.v2];
    let heights = corners.map(|corner| plane.distance(corner.coords));
    if heights.iter().all(|&height| height >= -ON_THE_PLANE) {
        front.push(*triangle);
        return;
    }
    if heights.iter().all(|&height| height <= ON_THE_PLANE) {
        back.push(*triangle);
        return;
    }
    let mut ahead: SmallVec<[Point3<f32>; 4]> = SmallVec::new();
    let mut behind: SmallVec<[Point3<f32>; 4]> = SmallVec::new();
    for i in 0..3 {
        let (a, b) = (corners[i], corners[(i + 1) % 3]);
        let (height_a, height_b) = (heights[i], heights[(i + 1) % 3]);
        if height_a >= 0.0 {
            ahead.push(a);
        }
        if height_a <= 0.0 {
            behind.push(a);
        }
        if (height_a > 0.0 && height_b < 0.0) || (height_a < 0.0 && height_b > 0.0) {
            let crossing = crossing(a, height_a, b, height_b);
            ahead.push(crossing);
            behind.push(crossing);
        }
    }
    for (polygon, side) in [(ahead, front), (behind, back)] {
        for k in 1..polygon.len().saturating_sub(1) {
            let piece = Triangle::new(polygon[0], polygon[k], polygon[k + 1]);
            if piece.normal_unnormalized().norm_squared() > 0.0 {
                side.push(piece);
            }
        }
    }
}

/// Where the edge from `a` to `b` crosses the plane they are `height_a` and
/// `height_b` from, found the same whichever way round the edge is given,
/// so that two triangles sharing it are cut at one point.
fn crossing(a: Point3<f32>, height_a: f32, b: Point3<f32>, height_b: f32) -> Point3<f32> {
    let ordered = (a.x, a.y, a.z) <= (b.x, b.y, b.z);
    let (from, height_from, to, height_to) = if ordered {
        (a, height_a, b, height_b)
    } else {
        (b, height_b, a, height_a)
    };
    from + (to - from) * (height_from / (height_from - height_to))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fit::box_triangles;

    fn unit_box_at(x: f32) -> Vec<Triangle> {
        box_triangles(Point3::new(x, 0.0, 0.0), Point3::new(x + 1.0, 1.0, 1.0))
    }

    #[test]
    fn triangles_that_share_no_corner_are_pieces_apart() {
        let mut triangles = unit_box_at(0.0);
        triangles.extend(unit_box_at(3.0));
        let pieces = Lump::pieces(triangles);
        assert_eq!(pieces.len(), 2);
        assert!(pieces.iter().all(|piece| piece.triangles.len() == 12));
        assert_eq!(pieces[0].corners().len(), 8);
    }

    #[test]
    fn a_box_cut_through_its_middle_is_a_piece_on_either_side_meeting_at_the_cut() {
        let lump = Lump {
            triangles: unit_box_at(0.0),
        };
        let plane = Plane::through(Vector3::new(0.25, 0.0, 0.0), Vector3::x());
        let (front, back) = lump.cut(&plane);
        assert_eq!((front.len(), back.len()), (1, 1));
        let span = |lump: &Lump| {
            let along = lump.corners().into_iter().map(|corner| corner.x);
            (
                along.clone().fold(f32::MAX, f32::min),
                along.fold(f32::MIN, f32::max),
            )
        };
        let (low, high) = span(&front[0]);
        assert!((low - 0.25).abs() < 1e-6 && (high - 1.0).abs() < 1e-6);
        let (low, high) = span(&back[0]);
        assert!(low.abs() < 1e-6 && (high - 0.25).abs() < 1e-6);
        // Each side has the box's four corners there, and where the cut
        // crosses the four edges and the four faces' diagonals.
        assert_eq!(front[0].corners().len(), 12);
        assert_eq!(back[0].corners().len(), 12);
    }

    #[test]
    fn a_ray_meets_the_nearer_side_first_and_not_the_side_it_starts_on() {
        let lump = Lump {
            triangles: unit_box_at(0.0),
        };
        let from_outside = lump
            .first_met(Point3::new(-2.0, 0.4, 0.6), Vector3::x())
            .expect("the ray runs through the box");
        assert!((from_outside - Point3::new(0.0, 0.4, 0.6)).norm() < 1e-6);
        let from_a_side = lump
            .first_met(Point3::new(0.0, 0.4, 0.6), Vector3::x())
            .expect("the ray runs through the box");
        assert!((from_a_side - Point3::new(1.0, 0.4, 0.6)).norm() < 1e-6);
        assert!(lump
            .first_met(Point3::new(-2.0, 0.4, 0.6), -Vector3::x())
            .is_none());
    }

    #[test]
    fn a_plane_that_misses_leaves_everything_on_one_side() {
        let lump = Lump {
            triangles: unit_box_at(0.0),
        };
        let (front, back) = lump.cut(&Plane::through(Vector3::new(-1.0, 0.0, 0.0), Vector3::x()));
        assert_eq!((front.len(), back.len()), (1, 0));
        assert_eq!(front[0].triangles.len(), 12);
    }

    #[test]
    fn a_cut_under_two_posts_parts_them() {
        // A sill of three boxes in a row, and a post on each end of it:
        // boxes that touch share the corners of the face between them.
        let mut triangles: Vec<Triangle> =
            [0.0, 1.0, 2.0].into_iter().flat_map(unit_box_at).collect();
        for x in [0.0, 2.0] {
            triangles.extend(box_triangles(
                Point3::new(x, 1.0, 0.0),
                Point3::new(x + 1.0, 2.0, 1.0),
            ));
        }
        assert_eq!(Lump::pieces(triangles.clone()).len(), 1);
        let lump = Lump { triangles };
        let (front, back) = lump.cut(&Plane::through(Vector3::new(0.0, 1.5, 0.0), Vector3::y()));
        assert_eq!((front.len(), back.len()), (2, 1));
        // Each is the top of one post: over one end of the sill, not both.
        for post in &front {
            let corners = post.corners();
            let across = corners.iter().map(|corner| corner.x);
            let (low, high) = (
                across.clone().fold(f32::MAX, f32::min),
                across.fold(f32::MIN, f32::max),
            );
            assert!((high - low - 1.0).abs() < 1e-6, "{low} to {high}");
        }
    }
}
