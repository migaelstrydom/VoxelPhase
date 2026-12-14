//! Points made into a convex hull, and a hull into a collider's.

use nalgebra::{Isometry3, Translation3, Vector3};
use rustc_hash::FxHashMap;
use smallvec::SmallVec;

use crate::collision::convex_hull::{ConvexHull, HullFace, MAX_HULL_VERTICES};
use crate::collision::hull_split::Plane;
use crate::geometry::convex_hull;

/// Smallest share of the square of its hull's size a face's doubled area
/// may be: well clear of what a collider's hull takes for a face with no
/// direction, so rounding never makes one.
const LEAST_FACE_SHARE: f32 = 1.0e-4;
/// Thinnest a hull may be against its thickest to be a collider: twice
/// what a collider's hull refuses.
const LEAST_THICKNESS: f32 = 0.02;

/// A convex hull as its corners and its faces, each three corners
/// anticlockwise seen from outside.
#[derive(Debug, Clone)]
pub(super) struct Corners {
    pub at: Vec<Vector3<f32>>,
    pub faces: Vec<[usize; 3]>,
    /// The plane of each face, facing out.
    planes: Vec<Plane>,
}

impl Corners {
    /// The hull of `points`, a corner taken out and the hull found again
    /// while any face is a sliver: a point a hair outside a nearly flat
    /// face leaves one, and a collider's hull refuses it. `None` if the
    /// points enclose no volume.
    ///
    /// Its cost grows as the square of the points, so it is for hundreds;
    /// and a point lying on a flat side is kept as a corner, so it is for
    /// points that are corners already ([`extremes`]).
    pub fn of(points: &[Vector3<f32>]) -> Option<Self> {
        let mut points = points.to_vec();
        loop {
            let (at, faces) = convex_hull(&points)?;
            // Points in a plane to within rounding can leave it a surface
            // with a fold in it: no hull.
            if !closed(&faces) {
                return None;
            }
            let size = at
                .iter()
                .flat_map(|a| at.iter().map(move |b| (a - b).norm()))
                .fold(0.0, f32::max);
            let sliver = faces.iter().find(|&&[a, b, c]| {
                (at[b] - at[a]).cross(&(at[c] - at[a])).norm() <= LEAST_FACE_SHARE * size * size
            });
            let Some(&[a, b, c]) = sliver else {
                let planes = faces
                    .iter()
                    .map(|&[a, b, c]| {
                        let normal = (at[b] - at[a]).cross(&(at[c] - at[a])).normalize();
                        Plane::through(at[a], normal)
                    })
                    .collect();
                return Some(Self { at, faces, planes });
            };
            // The corner nearest the line through the other two is the one
            // that barely stands out.
            let off_line = |p: usize, q: usize, r: usize| {
                let line = at[r] - at[q];
                (at[p] - at[q]).cross(&line).norm() / line.norm().max(f32::EPSILON)
            };
            let barely = [(a, b, c), (b, c, a), (c, a, b)]
                .into_iter()
                .min_by(|x, y| off_line(x.0, x.1, x.2).total_cmp(&off_line(y.0, y.1, y.2)))
                .map(|(corner, _, _)| corner)
                .expect("a face has three corners");
            points = at;
            points.swap_remove(barely);
        }
    }

    /// Its volume, m³.
    pub fn volume(&self) -> f32 {
        let middle = self.middle();
        self.faces
            .iter()
            .map(|&[a, b, c]| {
                let (a, b, c) = (
                    self.at[a] - middle,
                    self.at[b] - middle,
                    self.at[c] - middle,
                );
                a.dot(&b.cross(&c)) / 6.0
            })
            .sum()
    }

    /// How far `p` stands in front of the face it is most in front of, m:
    /// negative inside, and for a point outside no more than its distance.
    pub fn outside(&self, p: Vector3<f32>) -> f32 {
        self.planes
            .iter()
            .map(|plane| plane.distance(p))
            .fold(f32::NEG_INFINITY, f32::max)
    }

    /// The way out of the face `p` is most in front of: for a point on the
    /// hull, the way its surface faces there.
    pub fn facing(&self, p: Vector3<f32>) -> Vector3<f32> {
        self.planes
            .iter()
            .max_by(|a, b| a.distance(p).total_cmp(&b.distance(p)))
            .map_or_else(Vector3::y, |plane| plane.normal)
    }

    /// The mean of its corners.
    pub fn middle(&self) -> Vector3<f32> {
        self.at.iter().sum::<Vector3<f32>>() / self.at.len() as f32
    }

    /// It as a collider's hull, in the frame of its corners' middle, which
    /// is returned with it. `None` if it has more corners than a collider's
    /// hull may or is too thin to be one.
    pub fn collider(&self) -> Option<(Isometry3<f32>, ConvexHull)> {
        if self.at.len() > MAX_HULL_VERTICES {
            return None;
        }
        let middle = self.middle();
        let local: Vec<Vector3<f32>> = self.at.iter().map(|corner| corner - middle).collect();
        let extent = |axis: usize| {
            let along = local.iter().map(|corner| corner[axis]);
            along.clone().fold(f32::MIN, f32::max) - along.fold(f32::MAX, f32::min)
        };
        let extents = [extent(0), extent(1), extent(2)];
        let (thinnest, thickest) = (
            extents.iter().copied().fold(f32::MAX, f32::min),
            extents.iter().copied().fold(0.0, f32::max),
        );
        if thinnest < LEAST_THICKNESS * thickest {
            return None;
        }
        let faces = self
            .faces
            .iter()
            .zip(&self.planes)
            .map(|(&[a, b, c], plane)| HullFace {
                vertex_indices: SmallVec::from_slice(&[a as u16, b as u16, c as u16]),
                normal: plane.normal,
            })
            .collect();
        Some((
            Translation3::from(middle).into(),
            ConvexHull::new(local, faces),
        ))
    }
}

/// Whether every edge of `faces` is run once each way: a surface with no
/// hole, fold or seam in it.
fn closed(faces: &[[usize; 3]]) -> bool {
    let mut edges: FxHashMap<(usize, usize), u32> = FxHashMap::default();
    for face in faces {
        for k in 0..3 {
            *edges.entry((face[k], face[(k + 1) % 3])).or_default() += 1;
        }
    }
    edges
        .iter()
        .all(|(&(from, to), &count)| count == 1 && edges.get(&(to, from)) == Some(&1))
}

/// `count` directions spread evenly over the sphere.
fn directions(count: usize) -> impl Iterator<Item = Vector3<f32>> {
    let golden = std::f32::consts::PI * (3.0 - 5.0f32.sqrt());
    (0..count).map(move |k| {
        let y = 1.0 - 2.0 * (k as f32 + 0.5) / count as f32;
        let ring = (1.0 - y * y).sqrt();
        let turn = golden * k as f32;
        Vector3::new(ring * turn.cos(), y, ring * turn.sin())
    })
}

/// The points of `points` furthest along each of `count` directions spread
/// over the sphere, each once: corners of a hull close to theirs.
pub(super) fn extremes(points: &[Vector3<f32>], count: usize) -> Vec<Vector3<f32>> {
    if points.is_empty() {
        return Vec::new();
    }
    let mut furthest: Vec<usize> = directions(count)
        .map(|direction| {
            (0..points.len())
                .max_by(|&a, &b| {
                    points[a]
                        .dot(&direction)
                        .total_cmp(&points[b].dot(&direction))
                })
                .expect("there are points")
        })
        .collect();
    furthest.sort_unstable();
    furthest.dedup();
    furthest.into_iter().map(|index| points[index]).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn box_corners(half: Vector3<f32>) -> Vec<Vector3<f32>> {
        let mut corners = Vec::new();
        for x in [-1.0, 1.0] {
            for y in [-1.0, 1.0] {
                for z in [-1.0, 1.0] {
                    corners.push(Vector3::new(x * half.x, y * half.y, z * half.z));
                }
            }
        }
        corners
    }

    #[test]
    fn a_box_of_points_is_a_hull_of_its_volume_that_holds_its_middle() {
        let half = Vector3::new(1.0, 0.5, 0.25);
        let mut points = box_corners(half);
        points.push(Vector3::new(0.1, 0.1, 0.1));
        let hull = Corners::of(&points).expect("a box encloses a volume");
        assert_eq!(hull.at.len(), 8);
        assert!((hull.volume() - 1.0).abs() < 1e-5, "{}", hull.volume());
        assert!((hull.outside(Vector3::zeros()) + 0.25).abs() < 1e-6);
        assert!((hull.outside(Vector3::new(0.0, 0.8, 0.0)) - 0.3).abs() < 1e-6);
    }

    #[test]
    fn a_hull_is_a_collider_about_its_middle() {
        let along = Vector3::new(3.0, 1.0, -2.0);
        let points: Vec<_> = box_corners(Vector3::repeat(0.5))
            .into_iter()
            .map(|corner| corner + along)
            .collect();
        let (frame, hull) = Corners::of(&points)
            .and_then(|corners| corners.collider())
            .expect("a cube is a collider");
        assert!((frame.translation.vector - along).norm() < 1e-6);
        assert!((hull.compute_volume() - 1.0).abs() < 1e-5);
    }

    #[test]
    fn points_in_a_plane_or_a_sheet_too_thin_are_no_collider() {
        let flat = box_corners(Vector3::new(1.0, 0.0, 1.0));
        assert!(Corners::of(&flat).is_none());
        let sheet = box_corners(Vector3::new(1.0, 0.001, 1.0));
        assert!(Corners::of(&sheet).and_then(|c| c.collider()).is_none());
    }

    #[test]
    fn the_extremes_of_a_box_of_points_are_its_corners() {
        let mut points = box_corners(Vector3::new(1.0, 0.5, 0.25));
        points.extend((0..50).map(|k| Vector3::repeat(0.004 * k as f32)));
        let mut found = extremes(&points, 64);
        found.sort_by(|a, b| (a.x, a.y, a.z).partial_cmp(&(b.x, b.y, b.z)).unwrap());
        assert_eq!(found.len(), 8);
    }
}
