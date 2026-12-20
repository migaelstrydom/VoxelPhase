//! Points made into a convex hull, and a hull into a collider's.

use nalgebra::{Isometry3, Translation3, Vector3};
use smallvec::SmallVec;

use crate::collision::convex_hull::{ConvexHull, HullFace, MAX_HULL_VERTICES};
use crate::collision::coplanar_faces::{coplanar_neighbours, merge_coplanar};
use crate::collision::hull_split::Plane;
use crate::geometry::convex_hull;

/// Smallest share of the square of its hull's size a face's doubled area
/// may be: well clear of what a collider's hull takes for a face with no
/// direction, so rounding never makes one.
const LEAST_FACE_SHARE: f32 = 1.0e-4;
/// Thinnest a hull may be against its size to be a collider: twice what a
/// collider's hull refuses.
const LEAST_THICKNESS: f32 = 0.02;
/// How far behind each face, as a share of the hull's size, the middle of
/// its corners must lie: a collider's hull winds each face by which side
/// of it that middle is on, and rounding must not decide it.
const BEHIND_EVERY_FACE: f32 = 1.0e-5;

/// How many directions a hull's first corners are the extremes along.
const SEED_DIRECTIONS: usize = 14;
/// How nearly as far out as another a corner is, m, to be as far out.
const OUT_AS_FAR: f32 = 1e-5;
/// How many corners a hull may try for each it is allowed: one that would
/// leave a face no collider takes is passed over for the next furthest out.
const TRIES_A_CORNER: usize = 2;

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
    /// The hull of `points`, fit to be a collider's: a corner taken out
    /// and the hull found again while any face is one a collider's hull
    /// would refuse or wind the wrong way (a sliver, which a point a hair
    /// outside a nearly flat face leaves; a face the corners' middle does
    /// not lie clearly behind). `None` if the points enclose no volume, or
    /// a sheet too thin to collide, whichever way it lies.
    ///
    /// Its cost grows as the square of the points, so it is for hundreds;
    /// and a point lying on a flat side is kept as a corner, so it is for
    /// points that are corners already ([`extremes`]).
    pub fn of(points: &[Vector3<f32>]) -> Option<Self> {
        let mut points = points.to_vec();
        loop {
            let (at, faces) = convex_hull(&points)?;
            let size = at
                .iter()
                .enumerate()
                .flat_map(|(k, a)| at[k + 1..].iter().map(move |b| (a - b).norm_squared()))
                .fold(0.0, f32::max)
                .sqrt();
            let middle = at.iter().sum::<Vector3<f32>>() / at.len() as f32;
            let refused = faces.iter().find(|&&[a, b, c]| {
                let area = (at[b] - at[a]).cross(&(at[c] - at[a]));
                area.norm() <= LEAST_FACE_SHARE * size * size
                    || area.normalize().dot(&(middle - at[a])) > -BEHIND_EVERY_FACE * size
            });
            let Some(&[a, b, c]) = refused else {
                let planes: Vec<Plane> = faces
                    .iter()
                    .map(|&[a, b, c]| {
                        let normal = (at[b] - at[a]).cross(&(at[c] - at[a])).normalize();
                        Plane::through(at[a], normal)
                    })
                    .collect();
                // Its least width across a face: an axis-aligned box round
                // it would call a thin sheet thick if it lay at a slant.
                let thickness = planes
                    .iter()
                    .map(|plane| {
                        at.iter()
                            .map(|corner| -plane.distance(*corner))
                            .fold(0.0, f32::max)
                    })
                    .fold(f32::MAX, f32::min);
                return (thickness >= LEAST_THICKNESS * size).then_some(Self { at, faces, planes });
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

    /// A hull of no more than `limit` of `corners`, and how far the rest
    /// stand over its faces: a few far-flung ones, then whichever corner
    /// stands furthest out, until none stands out by more than `aim` or
    /// the limit is met. A corner the hull would not keep, because it would
    /// leave a face no collider takes, is passed over for the next.
    pub fn round(corners: &[Vector3<f32>], limit: usize, aim: f32) -> Option<(Self, f32)> {
        let limit = limit.clamp(4, MAX_HULL_VERTICES);
        // The extremes come with four more, which alone are a hull.
        let seeds = SEED_DIRECTIONS
            .checked_add(4)
            .filter(|&seeds| seeds <= limit)
            .map_or(0, |_| SEED_DIRECTIONS);
        let mut hull = Self::of(&extremes(corners, seeds))?;
        // Those to look at: not passed over, and not held by the hull.
        let mut passed_over = vec![false; corners.len()];
        let mut left: Vec<usize> = (0..corners.len()).collect();
        for _ in 0..TRIES_A_CORNER * limit {
            if hull.at.len() >= limit {
                break;
            }
            // Of corners as far out as each other, as all on a flat side
            // over a face are, the one furthest from the hull's middle:
            // that one is a corner of the side, and the rest lie on it.
            let middle = hull.middle();
            let mut standing: Vec<(f32, usize)> = Vec::with_capacity(left.len());
            left.retain(|&index| {
                let out = hull.outside(corners[index]);
                if out > aim {
                    standing.push((out, index));
                }
                out > aim
            });
            let furthest = standing.into_iter().max_by(|a, b| {
                if (a.0 - b.0).abs() <= OUT_AS_FAR {
                    let from_middle = |index: usize| (corners[index] - middle).norm();
                    from_middle(a.1).total_cmp(&from_middle(b.1))
                } else {
                    a.0.total_cmp(&b.0)
                }
            });
            let Some((out, index)) = furthest else {
                break;
            };
            let mut wider = hull.at.clone();
            wider.push(corners[index]);
            match Self::of(&wider) {
                Some(next)
                    if next.at.len() <= limit && next.outside(corners[index]) < 0.5 * out =>
                {
                    // A hull that let a corner go may no longer hold all it did.
                    if next.at.len() < wider.len() {
                        left = (0..corners.len()).filter(|&k| !passed_over[k]).collect();
                    }
                    hull = next;
                }
                _ => {
                    passed_over[index] = true;
                    left.retain(|&other| other != index);
                }
            }
        }
        let left_out = corners
            .iter()
            .map(|&corner| hull.outside(corner))
            .fold(0.0, f32::max);
        Some((hull, left_out))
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
    /// is returned with it, each flat side one face however many of its
    /// triangles it takes. `None` if it has more corners than a collider's
    /// hull may, lies so that the box round it is too thin for one, or has a
    /// flat side whose triangles do not outline one face.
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
        let faces = merge_coplanar(&local, faces);
        if coplanar_neighbours(
            faces
                .iter()
                .map(|f| (f.vertex_indices.as_slice(), f.normal)),
        ) {
            return None;
        }
        Some((
            Translation3::from(middle).into(),
            ConvexHull::new(local, faces),
        ))
    }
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
/// over the sphere, and four as far flung as a quick search finds, each
/// once: corners of a hull close to theirs, that enclose a volume if the
/// points do, however few the directions and however low the points' one
/// peak.
pub(super) fn extremes(points: &[Vector3<f32>], count: usize) -> Vec<Vector3<f32>> {
    if points.is_empty() {
        return Vec::new();
    }
    let furthest_by = |score: &dyn Fn(Vector3<f32>) -> f32| {
        (0..points.len())
            .max_by(|&a, &b| score(points[a]).total_cmp(&score(points[b])))
            .expect("there are points")
    };
    let mut furthest: Vec<usize> = directions(count)
        .map(|direction| furthest_by(&|p| p.dot(&direction)))
        .collect();
    // One end, the point furthest from it, the one furthest from the line
    // through those, and the one furthest from the plane through all three.
    let a = furthest_by(&|p| -p.x);
    let b = furthest_by(&|p| (p - points[a]).norm_squared());
    let line = points[b] - points[a];
    let c = furthest_by(&|p| (p - points[a]).cross(&line).norm_squared());
    let normal = line.cross(&(points[c] - points[a]));
    let d = furthest_by(&|p| normal.dot(&(p - points[a])).abs());
    furthest.extend([a, b, c, d]);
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
        assert_eq!(hull.faces.len(), 6, "a face to each side of the cube");
    }

    #[test]
    fn points_in_a_plane_or_a_sheet_too_thin_are_no_collider() {
        let flat = box_corners(Vector3::new(1.0, 0.0, 1.0));
        assert!(Corners::of(&flat).is_none());
        let sheet = box_corners(Vector3::new(1.0, 0.001, 1.0));
        assert!(Corners::of(&sheet).and_then(|c| c.collider()).is_none());
    }

    #[test]
    fn a_sheet_too_thin_is_no_collider_whichever_way_it_lies() {
        // Four corners of a sheet that lies at a slant: the box round it is
        // thick every way, and a collider's hull, given it, winds a face by
        // rounding and refuses its own edges.
        let slant = [
            Vector3::new(3.982_027_8, -0.048_160_076, 1.552_943),
            Vector3::new(2.241_389_3, 0.417_348_74, -1.195_390_7),
            Vector3::new(1.569_078_7, 3.012_577_5, -0.330_011_67),
            Vector3::new(3.309_717_2, 2.547_068_6, 2.418_322),
        ];
        assert!(Corners::of(&slant).is_none());
    }

    #[test]
    fn the_extremes_of_a_low_pyramid_enclose_it_however_few_the_directions() {
        let mut points = vec![Vector3::new(0.0, 0.3, 0.0)];
        for (x, z) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            points.push(Vector3::new(x, 0.0, z));
        }
        // The four far-flung ones alone are three of its base and its
        // peak: half of it.
        let four = Corners::of(&extremes(&points, 0)).expect("a pyramid has a volume");
        assert!((four.volume() - 0.2).abs() < 1e-5, "{}", four.volume());
        // No direction of fourteen finds so low a peak; the four do.
        let hull = Corners::of(&extremes(&points, 14)).expect("a pyramid has a volume");
        assert!((hull.volume() - 0.4).abs() < 1e-5, "{}", hull.volume());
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
