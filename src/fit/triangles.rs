//! A closed triangle mesh as a solid: a mesh that collides, or what is
//! drawn.

use nalgebra::{Point3, Vector3};
use rustc_hash::FxHashMap;

use super::collided::{Collided, SurfacePoint};
use super::sampling::triangle_points;
use crate::collision::triangle_tree::TriangleTree;
use crate::collision::Triangle;

/// Corners nearer than this are one corner, m, when edges are matched.
const WELD: f32 = 1e-4;

/// The ways a point looks out to tell which side of the surface it is on:
/// skew to every axis, so a ray never runs along a face or an edge of
/// anything built square. The side is the one most of them see.
const SIGHT_LINES: [[f32; 3]; 3] = [
    [0.531, 0.713, 0.458],
    [-0.627, 0.391, 0.674],
    [0.412, -0.585, -0.699],
];

/// A closed triangle mesh as a solid, its triangles wound anticlockwise
/// seen from outside.
pub struct Triangles {
    tree: TriangleTree,
    open_edges: usize,
}

impl Triangles {
    /// The solid `triangles` enclose. Triangles with no area are dropped.
    pub fn new(triangles: Vec<Triangle>) -> Self {
        let triangles: Vec<Triangle> = triangles
            .into_iter()
            .filter(|t| t.normal_unnormalized().norm_squared() > 0.0)
            .collect();
        let open_edges = open_edges(&triangles);
        Self {
            tree: TriangleTree::new(triangles),
            open_edges,
        }
    }

    /// How many of its edges have no triangle on their other side: none,
    /// for a closed mesh. Inside and outside mean nothing near a hole.
    pub fn open_edges(&self) -> usize {
        self.open_edges
    }

    /// Its triangles.
    pub fn triangles(&self) -> &[Triangle] {
        self.tree.triangles()
    }

    /// The point of its surface nearest `p`; `None` if it has no surface.
    pub fn nearest(&self, p: Point3<f32>) -> Option<Point3<f32>> {
        self.tree.closest(p)
    }

    /// [`Collided::outside`], exact only where it is more than `enough`:
    /// anything nearer comes back as some distance no more than `enough`,
    /// found sooner.
    pub(super) fn outside_past(&self, p: Point3<f32>, enough: f32) -> f32 {
        let distance = self.tree.distance(p, enough);
        if distance > enough && self.holds(p) {
            -distance
        } else {
            distance
        }
    }

    /// Whether `p` is inside it.
    fn holds(&self, p: Point3<f32>) -> bool {
        let inside = SIGHT_LINES
            .iter()
            .filter(|&&line| self.tree.winding(p, Vector3::from(line)) > 0)
            .count();
        2 * inside > SIGHT_LINES.len()
    }
}

impl Collided for Triangles {
    fn outside(&self, p: Point3<f32>) -> f32 {
        self.outside_past(p, 0.0)
    }

    fn surface(&self, spacing: f32) -> Vec<SurfacePoint> {
        let mut points = Vec::new();
        for triangle in self.tree.triangles() {
            let corners = [triangle.v0, triangle.v1, triangle.v2];
            triangle_points(corners, triangle.normal(), spacing, &mut points);
        }
        points
    }
}

/// How many edges of `triangles` are not matched by one running the other
/// way along the same two corners.
fn open_edges(triangles: &[Triangle]) -> usize {
    let mut corners: FxHashMap<[i32; 3], u32> = FxHashMap::default();
    let mut corner = |p: Point3<f32>| {
        let key = [0, 1, 2].map(|i| (p[i] / WELD).round() as i32);
        let next = corners.len() as u32;
        *corners.entry(key).or_insert(next)
    };
    // Each edge between two corners, counted up one way and down the other.
    let mut edges: FxHashMap<(u32, u32), i32> = FxHashMap::default();
    for triangle in triangles {
        let ids = [triangle.v0, triangle.v1, triangle.v2].map(&mut corner);
        for i in 0..3 {
            let (from, to) = (ids[i], ids[(i + 1) % 3]);
            if from < to {
                *edges.entry((from, to)).or_default() += 1;
            } else if to < from {
                *edges.entry((to, from)).or_default() -= 1;
            }
        }
    }
    edges
        .values()
        .map(|count| count.unsigned_abs() as usize)
        .sum()
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// The twelve triangles of the box from `low` to `high`.
    pub fn box_triangles(low: Point3<f32>, high: Point3<f32>) -> Vec<Triangle> {
        let corner = |i: usize| {
            Point3::new(
                if i & 1 == 0 { low.x } else { high.x },
                if i & 2 == 0 { low.y } else { high.y },
                if i & 4 == 0 { low.z } else { high.z },
            )
        };
        let quads = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        quads
            .iter()
            .flat_map(|quad| {
                let [a, b, c, d] = quad.map(corner);
                [Triangle::new(a, b, c), Triangle::new(a, c, d)]
            })
            .collect()
    }

    fn unit_box() -> Triangles {
        Triangles::new(box_triangles(Point3::origin(), Point3::new(1.0, 1.0, 1.0)))
    }

    #[test]
    fn a_box_faces_outward_and_is_closed() {
        let solid = unit_box();
        assert_eq!(solid.open_edges(), 0);
        for point in solid.surface(0.5) {
            let out = solid.outside(point.at + point.normal * 0.1);
            assert!((out - 0.1).abs() < 1e-5, "{out} at {:?}", point.at);
        }
    }

    #[test]
    fn a_point_is_outside_a_box_by_its_distance_and_inside_by_its_depth() {
        let solid = unit_box();
        let above = solid.outside(Point3::new(0.5, 1.25, 0.5));
        assert!((above - 0.25).abs() < 1e-6, "{above}");
        let off_a_corner = solid.outside(Point3::new(1.3, 1.4, 0.5));
        assert!((off_a_corner - 0.5).abs() < 1e-6, "{off_a_corner}");
        let within = solid.outside(Point3::new(0.5, 0.8, 0.5));
        assert!((within + 0.2).abs() < 1e-6, "{within}");
    }

    #[test]
    fn a_box_missing_a_face_has_four_open_edges() {
        let mut triangles = box_triangles(Point3::origin(), Point3::new(1.0, 1.0, 1.0));
        triangles.truncate(10);
        assert_eq!(Triangles::new(triangles).open_edges(), 4);
    }

    #[test]
    fn where_two_lumps_overlap_is_inside_them() {
        let mut triangles = box_triangles(Point3::origin(), Point3::new(1.0, 1.0, 1.0));
        triangles.extend(box_triangles(
            Point3::new(0.6, 0.0, 0.0),
            Point3::new(1.6, 1.0, 1.0),
        ));
        let solid = Triangles::new(triangles);
        let in_both = solid.outside(Point3::new(0.8, 0.5, 0.5));
        assert!((in_both + 0.2).abs() < 1e-6, "{in_both}");
        assert!(solid.outside(Point3::new(0.3, 0.5, 0.5)) < 0.0);
        assert!(solid.outside(Point3::new(1.8, 0.5, 0.5)) > 0.0);
    }

    #[test]
    fn two_lumps_are_one_solid() {
        let mut triangles = box_triangles(Point3::origin(), Point3::new(1.0, 1.0, 1.0));
        triangles.extend(box_triangles(
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(3.0, 1.0, 1.0),
        ));
        let solid = Triangles::new(triangles);
        assert_eq!(solid.open_edges(), 0);
        let between = solid.outside(Point3::new(1.5, 0.5, 0.5));
        assert!((between - 0.5).abs() < 1e-6, "{between}");
        assert!(solid.outside(Point3::new(2.5, 0.5, 0.5)) < 0.0);
    }
}
