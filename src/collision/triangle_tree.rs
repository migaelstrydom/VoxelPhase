//! Triangles in a tree of boxes: how far a point lies from the nearest,
//! and how many a ray crosses.
//!
//! Each fork halves its triangles along the longest side of the box round
//! their middles, so a query far from the mesh costs no more than one
//! near it: it turns away from every box that cannot hold anything nearer
//! than what it has found.

use nalgebra::{Point3, Vector3};

use super::ray_triangle::ray_triangle;
use super::sphere_triangle::closest_point_on_triangle;
use super::triangle::Triangle;
use super::AABB;

/// The most triangles a leaf holds.
const LEAF: usize = 4;

/// Triangles in a tree of boxes.
pub struct TriangleTree {
    /// In leaf order: each leaf's lie together.
    triangles: Vec<Triangle>,
    /// The root first; empty for no triangles.
    nodes: Vec<Node>,
}

struct Node {
    bounds: AABB,
    kind: Kind,
}

enum Kind {
    /// `count` triangles from `first`.
    Leaf { first: usize, count: usize },
    /// Two nodes, by index.
    Fork { children: [usize; 2] },
}

impl TriangleTree {
    pub fn new(mut triangles: Vec<Triangle>) -> Self {
        let mut nodes = Vec::new();
        if !triangles.is_empty() {
            grow(&mut triangles, 0, &mut nodes);
        }
        Self { triangles, nodes }
    }

    /// The triangles, in the tree's order.
    pub fn triangles(&self) -> &[Triangle] {
        &self.triangles
    }

    /// How far `point` lies from the nearest triangle; infinitely far from
    /// none. A caller that does not care how near anything nearer than
    /// `enough` is gets the first such distance found.
    pub fn distance(&self, point: Point3<f32>, enough: f32) -> f32 {
        let mut nearest = f32::INFINITY;
        let mut pending = Vec::with_capacity(64);
        pending.extend((!self.nodes.is_empty()).then_some((0usize, 0.0f32)));
        while let Some((index, least)) = pending.pop() {
            if least >= nearest {
                continue;
            }
            match self.nodes[index].kind {
                Kind::Leaf { first, count } => {
                    for triangle in &self.triangles[first..first + count] {
                        let closest = closest_point_on_triangle(point, triangle);
                        nearest = nearest.min((closest - point).norm());
                    }
                    if nearest <= enough {
                        return nearest;
                    }
                }
                Kind::Fork { children } => {
                    let [a, b] = children.map(|child| {
                        let bounds = &self.nodes[child].bounds;
                        (child, (bounds.closest_point(point) - point).norm())
                    });
                    // The nearer box last, so it is looked in first.
                    pending.extend(if a.1 < b.1 { [b, a] } else { [a, b] });
                }
            }
        }
        nearest
    }

    /// How many of the triangles a ray from `origin` along `direction`
    /// crosses, from either side.
    pub fn crossings(&self, origin: Point3<f32>, direction: Vector3<f32>) -> usize {
        let inverse = direction.map(|d| 1.0 / d);
        let mut crossed = 0;
        let mut pending = Vec::with_capacity(64);
        pending.extend((!self.nodes.is_empty()).then_some(0usize));
        while let Some(index) = pending.pop() {
            let node = &self.nodes[index];
            if !node.bounds.intersects_ray(origin, inverse, f32::INFINITY) {
                continue;
            }
            match node.kind {
                Kind::Leaf { first, count } => {
                    crossed += self.triangles[first..first + count]
                        .iter()
                        .filter(|triangle| {
                            ray_triangle(origin, direction, triangle, f32::INFINITY).is_some()
                        })
                        .count();
                }
                Kind::Fork { children } => pending.extend(children),
            }
        }
        crossed
    }
}

/// Appends the node over `triangles`, which start at `first` in the whole
/// list, and every node under it, sorting `triangles` into leaf order.
/// Returns its index.
fn grow(triangles: &mut [Triangle], first: usize, nodes: &mut Vec<Node>) -> usize {
    let bounds = triangles
        .iter()
        .map(Triangle::aabb)
        .reduce(|a, b| AABB::new(a.min.inf(&b.min), a.max.sup(&b.max)))
        .expect("a node holds triangles");
    let index = nodes.len();
    nodes.push(Node {
        bounds,
        kind: Kind::Leaf {
            first,
            count: triangles.len(),
        },
    });
    if triangles.len() > LEAF {
        let middle = |t: &Triangle| (t.v0.coords + t.v1.coords + t.v2.coords) / 3.0;
        let (low, high) = triangles.iter().map(middle).fold(
            (Vector3::repeat(f32::MAX), Vector3::repeat(f32::MIN)),
            |(low, high), at| (low.inf(&at), high.sup(&at)),
        );
        let axis = (high - low).imax();
        let half = triangles.len() / 2;
        triangles.select_nth_unstable_by(half, |a, b| middle(a)[axis].total_cmp(&middle(b)[axis]));
        let (left, right) = triangles.split_at_mut(half);
        let children = [grow(left, first, nodes), grow(right, first + half, nodes)];
        nodes[index].kind = Kind::Fork { children };
    }
    index
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A unit cube's faces, each `cuts` by `cuts` squares of two triangles,
    /// its low corner at the origin.
    fn cube(cuts: usize) -> Vec<Triangle> {
        let mut triangles = Vec::new();
        let step = 1.0 / cuts as f32;
        for axis in 0..3 {
            for side in [0.0, 1.0] {
                let at = |u: usize, v: usize| {
                    let mut p = Point3::origin();
                    p[axis] = side;
                    p[(axis + 1) % 3] = u as f32 * step;
                    p[(axis + 2) % 3] = v as f32 * step;
                    p
                };
                for u in 0..cuts {
                    for v in 0..cuts {
                        let [a, b, c, d] = [at(u, v), at(u + 1, v), at(u + 1, v + 1), at(u, v + 1)];
                        triangles.extend([Triangle::new(a, b, c), Triangle::new(a, c, d)]);
                    }
                }
            }
        }
        triangles
    }

    const SKEW: [f32; 3] = [0.53, 0.71, 0.46];

    #[test]
    fn a_ray_from_inside_a_cube_crosses_it_once() {
        let tree = TriangleTree::new(cube(8));
        let within = Point3::new(0.3, 0.4, 0.6);
        assert_eq!(tree.crossings(within, Vector3::from(SKEW)), 1);
        assert_eq!(tree.crossings(within, -Vector3::from(SKEW)), 1);
    }

    #[test]
    fn a_ray_from_outside_crosses_a_cube_twice_or_misses_it() {
        let tree = TriangleTree::new(cube(8));
        let before = Point3::new(-0.2, -0.3, -0.1);
        assert_eq!(tree.crossings(before, Vector3::from(SKEW)), 2);
        assert_eq!(tree.crossings(before, -Vector3::from(SKEW)), 0);
        assert_eq!(
            tree.crossings(Point3::new(5.0, 0.5, 0.5), Vector3::from(SKEW)),
            0
        );
    }

    #[test]
    fn a_point_is_as_far_from_a_cube_as_from_its_nearest_face() {
        let tree = TriangleTree::new(cube(8));
        let far = tree.distance(Point3::new(0.5, 40.75, 0.5), 0.0);
        assert!((far - 39.75).abs() < 1e-4, "{far}");
        let within = tree.distance(Point3::new(0.5, 0.9, 0.5), 0.0);
        assert!((within - 0.1).abs() < 1e-6, "{within}");
        let off_a_corner = tree.distance(Point3::new(1.3, 1.4, 0.5), 0.0);
        assert!((off_a_corner - 0.5).abs() < 1e-6, "{off_a_corner}");
    }

    #[test]
    fn nothing_nearer_than_enough_is_sought() {
        let tree = TriangleTree::new(cube(8));
        let near = tree.distance(Point3::new(0.5, 1.2, 0.5), 5.0);
        assert!((0.2 - 1e-6..=5.0).contains(&near), "{near}");
    }

    #[test]
    fn a_point_is_infinitely_far_from_no_triangles() {
        let tree = TriangleTree::new(Vec::new());
        assert_eq!(tree.distance(Point3::origin(), 0.0), f32::INFINITY);
        assert_eq!(tree.crossings(Point3::origin(), Vector3::from(SKEW)), 0);
    }
}
