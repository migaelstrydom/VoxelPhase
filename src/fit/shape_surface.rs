//! One of the engine's convex shapes in its own frame: how far outside it
//! a point is, and points over its surface.

use std::f32::consts::PI;

use nalgebra::{Point3, Vector3};

use super::collided::SurfacePoint;
use super::sampling::triangle_points;
use crate::collision::convex_hull::HullFace;
use crate::collision::segment::closest_point_on_segment;
use crate::collision::ConvexHull;
use crate::physics::ColliderShape;

/// How far outside `shape` the point `q` of its frame is, m; negative
/// inside. Exact outside; inside, the depth under the nearest face.
pub(super) fn outside(shape: &ColliderShape, q: Point3<f32>) -> f32 {
    match shape {
        ColliderShape::Sphere { radius } => q.coords.norm() - radius,
        ColliderShape::Capsule {
            half_height,
            radius,
        } => {
            let reach = shaft_reach(*half_height, *radius);
            let on_axis = Point3::new(0.0, q.y.clamp(-reach, reach), 0.0);
            (q - on_axis).norm() - radius
        }
        ColliderShape::Box { half_extents } => {
            let past = q.coords.abs() - half_extents;
            past.sup(&Vector3::zeros()).norm() + past.max().min(0.0)
        }
        ColliderShape::ConvexHull { hull } => outside_hull(hull, q.coords),
    }
}

/// Appends points over `shape`'s surface, in its frame, no more than about
/// `spacing` apart, its corners and its ends among them.
pub(super) fn surface(shape: &ColliderShape, spacing: f32, out: &mut Vec<SurfacePoint>) {
    match shape {
        ColliderShape::Sphere { radius } => ball_points(*radius, 0.0, spacing, out),
        ColliderShape::Capsule {
            half_height,
            radius,
        } => {
            let reach = shaft_reach(*half_height, *radius);
            ball_points(*radius, reach, spacing, out);
            shaft_points(*radius, reach, spacing, out);
        }
        ColliderShape::Box { half_extents } => box_points(*half_extents, spacing, out),
        ColliderShape::ConvexHull { hull } => hull_points(hull, spacing, out),
    }
}

/// How far a capsule's shaft runs each way from its middle. A capsule made
/// shorter than it is wide has an end past each end of its shaft, and the
/// engine collides it as the longer capsule that makes
/// ([`Capsule::segment_endpoints`](crate::collision::capsule::Capsule::segment_endpoints)).
fn shaft_reach(half_height: f32, radius: f32) -> f32 {
    (half_height - radius).abs()
}

/// How far outside `hull` the point `q` is: outside, how far from the
/// nearest face that looks at it.
fn outside_hull(hull: &ConvexHull, q: Vector3<f32>) -> f32 {
    let mut highest = f32::MIN;
    let mut nearest = f32::INFINITY;
    for face in &hull.faces {
        let height = (q - hull.vertices[face.vertex_indices[0] as usize]).dot(&face.normal);
        highest = highest.max(height);
        if height > 0.0 {
            nearest = nearest.min(distance_to_face(hull, face, q, height));
        }
    }
    if highest <= 0.0 {
        highest
    } else {
        nearest
    }
}

/// How far `q`, `height` above `face`'s plane, is from the face: its
/// height if it is over the face, or else how far from the nearest of the
/// edges it is beyond.
fn distance_to_face(hull: &ConvexHull, face: &HullFace, q: Vector3<f32>, height: f32) -> f32 {
    let corners = &face.vertex_indices;
    let mut beyond = f32::INFINITY;
    for (i, &from) in corners.iter().enumerate() {
        let a = hull.vertices[from as usize];
        let b = hull.vertices[corners[(i + 1) % corners.len()] as usize];
        let inward = face.normal.cross(&(b - a));
        if (q - a).dot(&inward) < 0.0 {
            let on_edge = closest_point_on_segment(q.into(), a.into(), b.into());
            beyond = beyond.min((q - on_edge.coords).norm());
        }
    }
    if beyond.is_finite() {
        beyond
    } else {
        height
    }
}

/// Points over a box's six faces. Not by way of a hull: a pane is thinner
/// than a hull may be.
fn box_points(half_extents: Vector3<f32>, spacing: f32, out: &mut Vec<SurfacePoint>) {
    for axis in 0..3 {
        let (across, along) = ((axis + 1) % 3, (axis + 2) % 3);
        for side in [-1.0, 1.0] {
            let corner = |u: f32, v: f32| {
                let mut at = Point3::origin();
                at[axis] = side * half_extents[axis];
                at[across] = u * half_extents[across];
                at[along] = v * half_extents[along];
                at
            };
            let mut normal = Vector3::zeros();
            normal[axis] = side;
            let [a, b, c, d] = [
                corner(-1.0, -1.0),
                corner(1.0, -1.0),
                corner(1.0, 1.0),
                corner(-1.0, 1.0),
            ];
            triangle_points([a, b, c], normal, spacing, out);
            triangle_points([a, c, d], normal, spacing, out);
        }
    }
}

/// Points over a hull's faces, each face fanned into triangles.
fn hull_points(hull: &ConvexHull, spacing: f32, out: &mut Vec<SurfacePoint>) {
    for face in &hull.faces {
        let corner = |i: usize| Point3::from(hull.vertices[face.vertex_indices[i] as usize]);
        for i in 1..face.vertex_indices.len().saturating_sub(1) {
            let triangle = [corner(0), corner(i), corner(i + 1)];
            triangle_points(triangle, face.normal, spacing, out);
        }
    }
}

/// Points over a ball of `radius`, spiralled from pole to pole, its upper
/// half lifted by `lift` along `+Y` and its lower half dropped by it: a
/// sphere, or a capsule's two ends.
fn ball_points(radius: f32, lift: f32, spacing: f32, out: &mut Vec<SurfacePoint>) {
    let golden_angle = PI * (3.0 - 5.0f32.sqrt());
    let count = ((4.0 * PI * radius * radius) / (spacing * spacing))
        .ceil()
        .max(12.0) as usize;
    let mut push = |normal: Vector3<f32>| {
        let end = Vector3::y() * lift.copysign(normal.y);
        out.push(SurfacePoint {
            at: Point3::from(normal * radius + end),
            normal,
        });
    };
    push(Vector3::y());
    push(-Vector3::y());
    for i in 0..count {
        let y = 1.0 - 2.0 * (i as f32 + 0.5) / count as f32;
        let ring = (1.0 - y * y).sqrt();
        let turn = i as f32 * golden_angle;
        push(Vector3::new(ring * turn.cos(), y, ring * turn.sin()));
    }
}

/// Points over a capsule's shaft: rings of `radius` from `-reach` to
/// `reach` along `Y`.
fn shaft_points(radius: f32, reach: f32, spacing: f32, out: &mut Vec<SurfacePoint>) {
    let rings = (2.0 * reach / spacing).ceil().max(1.0) as usize;
    let around = (2.0 * PI * radius / spacing).ceil().max(8.0) as usize;
    for ring in 0..=rings {
        let y = -reach + 2.0 * reach * ring as f32 / rings as f32;
        for step in 0..around {
            let turn = 2.0 * PI * step as f32 / around as f32;
            let normal = Vector3::new(turn.cos(), 0.0, turn.sin());
            out.push(SurfacePoint {
                at: Point3::from(normal * radius + Vector3::y() * y),
                normal,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::collision::convex_hull::cube_hull;

    fn every_shape() -> Vec<ColliderShape> {
        vec![
            ColliderShape::Sphere { radius: 0.4 },
            ColliderShape::Capsule {
                half_height: 0.9,
                radius: 0.3,
            },
            ColliderShape::Box {
                half_extents: Vector3::new(0.3, 0.5, 0.7),
            },
            // A pane, thinner than a hull may be.
            ColliderShape::Box {
                half_extents: Vector3::new(1.2, 0.8, 0.0075),
            },
            ColliderShape::ConvexHull {
                hull: Arc::new(cube_hull(Vector3::new(0.3, 0.5, 0.7))),
            },
        ]
    }

    #[test]
    fn every_surface_point_lies_on_its_shape_and_faces_out_of_it() {
        for shape in every_shape() {
            let mut points = Vec::new();
            surface(&shape, 0.1, &mut points);
            assert!(points.len() > 20, "{shape:?}");
            for point in points {
                let on = outside(&shape, point.at);
                assert!(on.abs() < 1e-5, "{shape:?}: {on} at {:?}", point.at);
                let off = outside(&shape, point.at + point.normal * 0.05);
                assert!((off - 0.05).abs() < 1e-5, "{shape:?}: {off}");
            }
        }
    }

    #[test]
    fn a_hull_measures_as_the_box_it_is() {
        let half_extents = Vector3::new(0.3, 0.5, 0.7);
        let as_box = ColliderShape::Box { half_extents };
        let as_hull = ColliderShape::ConvexHull {
            hull: Arc::new(cube_hull(half_extents)),
        };
        for i in 0..500 {
            let turn = i as f32 * 2.4;
            let q = Point3::new(turn.cos(), (turn * 0.37).sin(), (turn * 0.61).cos())
                * (0.2 + 0.003 * i as f32);
            let (boxed, hulled) = (outside(&as_box, q), outside(&as_hull, q));
            assert!((boxed - hulled).abs() < 1e-5, "{q:?}: {boxed} vs {hulled}");
        }
    }
}
