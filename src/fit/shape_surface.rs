//! One of the engine's convex shapes in its own frame: how far outside it
//! a point is, and points over its surface.

use std::f32::consts::PI;

use nalgebra::{Point3, Vector3};

use super::collided::SurfacePoint;
use super::sampling::triangle_points;
use crate::collision::convex_hull::HullFace;
use crate::collision::triangle_closest::closest_on_triangle;
use crate::collision::ConvexHull;
use crate::collision::ConvexShape;
use crate::physics::ColliderShape;

/// How far outside `shape` the point `q` of its frame is, m; negative
/// inside. Exact outside; inside, the depth under the nearest face.
pub(super) fn outside(shape: &ColliderShape, q: Point3<f32>) -> f32 {
    match shape {
        ColliderShape::Convex(ConvexShape::Sphere { radius }) => q.coords.norm() - radius,
        ColliderShape::Convex(ConvexShape::Capsule {
            half_height,
            radius,
        }) => {
            let reach = shaft_reach(*half_height, *radius);
            let on_axis = Point3::new(0.0, q.y.clamp(-reach, reach), 0.0);
            (q - on_axis).norm() - radius
        }
        ColliderShape::Convex(ConvexShape::Box { half_extents }) => {
            let past = q.coords.abs() - half_extents;
            past.sup(&Vector3::zeros()).norm() + past.max().min(0.0)
        }
        ColliderShape::Convex(ConvexShape::Hull { hull }) => outside_hull(hull, q.coords),
        ColliderShape::Surface(_) => {
            unreachable!("the fit gauge reads convex shapes: no triangle surface is gauged")
        }
    }
}

/// Appends points over `shape`'s surface, in its frame, no more than about
/// `spacing` apart, its corners and its ends among them.
pub(super) fn surface(shape: &ColliderShape, spacing: f32, out: &mut Vec<SurfacePoint>) {
    match shape {
        ColliderShape::Convex(ConvexShape::Sphere { radius }) => {
            ball_points(*radius, 0.0, spacing, out)
        }
        ColliderShape::Convex(ConvexShape::Capsule {
            half_height,
            radius,
        }) => {
            let reach = shaft_reach(*half_height, *radius);
            ball_points(*radius, reach, spacing, out);
            shaft_points(*radius, reach, spacing, out);
        }
        ColliderShape::Convex(ConvexShape::Box { half_extents }) => {
            box_points(*half_extents, spacing, out)
        }
        ColliderShape::Convex(ConvexShape::Hull { hull }) => hull_points(hull, spacing, out),
        ColliderShape::Surface(_) => {
            unreachable!("the fit gauge reads convex shapes: no triangle surface is gauged")
        }
    }
}

/// How far a capsule's shaft runs each way from its middle. A capsule made
/// shorter than it is wide has an end past each end of its shaft, and the
/// engine collides it as the longer capsule that makes
/// ([`Capsule::segment_endpoints`](crate::collision::capsule::Capsule::segment_endpoints)).
fn shaft_reach(half_height: f32, radius: f32) -> f32 {
    (half_height - radius).abs()
}

/// How far behind a face's plane, through its first corner, a point may
/// stand and still have its distance from the face taken, m: more than a
/// face strays from flat. A face merged from triangles within 0.25° of one
/// plane strays by under a centimetre across two metres, so a point on the
/// hull there can stand a little behind it. Taking a face too many costs
/// only time.
const BEHIND_A_FACE: f32 = 0.01;

/// How far outside `hull` the point `q` is: outside, how far from the
/// nearest point of its surface; inside, how deep under the face it is
/// least deep under.
///
/// A face is flat only to within rounding, or to within what
/// [`merge_coplanar`](crate::collision::coplanar_faces::merge_coplanar) took
/// for one plane, so outside, the surface is taken as each face's fan of
/// triangles from its first corner, and the nearest point of it is on a
/// face `q` stands in front of, or no more than [`BEHIND_A_FACE`] behind.
fn outside_hull(hull: &ConvexHull, q: Vector3<f32>) -> f32 {
    let height =
        |face: &HullFace| (q - hull.vertices[face.vertex_indices[0] as usize]).dot(&face.normal);
    let highest = hull.faces.iter().map(height).fold(f32::MIN, f32::max);
    if highest <= 0.0 {
        return highest;
    }
    // No point of a face lies further than BEHIND_A_FACE from its plane, so
    // none is nearer `q` than its height less that.
    let mut nearest = f32::INFINITY;
    for face in &hull.faces {
        let above = height(face);
        if above <= -BEHIND_A_FACE || above - BEHIND_A_FACE >= nearest {
            continue;
        }
        for corners in fan(hull, face) {
            let on = closest_on_triangle(Point3::from(q), corners).point(corners);
            nearest = nearest.min((q - on.coords).norm());
        }
    }
    nearest
}

/// A face as the triangles fanned from its first corner.
fn fan<'a>(
    hull: &'a ConvexHull,
    face: &'a HullFace,
) -> impl Iterator<Item = [Point3<f32>; 3]> + 'a {
    let corner = |i: usize| Point3::from(hull.vertices[face.vertex_indices[i] as usize]);
    (1..face.vertex_indices.len().saturating_sub(1))
        .map(move |i| [corner(0), corner(i), corner(i + 1)])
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
        for triangle in fan(hull, face) {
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

    use super::super::hull::Corners;
    use super::*;
    use crate::collision::convex_hull::cube_hull;

    fn every_shape() -> Vec<ColliderShape> {
        vec![
            ColliderShape::Convex(ConvexShape::Sphere { radius: 0.4 }),
            ColliderShape::Convex(ConvexShape::Capsule {
                half_height: 0.9,
                radius: 0.3,
            }),
            ColliderShape::Convex(ConvexShape::Box {
                half_extents: Vector3::new(0.3, 0.5, 0.7),
            }),
            // A pane, thinner than a hull may be.
            ColliderShape::Convex(ConvexShape::Box {
                half_extents: Vector3::new(1.2, 0.8, 0.0075),
            }),
            ColliderShape::Convex(ConvexShape::Hull {
                hull: Arc::new(cube_hull(Vector3::new(0.3, 0.5, 0.7))),
            }),
        ]
    }

    /// A tile of an outcrop's shell, fitted: several of its sides were
    /// triangles folded by a tenth of a degree or so, made one face flat
    /// only to a millimetre. Every point of its true surface is on it, and
    /// a point a little off it is that far out, to within how far a face
    /// strays from flat.
    #[test]
    fn a_point_by_a_face_flat_only_to_a_millimetre_is_as_far_out_as_it_is() {
        let tile: [[f32; 3]; 15] = [
            [-0.18112034, 0.041501135, 0.08033031],
            [-0.10254389, 0.16643783, 0.004219353],
            [-0.14411944, 0.13168743, 0.012837052],
            [-0.057670295, 0.0073554814, 0.19337887],
            [-0.17782807, 0.026198775, 0.097873926],
            [0.0055957437, -0.1924867, -0.058193088],
            [0.062027097, -0.10036227, -0.1548115],
            [0.23093188, -0.09344593, -0.06533915],
            [0.11239785, -0.07679629, -0.1584186],
            [0.044820964, 0.16520754, 0.09926134],
            [0.11557984, -0.2163986, 0.04009372],
            [-0.022299469, 0.1472219, 0.007291138],
            [0.15264827, -0.0067171752, -0.0473153],
            [-0.0464105, 0.17435756, 0.03195399],
            [0.007990658, -0.17376113, -0.08316314],
        ];
        let points: Vec<Vector3<f32>> = tile
            .iter()
            .map(|&[x, y, z]| Vector3::new(x, y, z))
            .collect();
        let corners = Corners::of(&points).expect("a tile");
        let (frame, hull) = corners.collider().expect("a tile is a collider");
        assert!(
            hull.faces.len() < corners.faces.len(),
            "some folds are merged away"
        );
        for &[a, b, c] in &corners.faces {
            let [a, b, c] = [a, b, c].map(|k| corners.at[k] - frame.translation.vector);
            let normal = (b - a).cross(&(c - a)).normalize();
            for on in [(a + b + c) / 3.0, (a + b) / 2.0, (4.0 * a + b + c) / 6.0] {
                for off in [0.0, 0.002] {
                    let out = outside_hull(&hull, on + normal * off);
                    assert!((out - off).abs() < 0.002, "{out} {off} off at {on:?}");
                }
            }
        }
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
        let as_box = ColliderShape::Convex(ConvexShape::Box { half_extents });
        let as_hull = ColliderShape::Convex(ConvexShape::Hull {
            hull: Arc::new(cube_hull(half_extents)),
        });
        for i in 0..500 {
            let turn = i as f32 * 2.4;
            let q = Point3::new(turn.cos(), (turn * 0.37).sin(), (turn * 0.61).cos())
                * (0.2 + 0.003 * i as f32);
            let (boxed, hulled) = (outside(&as_box, q), outside(&as_hull, q));
            assert!((boxed - hulled).abs() < 1e-5, "{q:?}: {boxed} vs {hulled}");
        }
    }
}
