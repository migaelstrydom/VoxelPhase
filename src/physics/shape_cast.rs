//! Where one convex shape, moving along a straight line, first touches another
//! collider's shape or a triangle.
//!
//! A sphere is cast in closed form wherever its touch can be solved outright;
//! every other shape marches by GJK.

use nalgebra::{Point3, Vector3};
use smallvec::SmallVec;

use crate::collision::continuous::{
    gjk_raycast, swept_sphere_capsule, swept_sphere_sphere, swept_sphere_triangle, GjkRaycastHit,
    SweptContact,
};
use crate::collision::convex_hull::ConvexHull;
use crate::collision::segment::closest_point_on_segment;
use crate::collision::shape_view::ShapeView;
use crate::collision::{ConvexShape, Triangle, AABB};

use super::collider_bounds::BOUNDS_MARGIN;
use super::collider_shape::ColliderShape;

/// How much further than the first touch, in metres, another touch still
/// counts as the same one: a sphere arriving on an edge meets both faces
/// beside it at once, give or take rounding.
const SAME_TOUCH: f32 = 1.0e-4;

/// Bounds of the whole straight path `view` takes along `travel`.
pub(super) fn swept_bounds(view: &ShapeView, travel: Vector3<f32>) -> AABB {
    let here = view.query_aabb(BOUNDS_MARGIN);
    let there = AABB::new(here.min + travel, here.max + travel);
    here.merged(&there)
}

/// A touch, and the face it was made on.
pub(super) struct FaceHit {
    pub hit: GjkRaycastHit,
    /// Outward normal of the face touched; the touch's own normal where the
    /// obstacle has no faces to name (a sphere, a capsule's round).
    pub face_normal: Vector3<f32>,
}

impl FaceHit {
    /// A touch whose own normal is the face's.
    fn on_face(hit: GjkRaycastHit) -> Self {
        let face_normal = hit.normal;
        Self { hit, face_normal }
    }

    /// A sphere's touch on a face whose outward normal is `face_normal`.
    fn by_sphere(touch: SweptContact, face_normal: Vector3<f32>) -> Self {
        Self {
            hit: GjkRaycastHit {
                t: touch.t,
                normal: touch.normal,
                point: touch.point,
            },
            face_normal,
        }
    }
}

/// Where `view`, translated by `travel`, first touches `triangle`, coming at
/// it from in front.
///
/// Only a face approached from in front can stop a shape: one met from behind
/// is the far side of a surface the shape is already inside, and stopping
/// there would hide the burial rather than report it.
///
/// A sphere is cast in closed form: against the triangle's face, edges and
/// corners. GJK's witness for a sphere arriving on an edge shared by two
/// coplanar triangles is unreliable — its normal can lean tens of degrees off
/// the face — and a caller resting something on the hit reads the plane that
/// normal names.
pub(super) fn cast_against_triangle(
    view: &ShapeView,
    triangle: &Triangle,
    travel: Vector3<f32>,
) -> Option<FaceHit> {
    if triangle.normal_unnormalized().dot(&travel) >= 0.0 {
        return None;
    }
    match view.shape {
        ColliderShape::Convex(ConvexShape::Sphere { radius }) => {
            swept_sphere_triangle(view.center, view.center + travel, *radius, triangle)
                .map(|touch| FaceHit::by_sphere(touch, triangle.normal()))
        }
        _ => gjk_raycast(view, triangle, travel, Vector3::zeros()).map(FaceHit::on_face),
    }
}

/// Where `view`, translated by `travel`, first touches the collider
/// `obstacle`.
///
/// A sphere is cast in closed form against a sphere, and against the faces
/// of a box or a hull (their edges and corners with them), for the reason it
/// is against a triangle: GJK's normal for a sphere arriving on a body's edge
/// leans off the true one, by over ten degrees on a box's top edge, and can
/// point into the body. Against a triangle surface every shape is cast as it
/// is against terrain, triangle by triangle.
pub(super) fn cast_against_collider(
    view: &ShapeView,
    obstacle: &ShapeView,
    travel: Vector3<f32>,
) -> Option<FaceHit> {
    let start = view.center;
    let end = start + travel;
    match (view.shape, obstacle.shape) {
        (_, ColliderShape::Surface(surface)) => {
            let triangles = surface
                .triangles()
                .triangles_near(&swept_bounds(view, travel), &obstacle.pose());
            first_of(
                travel,
                triangles.filter_map(|triangle| cast_against_triangle(view, &triangle, travel)),
            )
        }
        (
            ColliderShape::Convex(ConvexShape::Sphere { radius }),
            ColliderShape::Convex(ConvexShape::Sphere { radius: other }),
        ) => {
            // Touching it already and moving away, the sphere passes out
            // unseen, as it does from a box's or a hull's faces.
            let apart = start - obstacle.center;
            if apart.norm() <= *radius + *other && apart.dot(&travel) >= 0.0 {
                return None;
            }
            let t = swept_sphere_sphere(
                start,
                end,
                *radius,
                obstacle.center,
                obstacle.center,
                *other,
            )?;
            let normal = (start + travel * t - obstacle.center)
                .try_normalize(1.0e-9)
                .unwrap_or_else(|| -travel.normalize());
            Some(FaceHit::on_face(GjkRaycastHit {
                t,
                normal,
                point: obstacle.center + normal * *other,
            }))
        }
        (
            ColliderShape::Convex(ConvexShape::Sphere { radius }),
            ColliderShape::Convex(ConvexShape::Box { half_extents }),
        ) => {
            let axes = [Vector3::x(), Vector3::y(), Vector3::z()].map(|a| obstacle.rotation * a);
            let faces = (0..3).flat_map(|i| {
                let (u, v) = (axes[(i + 1) % 3], axes[(i + 2) % 3]);
                let (hu, hv) = (half_extents[(i + 1) % 3], half_extents[(i + 2) % 3]);
                [1.0f32, -1.0].map(|sign| {
                    let normal = axes[i] * sign;
                    let centre = obstacle.center + normal * half_extents[i];
                    // Counter-clockwise seen from outside: u × v is the axis.
                    let (u, v) = (u * hu * sign, v * hv);
                    (
                        normal,
                        SmallVec::from_buf([
                            centre - u - v,
                            centre + u - v,
                            centre + u + v,
                            centre - u + v,
                        ]),
                    )
                })
            });
            sphere_against_faces(start, travel, *radius, faces)
        }
        (
            ColliderShape::Convex(ConvexShape::Sphere { radius }),
            ColliderShape::Convex(ConvexShape::Hull { hull }),
        ) => {
            if misses_grown_hull(start, travel, *radius, obstacle, hull) {
                return None;
            }
            sphere_against_hull(start, travel, *radius, obstacle, hull)
        }
        (
            ColliderShape::Convex(ConvexShape::Sphere { radius }),
            ColliderShape::Convex(ConvexShape::Capsule {
                half_height,
                radius: other,
            }),
        ) => {
            // Solved outright, as against a sphere: GJK's march ends in an
            // EPA expansion, which converges slowly on a round shape, and a
            // tree is limbs and crowns of capsules.
            let half_axis = obstacle.rotation * Vector3::y() * (half_height - other).max(0.0);
            let (a, b) = (obstacle.center - half_axis, obstacle.center + half_axis);
            let apart = start - closest_point_on_segment(start, a, b);
            if apart.norm() <= *radius + *other && apart.dot(&travel) >= 0.0 {
                return None;
            }
            let t = swept_sphere_capsule(start, end, *radius, a, b, *other)?;
            let at = start + travel * t;
            let axis_point = closest_point_on_segment(at, a, b);
            let normal = (at - axis_point)
                .try_normalize(1.0e-9)
                .unwrap_or_else(|| -travel.normalize());
            Some(FaceHit::on_face(GjkRaycastHit {
                t,
                normal,
                point: axis_point + normal * *other,
            }))
        }
        _ => gjk_raycast(view, obstacle, travel, Vector3::zeros()).map(FaceHit::on_face),
    }
}

/// A touch at the start, for a sphere whose centre is inside a box or a hull:
/// on the face nearest the centre.
pub(super) fn sphere_inside(view: &ShapeView, obstacle: &ShapeView) -> Option<FaceHit> {
    let ColliderShape::Convex(ConvexShape::Sphere { .. }) = view.shape else {
        return None;
    };
    let local = obstacle.rotation.inverse() * (view.center - obstacle.center);
    let (depth, local_normal) = match obstacle.shape {
        ColliderShape::Convex(ConvexShape::Box { half_extents }) => (0..3)
            .map(|i| {
                let sign = if local[i] >= 0.0 { 1.0 } else { -1.0 };
                (half_extents[i] - local[i].abs(), Vector3::ith(i, sign))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))?,
        ColliderShape::Convex(ConvexShape::Hull { hull }) => hull
            .faces
            .iter()
            .map(|face| {
                let on_face = hull.vertices[face.vertex_indices[0] as usize];
                ((on_face - local).dot(&face.normal), face.normal)
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))?,
        // Nothing starts inside a ball or a capsule here. Triangles have no
        // inside: a sphere behind a surface's passes out through them, as it
        // does through terrain's.
        ColliderShape::Convex(ConvexShape::Sphere { .. })
        | ColliderShape::Convex(ConvexShape::Capsule { .. })
        | ColliderShape::Surface(_) => return None,
    };
    if depth <= 0.0 {
        return None;
    }
    let normal = obstacle.rotation * local_normal;
    Some(FaceHit::on_face(GjkRaycastHit {
        t: 0.0,
        normal,
        point: view.center + normal * depth,
    }))
}

/// Slack on [`misses_grown_hull`]'s planes, m: rounding must never turn a
/// touch into a miss.
const GROWN_HULL_SLACK: f32 = 1.0e-4;

/// Whether a sphere of `radius` cast from `start` along `travel` surely
/// misses `hull`, standing as `obstacle`: its centre's path never enters the
/// hull with every face pushed out by the radius, which holds every place
/// the centre could touch from. A cast that only enters the hull's bounds,
/// most of those met, is turned away here, without testing a face.
fn misses_grown_hull(
    start: Point3<f32>,
    travel: Vector3<f32>,
    radius: f32,
    obstacle: &ShapeView,
    hull: &ConvexHull,
) -> bool {
    let inverse = obstacle.rotation.inverse();
    let from = inverse * (start - obstacle.center);
    let along = inverse * travel;
    let (mut enter, mut leave) = (0.0f32, 1.0f32);
    for face in &hull.faces {
        let on_face = hull.vertices[face.vertex_indices[0] as usize];
        let reach = face.normal.dot(&on_face) + radius + GROWN_HULL_SLACK;
        let height = face.normal.dot(&from) - reach;
        let closing = face.normal.dot(&along);
        if closing.abs() < f32::EPSILON {
            if height > 0.0 {
                return true;
            }
            continue;
        }
        let at = -height / closing;
        if closing < 0.0 {
            enter = enter.max(at);
        } else {
            leave = leave.min(at);
        }
        if enter > leave {
            return true;
        }
    }
    false
}

/// The share of `along` at which a point setting out `from` a ball's middle
/// first comes within `reach` of it; `None` if it never does.
fn reaches_ball(from: Vector3<f32>, along: Vector3<f32>, reach: f32) -> Option<f32> {
    let outside = from.norm_squared() - reach * reach;
    if outside <= 0.0 {
        return Some(0.0);
    }
    let (square, closing) = (along.norm_squared(), from.dot(&along));
    if closing >= 0.0 {
        return None;
    }
    let discriminant = closing * closing - square * outside;
    (discriminant >= 0.0).then(|| (-closing - discriminant.sqrt()) / square)
}

/// [`sphere_against_faces`] for `hull`, standing as `obstacle`, its faces
/// met in the order the sphere could first reach them: none can be touched
/// before the centre comes within the radius of its plane, so once that is
/// later than the touch found, no face left can come first, nor before it
/// comes within the radius of the ball round the face's corners; and a face
/// the centre is already that far behind, or whose ball it passes by, it
/// never reaches. A hull of a
/// hundred faces is met in two or three of them.
fn sphere_against_hull(
    start: Point3<f32>,
    travel: Vector3<f32>,
    radius: f32,
    obstacle: &ShapeView,
    hull: &ConvexHull,
) -> Option<FaceHit> {
    let end = start + travel;
    let inverse = obstacle.rotation.inverse();
    let from = inverse * (start - obstacle.center);
    let along = inverse * travel;
    let mut reachable: SmallVec<[(f32, usize, Vector3<f32>); 64]> = hull
        .faces
        .iter()
        .enumerate()
        .filter_map(|(index, face)| {
            let closing = face.normal.dot(&along);
            if closing >= 0.0 {
                return None;
            }
            let height = face
                .normal
                .dot(&(from - hull.vertices[face.vertex_indices[0] as usize]));
            // Further behind its plane than the radius and going deeper,
            // the sphere never comes near the face.
            if height < -radius {
                return None;
            }
            let by_plane = ((height - radius) / -closing).max(0.0);
            let (middle, spread) = hull.face_ball(index);
            let by_ball = reaches_ball(from - middle, along, radius + spread + GROWN_HULL_SLACK)?;
            let earliest = by_plane.max(by_ball);
            (earliest <= 1.0).then_some((earliest, index, obstacle.rotation * face.normal))
        })
        .collect();
    reachable.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut first = FirstTouch::new(travel);
    for (earliest, index, normal) in reachable {
        if first.settled_before(earliest) {
            break;
        }
        let corners: SmallVec<[Point3<f32>; 6]> = hull.faces[index]
            .vertex_indices
            .iter()
            .map(|&i| obstacle.center + obstacle.rotation * hull.vertices[i as usize])
            .collect();
        for i in 1..corners.len() - 1 {
            let triangle = Triangle::new(corners[0], corners[i], corners[i + 1]);
            if let Some(hit) = swept_sphere_triangle(start, end, radius, &triangle) {
                first.offer(FaceHit::by_sphere(hit, normal));
            }
        }
    }
    first.into_hit()
}

/// Where a sphere of `radius` cast from `start` along `travel` first touches
/// a convex body given as its faces (outward normal, corners counter-clockwise
/// from outside). Faces turned away from the travel cannot stop it.
fn sphere_against_faces(
    start: Point3<f32>,
    travel: Vector3<f32>,
    radius: f32,
    faces: impl Iterator<Item = (Vector3<f32>, SmallVec<[Point3<f32>; 4]>)>,
) -> Option<FaceHit> {
    let end = start + travel;
    let touches = faces
        .filter(|(normal, _)| normal.dot(&travel) < 0.0)
        .flat_map(|(normal, corners)| {
            (1..corners.len() - 1)
                .map(move |i| {
                    (
                        normal,
                        Triangle::new(corners[0], corners[i], corners[i + 1]),
                    )
                })
                .collect::<SmallVec<[(Vector3<f32>, Triangle); 4]>>()
        })
        .filter_map(|(normal, triangle)| {
            swept_sphere_triangle(start, end, radius, &triangle)
                .map(|hit| FaceHit::by_sphere(hit, normal))
        });
    first_of(travel, touches)
}

/// The first of `touches` made along `travel`, and the face it was made on.
fn first_of(travel: Vector3<f32>, touches: impl Iterator<Item = FaceHit>) -> Option<FaceHit> {
    let mut first = FirstTouch::new(travel);
    for touch in touches {
        first.offer(touch);
    }
    first.into_hit()
}

/// The first of several touches along one travel, and the face it was made
/// on.
///
/// The touch itself is the earliest offered, the first offered of equals.
/// The face is chosen among every touch within [`SAME_TOUCH`] of it: the one
/// facing the travel most squarely. A sphere arriving on the edge between a
/// plank's top and its side meets both faces' triangles at the same
/// distance, and it is standing on the top.
pub(super) struct FirstTouch {
    /// The travel's direction.
    heading: Vector3<f32>,
    /// The travel's length, to turn [`SAME_TOUCH`] into a fraction.
    length: f32,
    best: Option<FaceHit>,
}

impl FirstTouch {
    pub fn new(travel: Vector3<f32>) -> Self {
        let length = travel.magnitude();
        Self {
            heading: travel / length.max(1.0e-9),
            length,
            best: None,
        }
    }

    /// Takes `candidate` into account; whether it is now the first touch.
    pub fn offer(&mut self, candidate: FaceHit) -> bool {
        let same = SAME_TOUCH / self.length.max(1.0e-9);
        let Some(best) = &mut self.best else {
            self.best = Some(candidate);
            return true;
        };
        let squarer =
            |a: &Vector3<f32>, b: &Vector3<f32>| -a.dot(&self.heading) > -b.dot(&self.heading);
        let earlier = candidate.hit.t < best.hit.t;
        if candidate.hit.t < best.hit.t - same {
            *best = candidate;
        } else if candidate.hit.t <= best.hit.t + same {
            if squarer(&candidate.face_normal, &best.face_normal) {
                best.face_normal = candidate.face_normal;
            }
            if earlier {
                best.hit = candidate.hit;
            }
        }
        earlier
    }

    /// Whether no touch from `fraction` of the travel on could still count:
    /// the first one found is earlier, beyond being the same touch.
    fn settled_before(&self, fraction: f32) -> bool {
        let same = SAME_TOUCH / self.length.max(1.0e-9);
        self.best
            .as_ref()
            .is_some_and(|best| fraction > best.hit.t + same)
    }

    pub fn into_hit(self) -> Option<FaceHit> {
        self.best
    }
}

#[cfg(test)]
mod tests {
    use rand::{Rng, SeedableRng};

    use super::*;
    use crate::collision::convex_hull::prism_hull;
    use crate::collision::discrete::gjk::{gjk_query, GjkResult};

    /// Every cast the grown hull turns away misses the hull's faces too, and
    /// a hull met in the order its faces could be reached is met where every
    /// face of it would be.
    #[test]
    fn the_grown_hull_turns_away_only_casts_that_miss() {
        let hull = prism_hull(7, 0.6, 0.4);
        let rotation = nalgebra::UnitQuaternion::from_euler_angles(0.3, 0.8, -0.2);
        let obstacle = ShapeView {
            center: Point3::new(0.2, 1.0, -0.1),
            rotation,
            shape: &ColliderShape::Convex(ConvexShape::Hull {
                hull: std::sync::Arc::new(hull.clone()),
            }),
        };
        let mut seed = 12345u32;
        let mut random = move || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 8) as f32 / (1u32 << 24) as f32 * 2.0 - 1.0
        };
        let (mut turned, mut touched) = (0, 0);
        for _ in 0..4000 {
            let start = obstacle.center + Vector3::new(random(), random(), random()) * 2.0;
            let travel = Vector3::new(random(), random(), random()) * 3.0;
            let radius = 0.05 + 0.3 * random().abs();
            let faces = hull.faces.iter().map(|face| {
                let corners: SmallVec<[Point3<f32>; 4]> = face
                    .vertex_indices
                    .iter()
                    .map(|&i| obstacle.center + rotation * hull.vertices[i as usize])
                    .collect();
                (rotation * face.normal, corners)
            });
            let touch = sphere_against_faces(start, travel, radius, faces);
            if misses_grown_hull(start, travel, radius, &obstacle, &hull) {
                turned += 1;
                assert!(
                    touch.is_none(),
                    "turned away a cast from {start:?} that touches"
                );
            } else if touch.is_some() {
                touched += 1;
            }
            let sphere = ColliderShape::Convex(ConvexShape::Sphere { radius });
            let caster = ShapeView {
                center: start,
                rotation: nalgebra::UnitQuaternion::identity(),
                shape: &sphere,
            };
            let met = cast_against_collider(&caster, &obstacle, travel);
            match (&touch, &met) {
                (None, None) => {}
                (Some(all), Some(met)) => {
                    assert!((all.hit.t - met.hit.t).abs() < 1.0e-6, "from {start:?}");
                    assert!(
                        (all.face_normal - met.face_normal).norm() < 1.0e-5,
                        "from {start:?}"
                    );
                    assert!(
                        (all.hit.point - met.hit.point).norm() < 1.0e-5,
                        "from {start:?}"
                    );
                }
                _ => panic!(
                    "from {start:?}: every face {touch:?}, met {met:?}",
                    touch = touch.is_some(),
                    met = met.is_some()
                ),
            }
        }
        assert!(
            turned > 1000 && touched > 100,
            "{turned} turned, {touched} touched"
        );
    }

    /// A sphere cast at capsules in every pose, from every side, stops where
    /// it first touches the capsule, meets it whenever GJK's march does, and
    /// is turned back along the line from the capsule's axis to its centre.
    /// The march can overshoot the touch by a centimetre, and its normal, from
    /// an EPA expansion of a round shape, can be tens of degrees off.
    #[test]
    fn a_sphere_cast_at_a_capsule_stops_at_its_first_touch() {
        let mut rng = rand::rngs::StdRng::seed_from_u64(7);
        let point = |rng: &mut rand::rngs::StdRng, half: f32, high: f32| {
            Point3::new(
                rng.gen_range(-half..half),
                rng.gen_range(-high..high),
                rng.gen_range(-half..half),
            )
        };
        let mut hits = 0;
        for _ in 0..2000 {
            let turn = point(&mut rng, 1.0, 1.0).coords * 3.0;
            let start = point(&mut rng, 3.0, 3.0);
            // Aimed near the capsule, so most casts meet it.
            let aim = point(&mut rng, 0.8, 1.5);
            let (capsule_radius, length, sphere_radius, reach) = (
                rng.gen_range(0.1..0.5),
                rng.gen_range(0.0..1.5),
                rng.gen_range(0.05..0.4),
                rng.gen_range(0.5..2.0),
            );
            let capsule = ColliderShape::Convex(ConvexShape::Capsule {
                half_height: capsule_radius + length,
                radius: capsule_radius,
            });
            let obstacle = ShapeView {
                center: Point3::origin(),
                rotation: nalgebra::UnitQuaternion::new(turn),
                shape: &capsule,
            };
            let sphere = ColliderShape::Convex(ConvexShape::Sphere {
                radius: sphere_radius,
            });
            let view = ShapeView {
                center: start,
                rotation: nalgebra::UnitQuaternion::identity(),
                shape: &sphere,
            };
            let travel = (aim - start) * reach;
            if let GjkResult::Intersecting { .. } = gjk_query(&view, &obstacle) {
                continue;
            }
            let solved = cast_against_collider(&view, &obstacle, travel);
            let marched = gjk_raycast(&view, &obstacle, travel, Vector3::zeros());
            let half_axis = obstacle.rotation * Vector3::y() * length;
            let (low, high) = (Point3::origin() - half_axis, Point3::origin() + half_axis);
            // How far the sphere is from the capsule's surface `t` along.
            let apart = |t: f32| {
                let at = start + travel * t;
                (at - closest_point_on_segment(at, low, high)).norm()
                    - sphere_radius
                    - capsule_radius
            };
            let closest = |until: f32| {
                (0..=400)
                    .map(|step| apart(until * step as f32 / 400.0))
                    .fold(f32::MAX, f32::min)
            };
            match solved {
                Some(solved) => {
                    hits += 1;
                    let t = solved.hit.t;
                    assert!(
                        apart(t).abs() < 1.0e-4,
                        "{} m apart where it stops",
                        apart(t)
                    );
                    assert!(closest(t) > -1.0e-4, "met the capsule before it stopped");
                    let at = start + travel * t;
                    let off = solved
                        .hit
                        .normal
                        .angle(&(at - closest_point_on_segment(at, low, high)))
                        .to_degrees();
                    assert!(off < 0.1, "normal {off}° off the line to the axis");
                    match marched {
                        Some(marched) => {
                            let late = (t - marched.t) * travel.norm();
                            assert!(late < 1.0e-3, "stops {late} m past GJK's touch");
                        }
                        // GJK misses only a graze.
                        None => assert!(closest(1.0) > -1.0e-3, "GJK missed a cast that met it"),
                    }
                }
                None => assert!(closest(1.0) > -1.0e-4, "passed through the capsule"),
            }
        }
        assert!(hits > 500, "{hits} casts met the capsule");
    }
}
