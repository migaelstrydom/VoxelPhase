//! Where a ray first meets a collider's shape.
//!
//! Each convex shape is solved outright, in its own frame. A ray that starts
//! inside one does not meet it: there is no surface ahead of it to report. A
//! triangle surface is met as terrain is, at its nearest triangle from either
//! side.

use nalgebra::{Point3, UnitQuaternion, Vector3};

use crate::collision::convex_hull::ConvexHull;
use crate::collision::obb::Obb;
use crate::collision::ray_triangle::first_ray_hit;
use crate::collision::shape_view::ShapeView;
use crate::collision::ConvexShape;
use crate::collision::AABB;
use crate::sensing::ProbeHit;

use super::collider_view::ColliderView;

/// Where the ray from `origin` along `direction`, `length` of them long, first
/// meets `target`.
pub(super) fn ray_vs_collider(
    origin: Point3<f32>,
    direction: Vector3<f32>,
    length: f32,
    target: &ColliderView,
) -> Option<ProbeHit> {
    match target {
        ColliderView::Convex(target) => ray_vs_shape(origin, direction, length, target),
        ColliderView::Surface(surface) => {
            let end = origin + direction * length;
            let path = AABB::new(origin.inf(&end), origin.sup(&end));
            first_ray_hit(origin, direction, surface.triangles_near(&path), length)
                .map(|hit| ProbeHit::along_ray(hit, length))
        }
    }
}

/// Where the ray first meets the convex shape `target`.
fn ray_vs_shape(
    origin: Point3<f32>,
    direction: Vector3<f32>,
    length: f32,
    target: &ShapeView,
) -> Option<ProbeHit> {
    let (center, rotation) = (target.center, target.rotation);
    match target.shape {
        ConvexShape::Sphere { radius } => ray_vs_sphere(origin, direction, length, center, *radius),
        ConvexShape::Box { half_extents } => {
            let obb = Obb::new(center, rotation, *half_extents);
            ray_vs_obb(origin, origin + direction * length, &obb, *half_extents)
        }
        ConvexShape::Capsule {
            half_height,
            radius,
        } => ray_vs_capsule(
            origin,
            direction,
            length,
            center,
            rotation,
            *half_height,
            *radius,
        ),
        ConvexShape::Hull { hull } => {
            ray_vs_convex_hull(origin, direction, length, center, rotation, hull)
        }
    }
}

/// Cast a ray against a sphere. Returns the hit in [0,1] parametric space.
fn ray_vs_sphere(
    origin: Point3<f32>,
    direction: Vector3<f32>,
    length: f32,
    center: Point3<f32>,
    sphere_radius: f32,
) -> Option<ProbeHit> {
    let oc = origin - center;
    let a = direction.dot(&direction);
    let b = 2.0 * oc.dot(&direction);
    let c = oc.dot(&oc) - sphere_radius * sphere_radius;
    let discriminant = b * b - 4.0 * a * c;
    if discriminant < 0.0 {
        return None;
    }
    let t_ray = (-b - discriminant.sqrt()) / (2.0 * a);
    if t_ray < 0.0 || t_ray > length {
        return None;
    }
    let point = origin + direction * t_ray;
    let normal = (point - center).normalize();
    Some(ProbeHit {
        t: t_ray / length,
        point,
        normal,
    })
}

/// Cast a ray against an OBB using a slab test in the OBB's local frame.
fn ray_vs_obb(
    origin: Point3<f32>,
    end: Point3<f32>,
    obb: &Obb,
    half_extents: Vector3<f32>,
) -> Option<ProbeHit> {
    let inv_rot = obb.rotation.inverse();
    let local_start: Vector3<f32> = inv_rot * (origin - obb.center);
    let local_dir: Vector3<f32> = inv_rot * (end - origin);

    let entry = obb_slab_entry(local_start, local_dir, half_extents)?;

    // The normal is the face the slab test entered through, not something
    // recovered from the hit point. A hit point sits *on* the surface, so the
    // vector from it to its own closest surface point is float noise: asking
    // that noise which way the face points answers with a direction that is
    // near-horizontal about as often as not. On a floor, that reads to the
    // foot placer as a wall — no ground under a character plainly standing on
    // one — on roughly half the frames, at random.
    let mut local_normal = Vector3::zeros();
    local_normal[entry.axis] = entry.side;

    Some(ProbeHit {
        t: entry.t,
        point: origin + (end - origin) * entry.t,
        normal: obb.rotation * local_normal,
    })
}

/// Cast a ray against a capsule (cylinder + hemisphere caps).
fn ray_vs_capsule(
    origin: Point3<f32>,
    direction: Vector3<f32>,
    length: f32,
    center: Point3<f32>,
    rotation: UnitQuaternion<f32>,
    half_height: f32,
    cap_radius: f32,
) -> Option<ProbeHit> {
    // Transform ray into capsule local space (capsule axis = local Y).
    let inv_rot = rotation.inverse();
    let local_origin = inv_rot * (origin - center);
    let local_dir = inv_rot * direction;

    let cyl_half = half_height - cap_radius;

    // Test against the infinite cylinder (XZ radius).
    let dx = local_dir.x;
    let dz = local_dir.z;
    let ox = local_origin.x;
    let oz = local_origin.z;

    let a = dx * dx + dz * dz;
    let b = 2.0 * (ox * dx + oz * dz);
    let c = ox * ox + oz * oz - cap_radius * cap_radius;

    let mut best_t = f32::MAX;
    let mut best_normal_local = Vector3::zeros();

    // Cylinder body hit.
    if a > 1e-12 {
        let disc = b * b - 4.0 * a * c;
        if disc >= 0.0 {
            let t_cyl = (-b - disc.sqrt()) / (2.0 * a);
            if t_cyl >= 0.0 && t_cyl <= length {
                let y_at_t = local_origin.y + local_dir.y * t_cyl;
                if y_at_t.abs() <= cyl_half {
                    best_t = t_cyl;
                    let p = local_origin + local_dir * t_cyl;
                    best_normal_local = Vector3::new(p.x, 0.0, p.z).normalize();
                }
            }
        }
    }

    // Test both hemisphere caps.
    for &cap_y in &[cyl_half, -cyl_half] {
        let cap_center = Vector3::new(0.0, cap_y, 0.0);
        let oc = local_origin - cap_center;
        let a_s = local_dir.dot(&local_dir);
        let b_s = 2.0 * oc.dot(&local_dir);
        let c_s = oc.dot(&oc) - cap_radius * cap_radius;
        let disc = b_s * b_s - 4.0 * a_s * c_s;
        if disc < 0.0 {
            continue;
        }
        let t_cap = (-b_s - disc.sqrt()) / (2.0 * a_s);
        if t_cap >= 0.0 && t_cap <= length && t_cap < best_t {
            let hit_y = local_origin.y + local_dir.y * t_cap;
            // Ensure hit is on the hemisphere side (not inside the cylinder).
            if (cap_y > 0.0 && hit_y >= cap_y) || (cap_y < 0.0 && hit_y <= cap_y) {
                best_t = t_cap;
                let p = local_origin + local_dir * t_cap;
                best_normal_local = (p - cap_center).normalize();
            }
        }
    }

    if best_t > length {
        return None;
    }

    let point_local = local_origin + local_dir * best_t;
    let point = center + rotation * point_local;
    let normal = rotation * best_normal_local;

    Some(ProbeHit {
        t: best_t / length,
        point,
        normal,
    })
}

/// Cast a ray against a convex hull by testing each face plane.
///
/// Uses a slab-style approach: the ray must be inside all face half-spaces
/// simultaneously. We track the latest entry and earliest exit across all
/// face planes to find the intersection interval.
fn ray_vs_convex_hull(
    origin: Point3<f32>,
    direction: Vector3<f32>,
    length: f32,
    center: Point3<f32>,
    rotation: UnitQuaternion<f32>,
    hull: &ConvexHull,
) -> Option<ProbeHit> {
    let inv_rot = rotation.inverse();
    let local_origin = inv_rot * (origin - center);
    let local_dir = inv_rot * direction;

    let mut t_enter = 0.0f32;
    let mut t_exit = length;
    let mut enter_normal = Vector3::zeros();

    for face in &hull.faces {
        // Use the first vertex on the face to define the plane.
        let face_point = hull.vertices[face.vertex_indices[0] as usize];
        let denom = face.normal.dot(&local_dir);
        let dist = face.normal.dot(&(face_point - local_origin));

        if denom.abs() < 1e-8 {
            // Ray is parallel to this face plane.
            if dist < 0.0 {
                return None; // Origin is outside this half-space.
            }
            continue;
        }

        let t = dist / denom;
        if denom < 0.0 {
            // Ray entering this half-space.
            if t > t_enter {
                t_enter = t;
                enter_normal = face.normal;
            }
        } else {
            // Ray exiting this half-space.
            if t < t_exit {
                t_exit = t;
            }
        }

        if t_enter > t_exit {
            return None;
        }
    }

    if t_enter < 0.0 || t_enter > length || t_enter > t_exit {
        return None;
    }
    // No face was entered: the ray starts inside the hull, which, as for the
    // sphere and the box, is no hit — there is no surface to report.
    if enter_normal == Vector3::zeros() {
        return None;
    }

    let local_point = local_origin + local_dir * t_enter;
    let point = center + rotation * local_point;
    let normal = rotation * enter_normal;

    Some(ProbeHit {
        t: t_enter / length,
        point,
        normal,
    })
}

/// Where a ray entered a box, in the box's own space.
struct SlabEntry {
    /// Entry time along the ray, in [0, 1].
    t: f32,
    /// Local axis of the face entered through (0 = x, 1 = y, 2 = z).
    axis: usize,
    /// Which side of that axis: +1 or -1.
    side: f32,
}

/// Ray-vs-AABB slab test in local space.
///
/// Returns the first entry time t ∈ (0, 1] where the ray enters the box, and
/// the face it entered through. Returns None if the ray misses the box, is
/// parallel to a slab it doesn't overlap, or if the origin is already inside
/// the box (treated as overlap).
///
/// The face comes out of the test itself: whichever slab was the last to be
/// entered is the one the ray came in through. That is the only thing that
/// knows the answer exactly. Reconstructing it afterwards from the hit point
/// means asking which face a point already lying *on* a face is nearest to,
/// and the answer is decided by float error.
fn obb_slab_entry(start: Vector3<f32>, dir: Vector3<f32>, half: Vector3<f32>) -> Option<SlabEntry> {
    let mut t_enter = f32::NEG_INFINITY;
    let mut t_exit = f32::INFINITY;
    let mut axis = 0;
    let mut side = 1.0;

    for i in 0..3 {
        if dir[i].abs() < 1e-8 {
            // Ray is parallel to this slab — miss if outside it
            if start[i] < -half[i] || start[i] > half[i] {
                return None;
            }
        } else {
            let inv = 1.0 / dir[i];
            let t1 = (-half[i] - start[i]) * inv;
            let t2 = (half[i] - start[i]) * inv;
            let (t_near, t_far) = if t1 <= t2 { (t1, t2) } else { (t2, t1) };
            if t_near > t_enter {
                t_enter = t_near;
                axis = i;
                // The face met first is the one on the side the ray came from.
                side = if dir[i] > 0.0 { -1.0 } else { 1.0 };
            }
            t_exit = t_exit.min(t_far);
        }
    }

    if t_enter > t_exit {
        return None; // Miss
    }
    // t_enter < 0: origin is inside the expanded box — skip (treat as overlap)
    // t_enter > 1: box is beyond probe end
    if t_enter >= 0.0 && t_enter <= 1.0 {
        Some(SlabEntry {
            t: t_enter,
            axis,
            side,
        })
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::ray_triangle::ray_triangle;
    use crate::collision::Triangle;
    use crate::physics::bench_harness::triangle_twin::{
        blob_and_twin, paths_round_the_blob, placed,
    };
    use crate::physics::{
        CollisionFilter, Layers, PhysicsConfig, PhysicsWorld, RigidBodyDesc, RigidBodyHandle,
        StaticGeometry,
    };
    use crate::sensing::ProbeTarget;

    /// A ray meets a static body's surface where it first meets one of its
    /// triangles, from outside or from inside, as a ray meets terrain.
    #[test]
    fn a_ray_meets_a_surface_at_its_nearest_triangle_from_either_side() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let (_, _, twin) = blob_and_twin(&mut world, RigidBodyDesc::static_body());
        let everything = every_triangle(&twin);
        let (mut outside, mut inside, mut missed) = (0, 0, 0);
        for (origin, travel) in paths_round_the_blob(2000) {
            let (direction, length) = (travel.normalize(), travel.norm());
            let hit = world.raycast(origin, direction, length);
            let expected = everything
                .iter()
                .filter_map(|triangle| ray_triangle(origin, direction, triangle, length))
                .min_by(|a, b| a.t.total_cmp(&b.t));
            let (Some(hit), Some(expected)) = (&hit, &expected) else {
                assert_eq!(hit.is_some(), expected.is_some(), "from {origin:?}");
                missed += 1;
                continue;
            };
            assert!((hit.t - expected.t / length).abs() < 1e-6);
            assert!((hit.point - expected.point).norm() < 1e-5);
            assert!((hit.normal - expected.normal).norm() < 1e-5);
            if hit.normal.dot(&direction) < 0.0 {
                outside += 1;
            } else {
                inside += 1;
            }
        }
        assert!(
            outside > 200 && inside > 100 && missed > 200,
            "{outside} from outside, {inside} from inside, {missed} missed"
        );
    }

    /// Every triangle of `geometry`.
    fn every_triangle(geometry: &dyn StaticGeometry) -> Vec<Triangle> {
        let reach = Vector3::repeat(1.0e3);
        geometry.query_region_triangles(&AABB::new(
            Point3::origin() - reach,
            Point3::origin() + reach,
        ))
    }

    #[test]
    fn a_ray_passes_through_a_surface_it_does_not_look_for() {
        let (origin, down) = (placed() * Point3::new(1.0, 4.0, 1.0), -Vector3::y());
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let (body, ..) = blob_and_twin(
            &mut world,
            RigidBodyDesc::static_body().filter(CollisionFilter {
                membership: Layers::layer(5),
                meets: Layers::ALL,
            }),
        );
        let meets = |exclude: &[RigidBodyHandle], layer| {
            let seeing = CollisionFilter::seeing(Layers::layer(layer));
            world
                .raycast_as(origin, down, 8.0, exclude, seeing)
                .is_some()
        };
        assert!(meets(&[], 5));
        assert!(!meets(&[body], 5), "excluded");
        assert!(!meets(&[], 6), "on another layer");
        assert!(
            world.probe_bodies(origin, down, 8.0, &[]).is_none(),
            "a probe for bodies that move skips static ones"
        );

        let mut moving = PhysicsWorld::new(PhysicsConfig::default());
        blob_and_twin(&mut moving, RigidBodyDesc::dynamic());
        assert!(
            moving.raycast(origin, down, 8.0).is_none(),
            "a surface on a dynamic body stops no ray"
        );
    }
}
