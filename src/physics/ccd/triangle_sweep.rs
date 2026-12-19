//! Sweeping a candidate against triangles that do not move, wherever they come
//! from.

use nalgebra::Vector3;

use crate::collision::continuous::{gjk_raycast, swept_sphere_triangle, SweptContact};
use crate::collision::Triangle;
use crate::physics::collider::ColliderShape;

use super::candidate::CcdCandidate;

/// Where `candidate` first drives into any of `triangles`.
///
/// Convex shapes are swept by GJK raycast, which follows the actual silhouette
/// and gives a tighter time of impact. Spheres skip straight to the analytic
/// sweep, and any other shape falls back to it when the raycast finds nothing:
/// the bounding sphere is a conservative envelope, so a miss there is a real
/// miss while a hit is at worst early.
pub(super) fn sweep_against_triangles(
    candidate: &CcdCandidate,
    triangles: &[Triangle],
) -> Option<SweptContact> {
    let by_shape = match candidate.shape {
        ColliderShape::Sphere { .. } => None,
        _ => sweep_shape(candidate, triangles),
    };
    by_shape.or_else(|| sweep_bounding_sphere(candidate, triangles))
}

/// Where the candidate's own shape first drives into a triangle, by GJK
/// raycast.
fn sweep_shape(candidate: &CcdCandidate, triangles: &[Triangle]) -> Option<SweptContact> {
    let (view, travel) = (candidate.pre_view(), candidate.displacement());
    earliest_impact(candidate, triangles, |triangle| {
        gjk_raycast(&view, triangle, travel, Vector3::zeros())
            .map(|hit| SweptContact::new(hit.t, hit.point, hit.normal))
    })
}

/// Where the candidate's bounding sphere first drives into a triangle.
pub(super) fn sweep_bounding_sphere(
    candidate: &CcdCandidate,
    triangles: &[Triangle],
) -> Option<SweptContact> {
    let (start, end) = (candidate.pre_center, candidate.post_center);
    earliest_impact(candidate, triangles, |triangle| {
        swept_sphere_triangle(start, end, candidate.radius, triangle)
    })
}

/// The earliest of the hits `sweep` finds on `triangles` that the candidate
/// would tunnel through. Grazes are passed over one by one, so the floor a
/// body slides along does not hide the wall ahead of it.
fn earliest_impact(
    candidate: &CcdCandidate,
    triangles: &[Triangle],
    sweep: impl Fn(&Triangle) -> Option<SweptContact>,
) -> Option<SweptContact> {
    let travel = candidate.displacement();
    let mut earliest: Option<SweptContact> = None;
    for hit in triangles.iter().filter_map(sweep) {
        if is_tunnelling_hit(&travel, &hit.normal, candidate.min_approach)
            && earliest.as_ref().is_none_or(|e| hit.t < e.t)
        {
            earliest = Some(hit);
        }
    }
    earliest
}

/// Whether a swept hit is a genuine tunnelling threat rather than a graze.
///
/// A body travelling along a surface it is already touching reports a hit at
/// `t≈0` with a normal it is barely moving into. Clamping to such a hit would
/// teleport the body back to its substep-start position and re-solve friction
/// the solver already owns. Only hits the body drives into far enough to pass
/// through during this substep count — the same travel window that activates
/// CCD in the first place, measured along the hit normal.
///
/// `displacement` is *relative* motion: for terrain that is the body's own,
/// but a body pair closing on each other tunnels at their closing speed, not
/// at either one's.
pub(super) fn is_tunnelling_hit(
    displacement: &Vector3<f32>,
    normal: &Vector3<f32>,
    min_approach: f32,
) -> bool {
    -displacement.dot(normal) > min_approach
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn motion_into_a_surface_is_tunnelling_past_the_margin() {
        let normal = Vector3::new(0.0, 1.0, 0.0);
        assert!(is_tunnelling_hit(
            &Vector3::new(0.0, -0.5, 0.0),
            &normal,
            0.02
        ));
        assert!(!is_tunnelling_hit(
            &Vector3::new(0.0, -0.01, 0.0),
            &normal,
            0.02
        ));
    }

    /// The grazing case: fast travel *along* a surface is not an impact on it.
    #[test]
    fn motion_along_a_surface_is_not_tunnelling() {
        assert!(!is_tunnelling_hit(
            &Vector3::new(20.0, 0.0, 0.0),
            &Vector3::new(0.0, 1.0, 0.0),
            0.02
        ));
    }

    #[test]
    fn motion_away_from_a_surface_is_not_tunnelling() {
        assert!(!is_tunnelling_hit(
            &Vector3::new(0.0, 5.0, 0.0),
            &Vector3::new(0.0, 1.0, 0.0),
            0.02
        ));
    }
}
