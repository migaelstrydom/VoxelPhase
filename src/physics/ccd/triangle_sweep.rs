//! Sweeping a candidate against triangles that do not move, wherever they come
//! from.

use nalgebra::Vector3;

use crate::collision::continuous::{gjk_raycast, swept_sphere_triangle, SweptContact};
use crate::collision::ConvexShape;
use crate::collision::Triangle;
use crate::physics::collider_shape::ColliderShape;

use super::candidate::CcdCandidate;

/// The least share of a candidate's travel that goes into a triangle's face
/// for its bounding sphere to stand in for its shape there: 30° to the face.
const ARRIVING: f32 = 0.5;

/// Where `candidate` first drives into any of `triangles`.
///
/// Convex shapes are swept by GJK raycast, which follows the actual silhouette
/// and gives a tighter time of impact. Spheres skip straight to the analytic
/// sweep, and any other shape falls back to it when the raycast finds nothing:
/// the raycast does not turn the shape as it goes, and the bounding sphere
/// holds it however it turns. The sphere stands in only on faces the candidate
/// arrives at. There a hit is early, which costs a fast body little. Along a
/// face it would be false: the sphere of anything but a ball reaches into the
/// ground its shape slides on, and meets every rise ahead before the shape
/// does.
pub(super) fn sweep_against_triangles(
    candidate: &CcdCandidate,
    triangles: &[Triangle],
) -> Option<SweptContact> {
    let by_shape = match candidate.shape {
        ColliderShape::Convex(ConvexShape::Sphere { .. }) => None,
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

/// Where the candidate's bounding sphere first drives into a triangle whose
/// face it arrives at.
fn sweep_bounding_sphere(candidate: &CcdCandidate, triangles: &[Triangle]) -> Option<SweptContact> {
    let (start, end) = (candidate.pre_center, candidate.post_center);
    let arriving = ARRIVING * candidate.displacement().norm();
    earliest_impact(candidate, triangles, |triangle| {
        (travel_into(candidate, triangle) > arriving)
            .then(|| swept_sphere_triangle(start, end, candidate.radius, triangle))
            .flatten()
    })
}

/// The earliest of the hits `sweep` finds on `triangles` that the candidate
/// would tunnel through. Grazes are passed over one by one, so the floor a
/// body slides along does not hide the wall ahead of it.
///
/// A triangle is judged by its face before the hit is by its normal: a shape
/// sliding over a sheet touches the edge of each triangle ahead, with a normal
/// that can lean back against its travel however flat the sheet. What lies
/// across an edge that is a real one, a step's, faces the travel and is met
/// for itself.
fn earliest_impact(
    candidate: &CcdCandidate,
    triangles: &[Triangle],
    sweep: impl Fn(&Triangle) -> Option<SweptContact>,
) -> Option<SweptContact> {
    let travel = candidate.displacement();
    let mut earliest: Option<SweptContact> = None;
    let faced = triangles
        .iter()
        .filter(|triangle| travel_into(candidate, triangle) > candidate.min_approach);
    for hit in faced.filter_map(sweep) {
        if is_tunnelling_hit(&travel, &hit.normal, candidate.min_approach)
            && earliest.as_ref().is_none_or(|e| hit.t < e.t)
        {
            earliest = Some(hit);
        }
    }
    earliest
}

/// How far the candidate's travel carries it through the plane of `triangle`,
/// from either side.
fn travel_into(candidate: &CcdCandidate, triangle: &Triangle) -> f32 {
    candidate.displacement().dot(&triangle.normal()).abs()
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
