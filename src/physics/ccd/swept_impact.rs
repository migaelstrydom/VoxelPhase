//! What a sweep found, expressed in the same terms as a discrete contact.

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, UnitQuaternion, Vector3};

use crate::collision::contact::FeatureId;
use crate::collision::continuous::SweptContact;
use crate::collision::{MeshPatch, TriangleSurface, AABB};
use crate::physics::collider::ColliderMaterial;
use crate::physics::drive::plan::TractionRow;
use crate::physics::handle::RigidBodyHandle;
use crate::physics::pipeline::pair::{PairHeader, SolverContact};
use crate::physics::static_geometry::StaticGeometry;

use super::candidate::CcdCandidate;

/// What an impact was made on, for the contacts that resolve it.
pub(super) enum Struck {
    /// A convex collider of another body.
    Convex,
    /// The static geometry's triangles.
    StaticGeometry,
    /// The triangle surface of a static body's collider, placed at `pose`.
    Surface {
        surface: Arc<TriangleSurface>,
        pose: Isometry3<f32>,
    },
}

impl Struck {
    /// The triangles struck that lie near `region`, `static_geometry` being
    /// the world's; `None` where what was struck is not triangles.
    pub fn patch(&self, region: &AABB, static_geometry: &dyn StaticGeometry) -> Option<MeshPatch> {
        match self {
            Struck::Convex => None,
            Struck::StaticGeometry => Some(static_geometry.query_region(region)),
            Struck::Surface { surface, pose } => Some(surface.patch(region, pose)),
        }
    }
}

/// An impact found by sweeping, ready to be turned into solver contacts.
///
/// Carries a [`PairHeader`] rather than naming what was hit, so an impact
/// against terrain and an impact against another body are the same type. That
/// is the same trick the discrete pipeline plays: the `Option` in
/// `PairHeader::body_a` absorbs the static case, and everything downstream —
/// the solver, the contact events, the impact ledger — stays single-path.
pub(super) struct SweptImpact {
    /// Pair metadata with combined material, in the solver's A→B convention.
    pub header: PairHeader,
    /// Fraction of the substep's motion at which contact occurs, in `[0, 1]`.
    pub toi: f32,
    pub point: Point3<f32>,
    pub normal: Vector3<f32>,
    /// The body to clamp back to the time of impact, and its orientation there.
    ///
    /// Only one side is ever clamped: the candidate that was swept. Its partner
    /// keeps its integrated position, and the solver takes over from there.
    pub clamped: RigidBodyHandle,
    pub clamped_rotation: UnitQuaternion<f32>,
    pub struck: Struck,
}

impl SweptImpact {
    /// `candidate`'s impact at `hit`, the pair described by `header`.
    pub fn new(
        candidate: &CcdCandidate,
        hit: SweptContact,
        header: PairHeader,
        struck: Struck,
    ) -> Self {
        Self {
            header,
            toi: hit.t,
            point: hit.point,
            normal: hit.normal,
            clamped: candidate.body_handle,
            clamped_rotation: candidate.rotation_at(hit.t),
            struck,
        }
    }
}

/// The header of `candidate`'s impact on a collider of `target` made of
/// `material`, the target in the A slot: a sweep reports its normal from the
/// target toward the candidate, and the solver wants A→B.
pub(super) fn body_pair_header(
    target: RigidBodyHandle,
    material: &ColliderMaterial,
    candidate: &CcdCandidate,
) -> PairHeader {
    let (restitution, friction) = ColliderMaterial::combine(material, &candidate.material);
    PairHeader {
        body_a: Some(target),
        body_b: candidate.body_handle,
        collider_a: None,
        // Left empty deliberately: it is what keeps this transient contact
        // out of the manifold cache. See `cold_solver_contact`.
        collider_b: None,
        restitution,
        friction,
        give: material.give + candidate.material.give,
    }
}

/// Build a cold (no warm-start) `SolverContact` for transient CCD contacts.
///
/// CCD contacts live for exactly one solve. They are never entered into the
/// manifold cache — the headers that carry them leave `collider_b` empty, which
/// is what the cache keys on — so there is no previous frame's impulse to warm
/// start from and none of theirs to hand on.
pub(super) fn cold_solver_contact(
    point: Point3<f32>,
    normal: Vector3<f32>,
    raw_normal: Vector3<f32>,
    depth: f32,
    raw_depth: f32,
    feature_id: FeatureId,
) -> SolverContact {
    SolverContact {
        point,
        normal,
        raw_normal,
        depth,
        raw_depth,
        gap: 0.0,
        closing_allowance: 0.0,
        approach_speed: 0.0,
        feature_id,
        warm_normal_impulse: 0.0,
        warm_friction_impulse_ws: Vector3::zeros(),
        accumulated_normal_impulse: 0.0,
        accumulated_friction_impulse_ws: Vector3::zeros(),
        accumulated_torsional_impulse: 0.0,
        tangential_scale: 1.0,
        traction: TractionRow::default(),
    }
}
