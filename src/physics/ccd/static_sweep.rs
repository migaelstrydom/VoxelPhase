//! Sweeping a moving collider against the static geometry of the world.
//!
//! Static geometry is a triangle soup queried by region, not a body, so there
//! is no partner to sweep against: the candidate's own displacement is the
//! relative motion.

use crate::physics::collider::HARD_GIVE;
use crate::physics::pipeline::pair::PairHeader;
use crate::physics::static_geometry::StaticGeometry;

use super::candidate::CcdCandidate;
use super::patch_cache::SweptPatchCache;
use super::swept_impact::{Struck, SweptImpact};
use super::triangle_sweep::sweep_against_triangles;

/// Sweep `candidate` against static geometry and report its earliest impact.
pub(super) fn sweep_against_static(
    candidate: &CcdCandidate,
    static_geometry: &dyn StaticGeometry,
    patch_cache: &mut SweptPatchCache,
) -> Option<SweptImpact> {
    let hit =
        sweep_against_triangles(candidate, patch_cache.triangles(candidate, static_geometry))?;
    let header = PairHeader {
        body_a: None,
        body_b: candidate.body_handle,
        collider_a: None,
        // Left empty deliberately: it is what keeps this transient contact
        // out of the manifold cache. See `cold_solver_contact`.
        collider_b: None,
        restitution: candidate.material.restitution,
        friction: candidate.material.friction(),
        // The sweep does not ask what the ground is made of: hard, as
        // its restitution and friction take it to be.
        give: candidate.material.give + HARD_GIVE,
    };
    Some(SweptImpact::new(
        candidate,
        hit,
        header,
        Struck::StaticGeometry,
    ))
}
