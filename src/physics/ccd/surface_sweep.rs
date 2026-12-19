//! Sweeping fast colliders against the triangle surfaces of static bodies.
//!
//! A surface that stops others stands on a body that does not move, so a
//! candidate meets its triangles as it meets the static geometry's: its own
//! displacement is the relative motion. What differs is that the impact names
//! the body, is made with the pair's materials, and is left to the solver
//! while the narrowphase owns that pair.

use std::sync::Arc;

use crate::physics::collider::ColliderShape;
use crate::physics::handle::RigidBodyHandle;

use super::candidate::{narrowphase_owns, CcdCandidate};
use super::strategy::CcdContext;
use super::swept_impact::{body_pair_header, Struck, SweptImpact};
use super::triangle_sweep::sweep_against_triangles;

/// Find every impact between a candidate and a static body's triangle surface,
/// appending `(candidate index, impact)` for each to `out`.
pub(super) fn sweep_against_surfaces(
    ctx: &CcdContext<'_>,
    candidates: &[CcdCandidate],
    out: &mut Vec<(usize, SweptImpact)>,
) {
    if candidates.is_empty() {
        return;
    }
    for (index, body) in ctx.bodies.iter().filter(|(_, body)| body.is_static()) {
        let target = RigidBodyHandle(index);
        for &handle in body.colliders() {
            let Some(collider) = ctx.colliders.get(handle.0) else {
                continue;
            };
            let ColliderShape::Surface { surface } = collider.shape() else {
                continue;
            };
            let pose = collider.world_transform(body.position(), body.rotation());
            for (index, candidate) in candidates.iter().enumerate() {
                if !candidate.filter.meets(collider.filter())
                    || narrowphase_owns(ctx, candidate, target, handle)
                {
                    continue;
                }
                let triangles: Vec<_> = surface
                    .triangles_near(&candidate.swept_region(), &pose)
                    .collect();
                if let Some(hit) = sweep_against_triangles(candidate, &triangles) {
                    let struck = Struck::Surface {
                        surface: Arc::clone(surface),
                        pose,
                    };
                    let header = body_pair_header(target, collider.material(), candidate);
                    out.push((index, SweptImpact::new(candidate, hit, header, struck)));
                }
            }
        }
    }
}
