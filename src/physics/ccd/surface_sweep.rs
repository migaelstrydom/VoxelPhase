//! Sweeping fast colliders against the triangle surfaces of static bodies.
//!
//! A surface that stops others stands on a body that does not move, so a
//! candidate meets its triangles as it meets the static geometry's: its own
//! displacement is the relative motion. What differs is that the impact names
//! the body, is made with the pair's materials, and is left to the solver
//! while the narrowphase owns that pair.

use std::sync::Arc;

use crate::physics::collider_shape::ColliderShape;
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
            let surface = match collider.shape() {
                ColliderShape::Surface(surface) => surface.triangles(),
                // Swept against by `dynamic_sweep`.
                ColliderShape::Convex(_) => continue,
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

#[cfg(test)]
mod tests {
    use generational_arena::Arena;
    use nalgebra::{Point3, Vector3};
    use rustc_hash::{FxHashMap, FxHashSet};

    use super::*;
    use crate::collision::convex_hull::cube_hull;
    use crate::collision::{SurfaceId, TriangleSurface};
    use crate::physics::body::{RigidBody, RigidBodyDesc};
    use crate::physics::ccd::candidate::collect_candidates_into;
    use crate::physics::ccd::ownership::{ContactPairKey, NarrowphaseOwnership};
    use crate::physics::collider::{Collider, ColliderDesc};
    use crate::physics::collision_filter::CollisionFilter;
    use crate::physics::handle::ColliderHandle;
    use crate::physics::hit::{HitConfig, HitRecorder};
    use crate::physics::impact::ImpactLedger;

    const DT: f32 = 1.0 / 240.0;

    fn add(
        bodies: &mut Arena<RigidBody>,
        colliders: &mut Arena<Collider>,
        body: RigidBodyDesc,
        collider: ColliderDesc,
    ) -> (RigidBodyHandle, ColliderHandle) {
        let collider = Collider::new(collider, CollisionFilter::default());
        let collider = ColliderHandle(colliders.insert(collider));
        let mut body = RigidBody::new(body);
        body.add_collider(collider);
        (RigidBodyHandle(bodies.insert(body)), collider)
    }

    /// Impacts with a surface found by a ball that falls through it in one
    /// substep, the narrowphase having made contacts, when the ball was
    /// `drifted` above where it ends, of the pair `owned` gives from the
    /// surface and the ball.
    fn impacts_where_owned(
        owned: impl Fn(ColliderHandle, ColliderHandle) -> ContactPairKey,
        drifted: f32,
    ) -> usize {
        let (mut bodies, mut colliders) = (Arena::new(), Arena::new());
        let corners = [
            Point3::new(-2.0, 0.0, -2.0),
            Point3::new(0.0, 0.0, 2.0),
            Point3::new(2.0, 0.0, -2.0),
        ];
        let sheet = TriangleSurface::new(&corners, &[[0, 1, 2]], SurfaceId::UNSPECIFIED);
        let hull = cube_hull(Vector3::new(2.0, 0.1, 2.0));
        let (_, surface) = add(
            &mut bodies,
            &mut colliders,
            RigidBodyDesc::static_body(),
            ColliderDesc::surface(Arc::new(sheet), Arc::new(hull), 2500.0),
        );
        let (start, end) = (Point3::new(0.0, 0.3, 0.0), Point3::new(0.0, -0.1, 0.0));
        let (ball, ball_collider) = add(
            &mut bodies,
            &mut colliders,
            RigidBodyDesc::dynamic()
                .position(end)
                .linear_velocity((end - start) / DT),
            ColliderDesc::sphere(0.1),
        );
        let rotation = bodies[ball.0].rotation();

        let mut ownership = NarrowphaseOwnership::new();
        ownership.insert(
            owned(surface, ball_collider),
            end.coords + Vector3::new(0.0, drifted, 0.0),
        );
        let ctx = CcdContext {
            bodies: &mut bodies,
            colliders: &colliders,
            constraints: &Arena::new(),
            contact_events: &mut Vec::new(),
            impacts: &mut ImpactLedger::default(),
            hits: &mut HitRecorder::default(),
            hit_config: HitConfig::default(),
            narrowphase_ownership: &ownership,
            sleeping: None,
            pre_states: &FxHashMap::from_iter([(ball.0, (start, rotation))]),
            contact_margin: 0.02,
            restitution_velocity_threshold: 0.5,
            ccd_threshold: 0.5,
            ccd_frame_coverage: 1.5,
            substeps_per_frame: 4,
        };
        let (mut candidates, mut found) = (Vec::new(), Vec::new());
        collect_candidates_into(&ctx, DT, &FxHashSet::default(), &mut candidates);
        assert_eq!(candidates.len(), 1, "the ball is fast enough to sweep");
        sweep_against_surfaces(&ctx, &candidates, &mut found);
        found.len()
    }

    /// A pair is the solver's until it has drifted half the ball's radius from
    /// where its contacts were made, and is swept from then on.
    #[test]
    fn a_pair_the_narrowphase_owns_is_swept_once_it_has_drifted() {
        assert_eq!(impacts_where_owned(ContactPairKey::new, 0.04), 0);
        assert_eq!(impacts_where_owned(ContactPairKey::new, 0.06), 1);
    }

    /// The ball's contact with the terrain, however fresh, is no reason to let
    /// it through a surface.
    #[test]
    fn a_ball_the_narrowphase_holds_on_the_terrain_is_swept_against_surfaces() {
        let on_terrain = |_, ball| ContactPairKey::against_static(ball);
        assert_eq!(impacts_where_owned(on_terrain, 0.0), 1);
    }
}
