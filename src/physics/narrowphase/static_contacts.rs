//! Unified narrowphase contact generation for all collider shapes vs static geometry.
//!
//! Uses the manifold-first mesh pipeline: seam filter merges coplanar triangles
//! into polygonal contact faces, then shape-specific patch routines generate
//! manifolds directly from the merged geometry.

use rayon::prelude::*;

use generational_arena::Arena;

use crate::collision::contact::ContactManifold;
use crate::physics::body::RigidBody;
use crate::physics::collider::{Collider, ColliderMaterial};
use crate::physics::collider_view::ColliderView;
use crate::physics::handle::{ColliderHandle, RigidBodyHandle};
use crate::physics::pipeline::pair::{PairHeader, PairManifold};
use crate::physics::static_geometry::StaticGeometry;

use super::bedding::hold_bedded;
use super::config::{ContactHorizon, NarrowphaseConfig};
use super::scope::{ContactRole, ContactScope};
use super::triangle_contacts::convex_vs_triangles;
use super::work_buffer::NarrowphaseWorkBuffer;

/// Generate contacts between static geometry and every collider of a body
/// that starts pairs in `scope` and does not ignore it.
///
/// Appends one `PairManifold` per collider that has contacts (or speculative
/// contacts) with static geometry. Each manifold carries the collision library's
/// `ContactManifold` with `FeatureId` per point, wrapped with body/collider/
/// material metadata. A collider bedded in the geometry claims only what is
/// deeper than its bedding, which shrinks here: see [`bedding`](super::bedding).
///
/// Output is appended to `buf`, which the caller resets once per frame via
/// [`NarrowphaseWorkBuffer::begin_frame`]. Static contacts are generated before
/// dynamic ones, so they lead the buffer.
pub fn generate_static_contacts(
    bodies: &Arena<RigidBody>,
    colliders: &mut Arena<Collider>,
    static_geometry: &dyn StaticGeometry,
    config: &NarrowphaseConfig,
    horizon: ContactHorizon,
    scope: ContactScope<'_>,
    buf: &mut NarrowphaseWorkBuffer,
) {
    let awake_colliders: Vec<(RigidBodyHandle, &RigidBody, ColliderHandle)> = bodies
        .iter()
        .filter(|(idx, body)| {
            !body.ignores_static() && scope.role(RigidBodyHandle(*idx), body) == ContactRole::Starts
        })
        .flat_map(|(idx, body)| {
            body.colliders()
                .iter()
                .map(move |&collider| (RigidBodyHandle(idx), body, collider))
        })
        .collect();

    // Each collider's query is independent; collecting keeps collider order,
    // so the buffer is the same whichever thread ran which query.
    let shared: &Arena<Collider> = colliders;
    let found: Vec<(Option<PairManifold>, bool)> = awake_colliders
        .par_iter()
        .map(|&(body_handle, body, collider_handle)| {
            let Some(collider) = shared.get(collider_handle.0) else {
                return (None, false);
            };
            let manifold = collider_vs_static(
                body_handle,
                body,
                collider_handle,
                collider,
                static_geometry,
                config,
                horizon,
            );
            (manifold, collider.bedding() > 0.0)
        })
        .collect();
    for (&(_, body, handle), (mut pair, is_bedded)) in awake_colliders.iter().zip(found) {
        if let Some(collider) = colliders.get_mut(handle.0).filter(|_| is_bedded) {
            let centre = collider.world_center(body.position(), body.rotation());
            hold_bedded(
                collider,
                pair.as_mut().map(|pair| &mut pair.manifold),
                || static_geometry.is_inside(centre),
            );
        }
        buf.manifolds.extend(pair);
    }
}

/// The manifold of one collider against static geometry: its contacts now and,
/// if it is in the speculative band, speculative contacts against the surfaces
/// it will meet by the end of `horizon` that it does not touch already — a
/// ball rolling along the floor still sees the wall ahead.
fn collider_vs_static(
    body_handle: RigidBodyHandle,
    body: &RigidBody,
    collider_handle: ColliderHandle,
    collider: &Collider,
    static_geometry: &dyn StaticGeometry,
    config: &NarrowphaseConfig,
    horizon: ContactHorizon,
) -> Option<PairManifold> {
    let view = match collider.view(body.position(), body.rotation()) {
        ColliderView::Convex(view) => view,
        // Triangles do not meet triangles: a surface makes no contacts with
        // terrain.
        ColliderView::Surface(_) => return None,
    };
    let linear_velocity = body.linear_velocity();
    let travel = config
        .admits_speculative(
            linear_velocity.magnitude(),
            horizon,
            view.shape.bounding_radius(),
        )
        .then(|| linear_velocity * horizon.frame_dt());
    let manifold = convex_vs_triangles(&view, travel, config.contact_margin, |query| {
        static_geometry.query_region(query)
    });

    if manifold.is_empty() {
        return None;
    }
    let (restitution, friction, give) =
        static_coefficients(collider.material(), &manifold, static_geometry);
    Some(PairManifold {
        header: PairHeader {
            body_a: None,
            body_b: body_handle,
            collider_a: None,
            collider_b: Some(collider_handle),
            restitution,
            friction,
            give,
        },
        manifold,
    })
}

/// Restitution, friction and give of a manifold against static geometry:
/// what the collider meets at each contact's surface, averaged over the
/// contacts.
///
/// Per manifold rather than per contact because the solver holds one set of
/// coefficients per manifold. They differ only for a body straddling two
/// materials, where the mean is what its contacts share between them.
fn static_coefficients(
    material: &ColliderMaterial,
    manifold: &ContactManifold,
    static_geometry: &dyn StaticGeometry,
) -> (f32, f32, f32) {
    let own = (material.restitution, material.friction(), material.give);
    let (restitution, friction, give) = manifold
        .points
        .iter()
        .map(|cp| {
            static_geometry.surface(cp.surface).map_or(own, |surface| {
                let (r, f) = surface.meet(material);
                (r, f, surface.give_with(material))
            })
        })
        .fold((0.0, 0.0, 0.0), |sum, (r, f, g)| {
            (sum.0 + r, sum.1 + f, sum.2 + g)
        });
    let count = manifold.points.len() as f32;
    (restitution / count, friction / count, give / count)
}

#[cfg(test)]
mod tests {
    use nalgebra::{Point3, Vector3};

    use super::*;
    use crate::collision::contact::{ContactPoint, FeatureId};
    use crate::collision::{MeshPatch, SurfaceId, AABB};
    use crate::physics::collider::{FrictionModel, HARD_GIVE};
    use crate::physics::static_surface::{StaticSurface, YIELDING_GIVE};

    /// Geometry whose only material is grass, under id 1.
    struct Lawn;

    impl StaticGeometry for Lawn {
        fn query_region(&self, _aabb: &AABB) -> MeshPatch {
            MeshPatch::new(Vec::new())
        }

        fn surface(&self, id: SurfaceId) -> Option<StaticSurface> {
            (id == SurfaceId(1)).then_some(StaticSurface::yielding(0.45, 0.2))
        }
    }

    fn manifold_on(surfaces: &[SurfaceId]) -> ContactManifold {
        ContactManifold {
            points: surfaces
                .iter()
                .map(|&s| {
                    ContactPoint::new(Point3::origin(), Vector3::y(), 0.0, FeatureId::SINGLE).on(s)
                })
                .collect(),
        }
    }

    const ICE: ColliderMaterial = ColliderMaterial {
        restitution: 0.15,
        friction: FrictionModel::Isotropic(0.06),
        give: HARD_GIVE,
    };

    #[test]
    fn a_manifold_takes_the_surface_under_it() {
        let (_, friction, give) =
            static_coefficients(&ICE, &manifold_on(&[SurfaceId(1); 2]), &Lawn);
        assert_eq!(friction, 0.45);
        assert!((give - (YIELDING_GIVE + HARD_GIVE)).abs() < 1e-6);
    }

    #[test]
    fn unspecified_ground_leaves_the_collider_as_it_is() {
        let manifold = manifold_on(&[SurfaceId::UNSPECIFIED]);
        assert_eq!(
            static_coefficients(&ICE, &manifold, &Lawn),
            (0.15, 0.06, HARD_GIVE)
        );
    }

    #[test]
    fn a_manifold_straddling_two_surfaces_takes_their_mean() {
        let manifold = manifold_on(&[SurfaceId(1), SurfaceId::UNSPECIFIED]);
        let (_, friction, _) = static_coefficients(&ICE, &manifold, &Lawn);
        assert!((friction - (0.45 + 0.06) / 2.0).abs() < 1e-6);
    }
}
