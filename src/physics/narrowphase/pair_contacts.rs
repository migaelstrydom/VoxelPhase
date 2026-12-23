//! What two body colliders make of each other: the contacts of one pair.

use nalgebra::Vector3;

use crate::collision::contact::ContactManifold;
use crate::collision::{dispatch, ShapeView, SurfaceView};
use crate::physics::collider::ColliderMaterial;
use crate::physics::collider_view::ColliderView;
use crate::physics::pipeline::pair::{PairHeader, PairManifold};

use super::collider_state::ColliderState;
use super::config::{ContactHorizon, NarrowphaseConfig};
use super::pair_caches::{PairCache, PairCaches, PairKey};
use super::speculative::{rewind_to_now, time_of_impact, MovingShape};
use super::triangle_contacts::convex_vs_triangles;

/// Makes the contacts of any pair of a pass's colliders.
///
/// It changes nothing it reads, so several threads can share one, each meeting
/// pairs of its own.
pub(super) struct PairMeeter<'a> {
    pub states: &'a [ColliderState],
    /// Per collider in `states`: whether it is in the speculative band.
    pub speculative: &'a [bool],
    pub config: &'a NarrowphaseConfig,
    pub horizon: ContactHorizon,
    pub caches: &'a PairCaches,
}

/// What some pairs, met in turn, came to.
#[derive(Default)]
pub(super) struct PairsMet {
    /// The manifolds of those that have contacts, in the pairs' order.
    pub manifolds: Vec<PairManifold>,
    /// What there is to remember of them.
    pub caches: Vec<(PairKey, PairCache)>,
}

impl PairMeeter<'_> {
    /// Meet each of `pairs`, indices into the pass's colliders.
    pub fn meet(&self, pairs: &[(usize, usize)]) -> PairsMet {
        let mut met = PairsMet::default();
        for &(i, j) in pairs {
            let (si, sj) = (&self.states[i], &self.states[j]);
            if si.body_handle == sj.body_handle || !si.filter.meets(&sj.filter) {
                continue;
            }
            let pair = match (si.view(), sj.view()) {
                (ColliderView::Convex(a), ColliderView::Convex(b)) => {
                    self.meet_convex((i, a), (j, b), &mut met.caches)
                }
                (ColliderView::Surface(surface), ColliderView::Convex(convex)) => {
                    self.meet_surface((i, surface), (j, convex))
                }
                (ColliderView::Convex(convex), ColliderView::Surface(surface)) => {
                    self.meet_surface((j, surface), (i, convex))
                }
                // Triangles do not meet triangles.
                (ColliderView::Surface(_), ColliderView::Surface(_)) => continue,
            };
            if !pair.manifold.is_empty() {
                met.manifolds.push(pair);
            }
        }
        met
    }

    /// Two convex colliders, starting from what is remembered of them and
    /// adding to `caches` what is worth remembering now.
    fn meet_convex(
        &self,
        (i, view_a): (usize, ShapeView),
        (j, view_b): (usize, ShapeView),
        caches: &mut Vec<(PairKey, PairCache)>,
    ) -> PairManifold {
        let (si, sj) = (&self.states[i], &self.states[j]);
        let contact_margin = self.config.contact_margin;

        let key = PairKey::new(si.collider_handle, sj.collider_handle);
        let mut cache = self.caches.recall(key);
        let manifold = dispatch::generate_manifold(
            &view_a,
            &view_b,
            contact_margin,
            Some(&mut cache.sat),
            Some(&mut cache.gjk),
        );
        if !cache.is_empty() {
            caches.push((key, cache));
        }

        // The solver takes normals from body A toward body B; the dispatch's
        // run from the higher-ranked shape.
        let (first, second) =
            if dispatch::shape_rank(view_a.shape) >= dispatch::shape_rank(view_b.shape) {
                ((si, view_a), (sj, view_b))
            } else {
                ((sj, view_b), (si, view_a))
            };

        let predict = manifold.is_empty()
            && (self.speculative[i] || self.speculative[j])
            && self
                .config
                .admits_speculative_pair((si.velocity - sj.velocity).magnitude(), self.horizon);
        let manifold = if predict {
            predict_pair_manifold(
                &first.0.moving(first.1),
                &second.0.moving(second.1),
                contact_margin,
                self.horizon.frame_dt(),
            )
        } else {
            debug_assert!(
                normals_point_from_a_to_b(first.0, second.0, &manifold),
                "Contact normal appears to point from B toward A for {:?} vs {:?}. \
                 This usually means the body_a/body_b ordering in PairHeader \
                 doesn't match the manifold's normal convention.",
                first.0.shape,
                second.0.shape,
            );
            manifold
        };
        PairManifold {
            header: make_pair_header(first.0, second.0),
            manifold,
        }
    }

    /// A triangle surface and a convex collider: the surface's triangles round
    /// the collider, met as terrain's are, with normals from the surface, whose
    /// body is body A, toward the collider.
    fn meet_surface(
        &self,
        (on, surface): (usize, SurfaceView),
        (by, convex): (usize, ShapeView),
    ) -> PairManifold {
        let travel: Option<Vector3<f32>> =
            self.speculative[by].then(|| self.states[by].velocity * self.horizon.frame_dt());
        PairManifold {
            header: make_pair_header(&self.states[on], &self.states[by]),
            manifold: convex_vs_triangles(&convex, travel, self.config.contact_margin, |query| {
                surface.patch(query)
            }),
        }
    }
}

/// Speculative contacts for a pair that is apart now but meets within
/// `frame_dt`: the manifold where it meets, rewound to the present with the gap
/// each point has still to close. Empty if the pair does not meet.
///
/// `first` and `second` are in the solver's A/B order. The manifold at the
/// meeting pose comes from the same dispatch as any other contact, so it has as
/// many points, and the same normal convention, as the contact the pair will
/// have once it arrives.
fn predict_pair_manifold(
    first: &MovingShape,
    second: &MovingShape,
    contact_margin: f32,
    frame_dt: f32,
) -> ContactManifold {
    let Some(t) = time_of_impact(first, second, frame_dt) else {
        return ContactManifold::empty();
    };
    let travel_first = first.velocity * (frame_dt * t);
    let travel_second = second.velocity * (frame_dt * t);
    let mut manifold = dispatch::generate_manifold(
        &first.view.moved(travel_first),
        &second.view.moved(travel_second),
        contact_margin,
        None,
        None,
    );
    rewind_to_now(&mut manifold, Some(travel_first), travel_second);
    manifold
}

/// Sanity check on the solver convention: the contact normal should roughly
/// point from collider `a` toward collider `b`. A flipped normal inverts the
/// impulse direction, causing penetration instead of separation.
///
/// Judged between the *collider* centres, not the bodies': a compound body's
/// origin can be metres from the child that is actually touching, and a
/// normal that is perfectly right for the child can point anywhere at all
/// relative to the body. The threshold is generous (-0.5 ≈ 120°) to allow
/// edge and corner contacts where the normal is perpendicular to the
/// centre-to-centre axis.
#[allow(dead_code)]
fn normals_point_from_a_to_b(
    a: &ColliderState,
    b: &ColliderState,
    manifold: &ContactManifold,
) -> bool {
    let ab = b.center - a.center;
    let length = ab.magnitude();
    if length < 1e-3 {
        return true;
    }
    manifold
        .points
        .iter()
        .all(|contact| contact.normal.dot(&ab) / length > -0.5)
}

/// Build a `PairHeader` from two collider states with combined material.
///
/// **A/B ordering invariant:** The solver convention is that contact normals
/// point from body_a toward body_b. The dispatch module's manifold functions
/// produce normals pointing from the first shape argument toward the second
/// (e.g. `sphere_obb_manifold(obb, sphere_center, ..)` → normal points OBB→sphere).
/// Callers must ensure that `a` corresponds to the shape that dispatch treats
/// as "first" — use `dispatch::shape_rank` to enforce this for mixed-type pairs.
/// Getting this wrong inverts the impulse direction and causes penetration.
fn make_pair_header(a: &ColliderState, b: &ColliderState) -> PairHeader {
    let (restitution, friction) = ColliderMaterial::combine(&a.material, &b.material);
    PairHeader {
        body_a: Some(a.body_handle),
        body_b: b.body_handle,
        collider_a: Some(a.collider_handle),
        collider_b: Some(b.collider_handle),
        restitution,
        friction,
        give: a.material.give + b.material.give,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::ConvexShape;
    use nalgebra::{Point3, UnitQuaternion};

    /// Verify that `shape_rank` produces the expected hierarchy:
    /// Box > Capsule > Sphere, matching the dispatch normal convention.
    #[test]
    fn shape_rank_hierarchy() {
        let sphere = ConvexShape::Sphere { radius: 1.0 };
        let capsule = ConvexShape::Capsule {
            half_height: 1.0,
            radius: 0.5,
        };
        let box_shape = ConvexShape::Box {
            half_extents: Vector3::new(1.0, 1.0, 1.0),
        };

        assert!(dispatch::shape_rank(&box_shape) > dispatch::shape_rank(&capsule));
        assert!(dispatch::shape_rank(&capsule) > dispatch::shape_rank(&sphere));
        assert!(dispatch::shape_rank(&box_shape) > dispatch::shape_rank(&sphere));
    }

    /// The critical invariant: when a capsule (lower broadphase index) collides
    /// with a box, the contact normal must point from body_a toward body_b.
    ///
    /// The broadphase may hand over the capsule as `si` and the box as `sj`.
    /// The normal from `obb_capsule_manifold` points OBB→capsule, so were the
    /// pair not ordered by `shape_rank`, with the capsule as body_a, it would
    /// point B→A — inverted — and drive the two together.
    #[test]
    fn capsule_box_pair_normal_points_a_to_b() {
        // Capsule at origin, box to the right — overlapping.
        let capsule_shape = ConvexShape::Capsule {
            half_height: 1.0,
            radius: 0.5,
        };
        let box_shape = ConvexShape::Box {
            half_extents: Vector3::new(0.5, 0.5, 0.5),
        };
        let rot = UnitQuaternion::identity();

        let capsule_center = Point3::new(0.0, 0.0, 0.0);
        let box_center = Point3::new(0.8, 0.0, 0.0);

        // Simulate broadphase putting capsule first (lower index).
        let view_capsule = ShapeView {
            center: capsule_center,
            rotation: rot,
            shape: &capsule_shape,
        };
        let view_box = ShapeView {
            center: box_center,
            rotation: rot,
            shape: &box_shape,
        };

        let manifold = dispatch::generate_manifold(&view_capsule, &view_box, 0.02, None, None);
        assert!(!manifold.is_empty(), "Should have contacts");

        // Apply the same ordering logic used in PairMeeter::meet_convex.
        let capsule_is_a = dispatch::shape_rank(&capsule_shape) >= dispatch::shape_rank(&box_shape);

        for cp in &manifold.points {
            let (pos_a, pos_b) = if capsule_is_a {
                (capsule_center, box_center)
            } else {
                (box_center, capsule_center)
            };
            let a_to_b = pos_b - pos_a;
            let dot = cp.normal.dot(&a_to_b);
            assert!(
                dot > 0.0,
                "Normal should point from body_a toward body_b. \
                 normal={:?}, a_to_b={:?}, dot={:.3}. \
                 capsule_is_a={}, which means body_a is {}.",
                cp.normal,
                a_to_b,
                dot,
                capsule_is_a,
                if capsule_is_a { "capsule" } else { "box" },
            );
        }
    }

    /// Same test for sphere-box pair.
    #[test]
    fn sphere_box_pair_normal_points_a_to_b() {
        let sphere_shape = ConvexShape::Sphere { radius: 0.5 };
        let box_shape = ConvexShape::Box {
            half_extents: Vector3::new(0.5, 0.5, 0.5),
        };
        let rot = UnitQuaternion::identity();

        let sphere_center = Point3::new(0.0, 0.0, 0.0);
        let box_center = Point3::new(0.8, 0.0, 0.0);

        let view_sphere = ShapeView {
            center: sphere_center,
            rotation: rot,
            shape: &sphere_shape,
        };
        let view_box = ShapeView {
            center: box_center,
            rotation: rot,
            shape: &box_shape,
        };

        let manifold = dispatch::generate_manifold(&view_sphere, &view_box, 0.02, None, None);
        assert!(!manifold.is_empty(), "Should have contacts");

        let sphere_is_a = dispatch::shape_rank(&sphere_shape) >= dispatch::shape_rank(&box_shape);

        for cp in &manifold.points {
            let (pos_a, pos_b) = if sphere_is_a {
                (sphere_center, box_center)
            } else {
                (box_center, sphere_center)
            };
            let dot = cp.normal.dot(&(pos_b - pos_a));
            assert!(
                dot > 0.0,
                "Normal should point from body_a toward body_b (dot={:.3})",
                dot,
            );
        }
    }
}
