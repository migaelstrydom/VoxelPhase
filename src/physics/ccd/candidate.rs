//! Which colliders need sweeping this substep, and where they moved.
//!
//! A candidate is one collider's motion over one substep, packaged so the
//! sweeps do not need the body arena. Selecting them is a policy question —
//! which motion is fast enough to outrun contact generation, and which pairs
//! the solver already owns — kept separate from the geometry of sweeping.

use nalgebra::{Point3, UnitQuaternion, Vector3};
use rustc_hash::FxHashSet;
use smallvec::SmallVec;

use crate::collision::shape_view::ShapeView;
use crate::collision::{ConvexShape, AABB};
use crate::physics::collider::ColliderMaterial;
use crate::physics::collider_shape::ColliderShape;
use crate::physics::collision_filter::CollisionFilter;
use crate::physics::handle::{ColliderHandle, RigidBodyHandle};

use super::ownership::{pair_separation, ContactPairKey};
use super::strategy::CcdContext;

/// One collider's motion across a substep, and what it takes to sweep it.
pub(super) struct CcdCandidate {
    pub body_handle: RigidBodyHandle,
    /// Identifies this candidate's cached sweep region.
    pub collider_handle: ColliderHandle,
    /// Bounding-sphere radius of the shape, the scale every CCD gate is
    /// measured against.
    pub radius: f32,
    /// Minimum travel into a surface over the substep for a hit to count as
    /// tunnelling rather than a graze along a surface the solver already
    /// handles: a frame of it carries the collider past the contact margin,
    /// and the once-per-frame narrowphase will not see the surface before
    /// then.
    pub min_approach: f32,
    pub shape: ConvexShape,
    pub material: ColliderMaterial,
    /// Which other colliders it meets.
    pub filter: CollisionFilter,
    pub pre_body_pos: Point3<f32>,
    pub post_body_pos: Point3<f32>,
    /// The body's orientation where the substep starts.
    pub pre_rot: UnitQuaternion<f32>,
    /// The body's orientation where the substep ends.
    pub post_rot: UnitQuaternion<f32>,
    /// How the collider is turned on its body.
    pub local_rot: UnitQuaternion<f32>,
    pub pre_center: Point3<f32>,
    pub post_center: Point3<f32>,
    /// Whether to sweep it against the static geometry: not if its body passes
    /// through that, nor while the narrowphase owns its contact with it.
    pub sweeps_static: bool,
}

impl CcdCandidate {
    /// Where this collider's body sits at time `t` through the substep.
    pub fn body_position_at(&self, t: f32) -> Point3<f32> {
        self.pre_body_pos + (self.post_body_pos - self.pre_body_pos) * t
    }

    /// Where this collider's centre sits at time `t` through the substep.
    pub fn center_at(&self, t: f32) -> Point3<f32> {
        self.pre_center + (self.post_center - self.pre_center) * t
    }

    /// How far the collider moves over the substep.
    pub fn displacement(&self) -> Vector3<f32> {
        self.post_center - self.pre_center
    }

    /// The box round the collider's bounding sphere over its whole path.
    pub fn swept_region(&self) -> AABB {
        let reach = Vector3::repeat(self.radius);
        AABB::new(
            self.pre_center.inf(&self.post_center) - reach,
            self.pre_center.sup(&self.post_center) + reach,
        )
    }

    /// The collider's shape where the substep starts.
    pub fn pre_view(&self) -> ShapeView<'_> {
        ShapeView {
            center: self.pre_center,
            rotation: self.pre_rot * self.local_rot,
            shape: &self.shape,
        }
    }

    /// The collider's shape at time `t` through the substep.
    pub fn view_at(&self, t: f32) -> ShapeView<'_> {
        ShapeView {
            center: self.center_at(t),
            rotation: self.rotation_at(t) * self.local_rot,
            shape: &self.shape,
        }
    }

    /// The body's orientation at time `t` through the substep.
    pub fn rotation_at(&self, t: f32) -> UnitQuaternion<f32> {
        self.pre_rot.slerp(&self.post_rot, t)
    }
}

/// Whether the solver already holds the contact of `candidate` with
/// `collider` of `body`.
pub(super) fn narrowphase_owns(
    ctx: &CcdContext<'_>,
    candidate: &CcdCandidate,
    body: RigidBodyHandle,
    collider: ColliderHandle,
) -> bool {
    let key = ContactPairKey::new(candidate.collider_handle, collider);
    pair_separation(ctx.bodies, Some(body), candidate.body_handle).is_some_and(|separation| {
        ctx.narrowphase_ownership
            .owns(key, separation, candidate.radius * ctx.ccd_threshold)
    })
}

/// Collect every collider whose motion this substep warrants a sweep.
///
/// Skips static and sleeping bodies, which have no motion to sweep. A collider
/// whose contact with the terrain the narrowphase still owns is marked not to
/// be swept against it: that would resolve the same contact twice.
///
/// A body in `clamped`, stopped at an impact earlier this frame, is swept
/// however slow that left it: the narrowphase made no contact where it was
/// stopped, so nothing else holds it there until the next frame's.
pub(super) fn collect_candidates_into(
    ctx: &CcdContext<'_>,
    dt: f32,
    clamped: &FxHashSet<RigidBodyHandle>,
    out: &mut Vec<CcdCandidate>,
) {
    out.clear();
    out.extend(
        ctx.bodies
            .iter()
            .filter(|(idx, body)| {
                if body.is_static() {
                    return false;
                }
                if let Some(sleeping) = ctx.sleeping {
                    return !sleeping.contains(&RigidBodyHandle(*idx));
                }
                true
            })
            .flat_map(|(idx, body)| {
                let handle = RigidBodyHandle(idx);
                let speed = body.linear_velocity().magnitude();
                let was_clamped = clamped.contains(&handle);
                let &(pre_pos, pre_rot) = match ctx.pre_states.get(&idx) {
                    Some(s) => s,
                    None => return SmallVec::new(),
                };
                let post_pos = body.position();
                let post_rot = body.rotation();

                let mut found = SmallVec::<[CcdCandidate; 4]>::new();
                for collider_handle in body.colliders() {
                    let Some(collider) = ctx.colliders.get(collider_handle.0) else {
                        continue;
                    };
                    let shape = match collider.shape() {
                        ColliderShape::Convex(shape) => shape,
                        // A triangle surface on a body that can move meets
                        // nothing, so it has nothing to tunnel through.
                        ColliderShape::Surface(_) => continue,
                    };
                    let radius = shape.bounding_radius();
                    let ccd_travel = radius * ctx.ccd_threshold;
                    // Two independent ways to outrun contact generation: a single
                    // substep long enough to skip past geometry, or a whole frame
                    // of travel that the once-per-frame narrowphase cannot bracket.
                    let frame_travel = speed * dt * ctx.substeps_per_frame as f32;
                    let needs_ccd = was_clamped
                        || speed * dt > ccd_travel
                        || frame_travel > radius * ctx.ccd_frame_coverage;
                    if !needs_ccd {
                        continue;
                    }
                    // The solver owns this collider's contact with the terrain only
                    // while its frame-start manifold still describes where the
                    // collider is. Released once it has drifted a CCD travel window
                    // away from that anchor. Ownership of any *other* pair this
                    // collider is in says nothing about the terrain.
                    let terrain_pair = ContactPairKey::against_static(*collider_handle);
                    let terrain_is_owned =
                        ctx.narrowphase_ownership
                            .owns(terrain_pair, post_pos.coords, ccd_travel);
                    let pre_center = Point3::from(
                        collider
                            .world_transform(pre_pos, pre_rot)
                            .translation
                            .vector,
                    );
                    let post_center = Point3::from(
                        collider
                            .world_transform(post_pos, post_rot)
                            .translation
                            .vector,
                    );
                    found.push(CcdCandidate {
                        body_handle: handle,
                        collider_handle: *collider_handle,
                        radius,
                        min_approach: ctx.contact_margin / ctx.substeps_per_frame.max(1) as f32,
                        shape: shape.clone(),
                        material: *collider.material(),
                        filter: *collider.filter(),
                        pre_body_pos: pre_pos,
                        post_body_pos: post_pos,
                        pre_rot,
                        post_rot,
                        local_rot: collider.offset().rotation,
                        pre_center,
                        post_center,
                        sweeps_static: !body.ignores_static() && !terrain_is_owned,
                    });
                }
                found
            }),
    );
}
