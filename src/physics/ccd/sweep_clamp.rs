//! Sweep-and-clamp CCD: sweep each fast collider, clamp it to the earliest
//! impact, and solve the resulting contact.
//!
//! A collider is swept when it outruns contact generation — either across one
//! substep (`ccd_threshold`) or across the whole frame (`ccd_frame_coverage`,
//! since the narrowphase samples only once per frame) — AND the narrowphase
//! does not currently own the pair being swept. A pair with fresh narrowphase
//! contacts is the solver's to resolve; CCD only catches motion that would skip
//! past geometry entirely. Ownership is per pair, so a body resting on the
//! floor is still swept against everything else, and expires once the pair
//! outruns its frame-start manifold; see `NarrowphaseOwnership`. A body that
//! has been clamped is swept for the rest of its frame, however slow.
//!
//! ```text
//!   collect_candidates ─┬▶ static_sweep ──▶ terrain's triangles ─┐
//!      (policy)         ├▶ surface_sweep ─▶ static bodies'       ├▶ earliest ──▶ clamp ──▶ solve
//!                       │                   triangle surfaces    │  per body
//!                       └▶ dynamic_sweep ─▶ convex colliders ────┘
//!
//!   the first two share `triangle_sweep`, which knows only triangles
//! ```

use rustc_hash::FxHashSet;
use smallvec::{smallvec, SmallVec};

use crate::collision::contact::FeatureId;
use crate::collision::mesh::obb_patch::obb_patch_manifold;
use crate::collision::mesh::seam_filter::{filter_patch, COPLANAR_DOT};
use crate::collision::obb::Obb;
use crate::collision::ConvexShape;
use crate::collision::MeshPatch;
use crate::physics::collider_shape::ColliderShape;
use crate::physics::contact_event::{ContactEvent, ContactSource};
use crate::physics::handle::RigidBodyHandle;
use crate::physics::pipeline::pair::{SolverContact, SolverManifold};
use crate::physics::solver::ccd::solve_contacts;
use crate::physics::static_geometry::StaticGeometry;

use super::candidate::{collect_candidates_into, CcdCandidate};
use super::dynamic_sweep::DynamicSweep;
use super::patch_cache::SweptPatchCache;
use super::static_sweep::sweep_against_static;
use super::strategy::{CcdContext, CcdStrategy};
use super::surface_sweep::sweep_against_surfaces;
use super::swept_impact::{cold_solver_contact, SweptImpact};

pub struct SweepClampCcd {
    /// Static-geometry queries reused across the substeps of a frame.
    patch_cache: SweptPatchCache,
    /// Body-vs-body sweeping, holding its own broadphase scratch.
    dynamic: DynamicSweep,
    /// Impacts found this substep, as `(candidate index, impact)`.
    impacts: Vec<(usize, SweptImpact)>,
    /// Candidates collected this substep. Held across substeps for its
    /// capacity only; the contents are rebuilt every time.
    candidates: Vec<CcdCandidate>,
    /// Bodies clamped to an impact so far this frame.
    clamped: FxHashSet<RigidBodyHandle>,
}

impl SweepClampCcd {
    pub fn new() -> Self {
        Self {
            patch_cache: SweptPatchCache::new(),
            dynamic: DynamicSweep::new(),
            impacts: Vec::new(),
            candidates: Vec::new(),
            clamped: FxHashSet::default(),
        }
    }
}

impl Default for SweepClampCcd {
    fn default() -> Self {
        Self::new()
    }
}

impl CcdStrategy for SweepClampCcd {
    fn begin_frame(&mut self, substeps: u32) {
        self.patch_cache.begin_frame(substeps);
        self.clamped.clear();
    }

    fn run(
        &mut self,
        ctx: &mut CcdContext<'_>,
        dt: f32,
        static_geometry: &dyn StaticGeometry,
    ) -> u32 {
        let mut corrections = 0u32;

        let mut candidates = std::mem::take(&mut self.candidates);
        collect_candidates_into(ctx, dt, &self.clamped, &mut candidates);
        self.impacts.clear();
        for (index, candidate) in candidates.iter().enumerate() {
            if candidate.ignores_static {
                continue;
            }
            if let Some(impact) =
                sweep_against_static(candidate, static_geometry, &mut self.patch_cache)
            {
                self.impacts.push((index, impact));
            }
        }
        sweep_against_surfaces(ctx, &candidates, &mut self.impacts);
        self.dynamic
            .impacts_into(ctx, &candidates, &mut self.impacts);
        retain_earliest_per_body(&mut self.impacts);

        // Moved out so the resolve loop can borrow `self` mutably; handed
        // back at the end so its capacity survives to the next substep.
        let mut impacts = std::mem::take(&mut self.impacts);
        for (index, impact) in impacts.drain(..) {
            let candidate = &candidates[index];

            self.clamp_to_impact(ctx, candidate, &impact);
            self.clamped.insert(impact.clamped);
            let contacts =
                self.impact_contacts(candidate, &impact, static_geometry, ctx.contact_margin);

            let mut manifold = SolverManifold {
                header: impact.header,
                contacts,
            };
            for contact in &manifold.contacts {
                ctx.contact_events.push(ContactEvent::from_solver(
                    &manifold.header,
                    contact,
                    ContactSource::Ccd,
                ));
            }
            solve_contacts(
                ctx.bodies,
                std::slice::from_mut(&mut manifold),
                ctx.restitution_velocity_threshold,
            );
            ctx.impacts.record_solved(std::slice::from_ref(&manifold));
            ctx.hits.record_solved(
                &ctx.hit_config,
                std::slice::from_ref(&manifold),
                ctx.bodies,
                ctx.colliders,
                ctx.constraints,
                dt,
            );

            corrections += 1;
        }
        self.impacts = impacts;
        self.candidates = candidates;

        corrections
    }
}

impl SweepClampCcd {
    /// Rewind the impacted body to where it was at the time of impact.
    fn clamp_to_impact(
        &self,
        ctx: &mut CcdContext<'_>,
        candidate: &CcdCandidate,
        impact: &SweptImpact,
    ) {
        if let Some(body) = ctx.bodies.get_mut(impact.clamped.0) {
            body.set_position(candidate.body_position_at(impact.toi));
            body.set_rotation(impact.clamped_rotation);
        }
    }

    /// Turn an impact into the contacts the solver will resolve.
    ///
    /// A single swept point is enough to stop a sphere, but a box clamped
    /// against triangles needs a full manifold or it pivots about the one
    /// point it was given. The clamp can leave it just clear of them, where
    /// the manifold is empty: the swept point then stands in, so the impact
    /// is still resolved rather than silently dropped.
    fn impact_contacts(
        &self,
        candidate: &CcdCandidate,
        impact: &SweptImpact,
        static_geometry: &dyn StaticGeometry,
        contact_margin: f32,
    ) -> SmallVec<[SolverContact; 4]> {
        let ColliderShape::Convex(ConvexShape::Box { half_extents }) = &candidate.shape else {
            return smallvec![single_point_contact(impact)];
        };
        let view = candidate.view_at(impact.toi);
        let obb = Obb::new(view.center, view.rotation, *half_extents);
        impact
            .struck
            .patch(&view.query_aabb(contact_margin), static_geometry)
            .map(|patch| box_contacts(&obb, &patch, contact_margin))
            .filter(|contacts| !contacts.is_empty())
            .unwrap_or_else(|| smallvec![single_point_contact(impact)])
    }
}

/// The contacts of a box clamped where it met the triangles of `patch`, by
/// the mesh pipeline: accurate normals across every face it touches.
fn box_contacts(obb: &Obb, patch: &MeshPatch, contact_margin: f32) -> SmallVec<[SolverContact; 4]> {
    let filtered = filter_patch(patch, COPLANAR_DOT);
    obb_patch_manifold(obb, &filtered, contact_margin)
        .points
        .into_iter()
        .map(|cp| cold_solver_contact(cp.point, cp.normal, cp.raw_normal, 0.0, 0.0, cp.feature_id))
        .collect()
}

/// The swept hit itself, as a solver contact.
fn single_point_contact(impact: &SweptImpact) -> SolverContact {
    cold_solver_contact(
        impact.point,
        impact.normal,
        impact.normal,
        0.0,
        0.0,
        FeatureId::SINGLE,
    )
}

/// Keep only each candidate's earliest impact, in time-of-impact order.
///
/// A body can find several impacts in one substep — the terrain sweep and the
/// body sweep are independent, one sweep can meet two obstacles, and a
/// compound body is swept once per collider, each one a candidate of its own.
/// But a body can only be rewound to one point in time. Clamping it more than
/// once leaves it wherever the last impact happened to put it, which for any
/// impact but the earliest is somewhere it never reached, and applies an
/// impulse for a collision that never happened.
///
/// This does mean a body that genuinely meets two obstacles at once — the
/// inside of a corner — resolves against one of them per substep, and needs
/// the next substep for the other. Sorting earliest-first is what makes that
/// harmless: the obstacle it would have reached first is the one it stops on.
///
/// For a single collider, reaching the multi-impact case is harder than it
/// sounds: two obstacles in a line cannot both be hit, since reaching the
/// second means already being inside the first. A compound reaches it easily:
/// a brick-built boulder landing fast meets the ground with several bricks in
/// the same substep.
fn retain_earliest_per_body(impacts: &mut Vec<(usize, SweptImpact)>) {
    if impacts.len() < 2 {
        return;
    }
    impacts.sort_by(|(_, a), (_, b)| a.toi.total_cmp(&b.toi));

    let mut resolved = FxHashSet::default();
    impacts.retain(|(_, impact)| resolved.insert(impact.clamped));
}

#[cfg(test)]
mod tests {
    use crate::physics::collider::HARD_GIVE;
    use nalgebra::{Point3, UnitQuaternion, Vector3};

    use crate::physics::pipeline::pair::PairHeader;

    use super::super::swept_impact::Struck;
    use super::*;

    fn body(idx: usize) -> RigidBodyHandle {
        RigidBodyHandle(generational_arena::Index::from_raw_parts(idx, 0))
    }

    fn impact(candidate: usize, toi: f32) -> (usize, SweptImpact) {
        (
            candidate,
            SweptImpact {
                header: PairHeader {
                    body_a: None,
                    body_b: body(candidate),
                    collider_a: None,
                    collider_b: None,
                    restitution: 0.0,
                    friction: 0.0,
                    give: HARD_GIVE,
                },
                toi,
                point: Point3::origin(),
                normal: Vector3::y(),
                clamped: body(candidate),
                clamped_rotation: UnitQuaternion::identity(),
                struck: Struck::StaticGeometry,
            },
        )
    }

    fn survivors(mut impacts: Vec<(usize, SweptImpact)>) -> Vec<(usize, f32)> {
        retain_earliest_per_body(&mut impacts);
        impacts.into_iter().map(|(i, im)| (i, im.toi)).collect()
    }

    /// An impact found by `candidate`, a collider of body `owner`.
    fn impact_of(candidate: usize, owner: usize, toi: f32) -> (usize, SweptImpact) {
        let (index, mut found) = impact(candidate, toi);
        found.header.body_b = body(owner);
        found.clamped = body(owner);
        (index, found)
    }

    #[test]
    fn a_candidate_keeps_only_its_earliest_impact() {
        let impacts = vec![impact(0, 0.8), impact(0, 0.2), impact(0, 0.5)];
        assert_eq!(survivors(impacts), vec![(0, 0.2)]);
    }

    #[test]
    fn distinct_candidates_all_survive_in_time_order() {
        let impacts = vec![impact(1, 0.9), impact(0, 0.1), impact(2, 0.5)];
        assert_eq!(survivors(impacts), vec![(0, 0.1), (2, 0.5), (1, 0.9)]);
    }

    /// Two colliders of one compound both hit in a substep: the body is
    /// rewound once, to the earlier.
    #[test]
    fn a_compound_keeps_only_its_earliest_impact_across_its_colliders() {
        let impacts = vec![impact_of(0, 7, 0.6), impact_of(1, 7, 0.3), impact(2, 0.5)];
        assert_eq!(survivors(impacts), vec![(1, 0.3), (2, 0.5)]);
    }

    #[test]
    fn a_lone_impact_is_left_alone() {
        assert_eq!(survivors(vec![impact(0, 0.4)]), vec![(0, 0.4)]);
    }
}
