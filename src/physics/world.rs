//! Physics world containing all simulation state.

use std::sync::{Arc, Mutex};
use std::time::Instant;

use generational_arena::Arena;
use nalgebra::{Isometry3, Matrix3, Point3, UnitQuaternion, UnitVector3, Vector3};
use rustc_hash::{FxHashMap, FxHashSet};

use super::atmosphere::Atmosphere;
use super::body::{BodyDrive, BodyType, RigidBody, RigidBodyDesc, SupportDrive};
use super::bulk::{self, EnvelopePart};
use super::ccd::{
    pair_separation, CcdContext, CcdStrategy, ContactPairKey, NarrowphaseOwnership, SweepClampCcd,
};
use super::collider::{Collider, ColliderDesc};
use super::collider_bounds::{ColliderBounds, BOUNDS_MARGIN};
use super::collider_shape::{ColliderShape, SolidSurface};
use super::collision_filter::{CollisionFilter, Layers};
use super::constraint::ball_joint;
use super::constraint::suspension::{
    cast_suspension, Suspension, SuspensionDesc, SuspensionReadout,
};
use super::constraint::types::Constraint;
use super::constraint::{ConstraintHandle, ConstraintKind};
use super::contact_event::{ContactEvent, ContactSource};
use super::contact_work::ContactWorkLedger;
use super::debug::{PhysicsDebugConfig, PhysicsDebugger};
use super::drive::{
    apply_allowances, stamp_non_support_grip, AllowanceCommand, AllowanceLedger, AllowanceUsage,
    DriveCommand, ReactionAnchor, SupportConfig, SupportResolver, SupportSets, TractionLedger,
    TractionPlanner, TractionUsage,
};
use super::fluid_drag::DragArea;
use super::force_provider::{ForceContext, ForceOutput, MediumDrag, SubstepForceProvider};
use super::grounding::{GroundedBodies, GroundingDetector};
use super::handle::{ColliderHandle, RigidBodyHandle};
use super::hit::{Hit, HitConfig, HitRecorder, Shove};
use super::impact::ImpactLedger;
use super::impulses::PhysicsImpulse;
use super::narrowphase::{
    generate_dynamic_contacts, generate_static_contacts, ContactHorizon, ContactScope,
    NarrowphaseConfig, NarrowphaseWorkBuffer, PairCaches, SpeculativeConfig,
};
use super::pipeline::integration::{integrate_bodies, integrate_forces};
use super::pipeline::manifold::ManifoldCache;
use super::pipeline::normal_smoothing::NormalSmoothingConfig;
use super::pipeline::pair::SolverManifold;
use super::pressure;
use super::profile::{FrameProfile, PhysicsStage};
use super::ray_cast::ray_vs_collider;
use super::shape_changes::ShapeChanges;
use super::silhouette;
use super::sleep::{SleepManager, SleepManagerConfig};
use super::solver::{ConstraintSolver, ManifoldConditioner, ManifoldConditions, PgsNgsSolver};
use super::sphere_cast::{CastObstacles, SphereCast, SphereCastHit};
use super::split::{BodyTraits, Split};
use super::static_geometry::StaticGeometry;
use super::sweep::{BodySweep, SweepObstacle};
use crate::collision::shape_view::ShapeView;
use crate::collision::{ConvexShape, TriangleSurface, AABB};
use crate::debug::DebugLines;
use crate::physics::ShockPropagationConditioner;
use crate::sensing::{ProbeHit, ProbeTarget};

/// Configuration for the physics simulation.
#[derive(Debug, Clone)]
pub struct PhysicsConfig {
    /// Gravity acceleration vector.
    pub gravity: Vector3<f32>,
    /// The air every body moves through.
    pub atmosphere: Atmosphere,
    /// Minimum approach speed for restitution to apply. Below this threshold,
    /// restitution is zeroed to prevent micro-bouncing at resting contacts.
    pub restitution_velocity_threshold: f32,
    /// Margin added to collision queries so the narrowphase detects contacts
    /// slightly before geometric overlap. Contacts within the margin skin
    /// receive velocity-only correction (depth=0); actual penetrations get
    /// position correction.
    pub contact_margin: f32,
    /// Per-substep CCD activation threshold. A body requires CCD when:
    /// `|linear_velocity| * substep_dt > radius * ccd_threshold`.
    /// Below this, the narrowphase handles contacts; above, CCD sweeps
    /// prevent tunneling. Together with `ccd_frame_coverage` it sets the
    /// ceiling of speculative contact generation, which covers the band below
    /// where either gate fires.
    ///
    /// See `ccd_frame_coverage` for the frame-level gate that catches bodies
    /// slow enough to pass this test yet fast enough to outrun the
    /// once-per-frame narrowphase.
    pub ccd_threshold: f32,
    /// Frame-level CCD activation, as a multiple of the collider radius.
    ///
    /// The narrowphase samples once per frame, so what it can miss is set by
    /// travel over the *whole* frame, not one substep. Two consecutive frame
    /// samples of a sphere of radius `r` still bracket any plane between them
    /// while the frame travel stays under `2r`; above that a surface can pass
    /// between samples undetected. The default sits below that limit for
    /// slack, since the bracketing argument is exact only for planes and
    /// degrades on small or angled triangles.
    ///
    /// Independent of `ccd_threshold`, which is per-substep: a body activates
    /// CCD if *either* gate trips.
    pub ccd_frame_coverage: f32,
    /// Frames without a narrowphase refresh before a manifold point is pruned.
    pub manifold_max_age: u8,
    /// When true, sort manifold output contacts for deterministic solver ordering.
    ///
    /// This is primarily intended for reproducible tests and diagnostics.
    pub deterministic_contact_ordering: bool,
    /// Configuration for smoothing matched contact normals.
    pub normal_smoothing: NormalSmoothingConfig,
    /// Configuration for what counts as a contact holding a body up.
    pub support: SupportConfig,
    /// Allow warm-start when raw depth exceeds this (can be negative).
    pub warm_start_depth_slop: f32,
    /// Enable speculative contacts to cover the band of speeds beneath CCD.
    pub enable_speculative_contacts: bool,
    /// Minimum linear speed required for speculative contact generation.
    pub speculative_min_speed: f32,
    /// Multiplier for contact_margin when gating speculative contacts.
    pub speculative_margin_multiplier: f32,
    /// Predict a pair of bodies only when they close on each other fast enough
    /// to outrun the contact margin, rather than whenever either is fast.
    ///
    /// On: a pair whose relative speed is under the band's floor (0.04 m a
    /// frame by default — 2.4 m/s at 60 Hz) gets no speculative contact, even
    /// if both bodies are moving fast, like two fragments flying off a blast
    /// together. If such a pair does collide, the discrete margin catches it
    /// as it would any slow pair, and it can overlap by up to the floor less
    /// the margin — about 0.02 m — before the solver pushes it out. Measured
    /// on a 704-body igloo blast: body-pair narrowphase 0.262 → 0.235 ms mean,
    /// 0.84 → 0.65 ms p95, with no change to the result.
    ///
    /// Off: every pair with a body in the speculative band is predicted, so no
    /// pair in the band overlaps, at the cost of a time-of-impact search for
    /// pairs that can barely close on each other.
    ///
    /// Only an approximation when on; the bounding-sphere test that also skips
    /// searches is exact and is not affected by this flag.
    pub speculative_relative_speed_gate: bool,
    /// Configuration for the sleep system.
    pub sleep: SleepManagerConfig,
    /// When a contact is a hit.
    pub hits: HitConfig,
    /// Debug rendering configuration.
    pub debug: PhysicsDebugConfig,
}

impl PhysicsConfig {
    /// The world's down direction: gravity, normalised.
    ///
    /// `None` in a world with no gravity, where "down" is not a question the
    /// configuration can answer. Callers that need an up axis — the drive's
    /// stand-in for a support normal until the Support Set exists — read it
    /// here rather than writing a literal `Vector3::y()`.
    pub fn gravity_direction(&self) -> Option<UnitVector3<f32>> {
        UnitVector3::try_new(self.gravity, 1e-6)
    }

    /// Project the narrowphase's slice of this config.
    ///
    /// Built fresh each frame rather than stored, so the narrowphase can never
    /// drift out of step with a `PhysicsConfig` mutated between frames.
    pub fn narrowphase(&self) -> NarrowphaseConfig {
        NarrowphaseConfig {
            contact_margin: self.contact_margin,
            speculative: SpeculativeConfig {
                enabled: self.enable_speculative_contacts,
                min_speed: self.speculative_min_speed,
                margin_multiplier: self.speculative_margin_multiplier,
                relative_speed_gate: self.speculative_relative_speed_gate,
                ccd_threshold: self.ccd_threshold,
                ccd_frame_coverage: self.ccd_frame_coverage,
            },
        }
    }
}

impl Default for PhysicsConfig {
    fn default() -> Self {
        Self {
            gravity: Vector3::new(0.0, -9.81, 0.0),
            atmosphere: Atmosphere::AIR,
            restitution_velocity_threshold: 0.3,
            contact_margin: 0.02,
            ccd_threshold: 0.5,
            ccd_frame_coverage: 1.5,
            manifold_max_age: 3,
            deterministic_contact_ordering: false,
            normal_smoothing: NormalSmoothingConfig::default(),
            support: SupportConfig::default(),
            warm_start_depth_slop: 0.02,
            enable_speculative_contacts: true,
            speculative_min_speed: 1.0,
            speculative_margin_multiplier: 2.0,
            speculative_relative_speed_gate: true,
            sleep: SleepManagerConfig::default(),
            hits: HitConfig::default(),
            debug: PhysicsDebugConfig::default(),
        }
    }
}

/// The physics simulation world.
///
/// Owns all rigid bodies, colliders, and joints. Provides a handle-based API
/// for creating and manipulating physics objects.
pub struct PhysicsWorld {
    config: PhysicsConfig,
    bodies: Arena<RigidBody>,
    colliders: Arena<Collider>,
    manifold_cache: ManifoldCache,
    last_contacts: Vec<ContactEvent>,
    /// Normal impulses delivered to each body this frame.
    impacts: ImpactLedger,
    /// Contacts that closed fast this frame.
    hits: HitRecorder,
    /// What this frame's blasts gave each body.
    shoves: Vec<Shove>,
    /// Work contacts did on each body this frame, when an audit asks for it.
    contact_work: ContactWorkLedger,
    debugger: PhysicsDebugger,
    frame_index: u64,
    sleep_manager: SleepManager,
    /// Classifies contacts into per-body Support Sets.
    support_resolver: SupportResolver,
    /// Turns support-anchored commands into per-contact tangential targets.
    traction_planner: TractionPlanner,
    /// The Support Sets the frame's active manifolds were classified into.
    ///
    /// Held for the frame because three things read the same classification —
    /// the grip stamp, the traction plan and the gain ledger — and a
    /// `ContactSite` is only meaningful against the slice it came from.
    frame_supports: SupportSets,
    /// What the drive gain spent, per body. Instrumentation only.
    traction_ledger: TractionLedger,
    /// What each body's allowance has conjured, per `physics::drive::allowance`.
    allowance_ledger: AllowanceLedger,
    /// Projects Support Sets to the grounded set, carrying sleeping bodies.
    grounding_detector: GroundingDetector,
    /// User-defined constraints (persistent across frames).
    constraints: Arena<Constraint>,
    /// Constraint solver (velocity + position correction for contacts and joints).
    solver: Box<dyn ConstraintSolver + Send + Sync>,
    /// Manifold conditioner (reordering + per-manifold metadata like shock scales).
    conditioner: Box<dyn ManifoldConditioner + Send + Sync>,
    /// Per-manifold conditions produced by the conditioner, reused across substeps.
    manifold_conditions: ManifoldConditions,
    /// Continuous collision detection strategy.
    /// Wrapped in `Option` so it can be temporarily taken during `substep()`
    /// to avoid self-referential borrows (the strategy needs mutable access
    /// to bodies/contacts while being a field of the same struct).
    ccd: Option<Box<dyn CcdStrategy + Send + Sync>>,
    /// Active solver manifolds from the most recent `update_contacts()` call,
    /// reused across multiple `substep()` calls.
    cached_active_manifolds: Vec<SolverManifold>,
    /// All solver manifolds (including sleeping), for asking who holds whom up.
    cached_all_manifolds: Vec<SolverManifold>,
    /// The sleepers the solver takes for ground this frame.
    solved_as_ground: Vec<RigidBodyHandle>,
    /// Bodies with static narrowphase contacts, excluded from CCD until they
    /// integrate away from the position the contacts were generated at.
    narrowphase_ownership: NarrowphaseOwnership,
    /// Substeps the caller will run for the current frame, as declared to
    /// `update_contacts()`. Sizes the frame-level CCD gate and the CCD query
    /// cache's lookahead.
    substeps_this_frame: u32,
    /// How long the last substep was, s: what an impulse of its solve is
    /// divided by to give a force.
    last_substep_dt: Option<f32>,
    /// Substeps run since the frame's contacts were updated, so the
    /// edge-triggered half of a drive command fires exactly once per frame.
    substeps_taken: u32,
    /// Whether a substep has solved impulses the manifold cache has not been
    /// given yet. The cache is read once a frame, by the next
    /// `update_contacts()`, so it is written once: after the frame's last
    /// substep, or by that next update if the caller ran fewer.
    manifold_cache_stale: bool,
    /// Where the collision tests of each pair of bodies start from.
    pair_caches: PairCaches,
    /// Reusable work buffer for dynamic narrowphase (avoids per-frame allocation).
    narrowphase_work_buffer: NarrowphaseWorkBuffer,
    /// Where the current frame's time went, stage by stage.
    profile: FrameProfile,
    /// Bumped by everything that can move, make or remove a collider: a
    /// step, a body moved or handed out mutably, a collider attached or
    /// detached. The scene queries' bounds are taken afresh after a bump.
    pose_epoch: u64,
    /// The colliders' bounds as of `pose_epoch`, for scene queries. Behind
    /// a lock because queries take `&self` and refresh it lazily.
    collider_bounds: Mutex<ColliderBounds>,
    /// Where colliders have lately been detached or reshaped.
    shape_changes: ShapeChanges,
}

impl PhysicsWorld {
    pub fn new(config: PhysicsConfig) -> Self {
        Self::with_components(
            config,
            Box::new(PgsNgsSolver::default()),
            Box::new(ShockPropagationConditioner::default()),
            Box::new(SweepClampCcd::default()),
        )
    }

    /// Create a physics world with a specific constraint solver.
    pub fn with_solver(
        config: PhysicsConfig,
        solver: Box<dyn ConstraintSolver + Send + Sync>,
    ) -> Self {
        Self::with_components(
            config,
            solver,
            Box::new(ShockPropagationConditioner::default()),
            Box::new(SweepClampCcd::default()),
        )
    }

    /// Create a physics world with specific solver, conditioner, and CCD strategy.
    pub fn with_components(
        config: PhysicsConfig,
        solver: Box<dyn ConstraintSolver + Send + Sync>,
        conditioner: Box<dyn ManifoldConditioner + Send + Sync>,
        ccd: Box<dyn CcdStrategy + Send + Sync>,
    ) -> Self {
        let manifold_cache = ManifoldCache::new(
            config.manifold_max_age,
            config.warm_start_depth_slop,
            config.normal_smoothing,
        );
        let sleep_manager = SleepManager::new(config.sleep);
        let support_resolver = SupportResolver::new(config.support);
        let grounding_detector = GroundingDetector::new();
        let debugger = PhysicsDebugger::new(config.debug.clone());
        Self {
            config,
            bodies: Arena::new(),
            colliders: Arena::new(),
            manifold_cache,
            last_contacts: Vec::new(),
            impacts: ImpactLedger::default(),
            hits: HitRecorder::default(),
            shoves: Vec::new(),
            contact_work: ContactWorkLedger::default(),
            debugger,
            frame_index: 0,
            sleep_manager,
            support_resolver,
            traction_planner: TractionPlanner,
            frame_supports: SupportSets::default(),
            traction_ledger: TractionLedger::default(),
            allowance_ledger: AllowanceLedger::default(),
            grounding_detector,
            constraints: Arena::new(),
            solver,
            conditioner,
            manifold_conditions: ManifoldConditions::new(),
            ccd: Some(ccd),
            cached_active_manifolds: Vec::new(),
            cached_all_manifolds: Vec::new(),
            solved_as_ground: Vec::new(),
            narrowphase_ownership: NarrowphaseOwnership::new(),
            substeps_this_frame: 1,
            last_substep_dt: None,
            substeps_taken: 0,
            manifold_cache_stale: false,
            pair_caches: PairCaches::default(),
            narrowphase_work_buffer: NarrowphaseWorkBuffer::new(),
            profile: FrameProfile::default(),
            pose_epoch: 0,
            collider_bounds: Mutex::new(ColliderBounds::default()),
            shape_changes: ShapeChanges::default(),
        }
    }

    /// Get the physics configuration.
    pub fn config(&self) -> &PhysicsConfig {
        &self.config
    }

    /// Get the physics debugger.
    pub fn debugger(&self) -> &PhysicsDebugger {
        &self.debugger
    }

    /// Build the debugger's contact snapshot each frame from now on (or stop).
    pub fn keep_contact_snapshot(&mut self, keep: bool) {
        self.debugger.keep_contact_snapshot(keep);
    }

    pub fn sleeping_bodies(&self) -> Vec<RigidBodyHandle> {
        if !self.config.sleep.enabled {
            return Vec::new();
        }
        self.sleep_manager.sleeping_snapshot().into_iter().collect()
    }

    /// Check whether a body is currently sleeping.
    pub fn is_sleeping(&self, handle: RigidBodyHandle) -> bool {
        self.sleep_manager.is_sleeping(handle)
    }

    /// Wake a sleeping body due to an external environmental change
    /// (e.g. water surface moved under it). No-op if the body is already awake
    /// or doesn't exist.
    pub fn wake_body(&mut self, handle: RigidBodyHandle) {
        self.sleep_manager.wake_body(handle);
    }

    /// Let a body pass through static geometry, or stop it doing so, waking
    /// it: what it rests on has changed. Stopped where it stands in static
    /// geometry, it is bedded there: held, and not pushed out.
    ///
    /// Returns false if the handle refers to no body.
    pub fn set_ignores_static(&mut self, handle: RigidBodyHandle, ignores: bool) -> bool {
        let Some(body) = self.body_mut(handle) else {
            return false;
        };
        let met_static = body.meets_static();
        body.set_ignores_static(ignores);
        if !met_static {
            self.bed(handle);
        }
        self.wake_body(handle);
        true
    }

    /// Bed the colliders of `handle`, which is about to meet static geometry
    /// it did not meet before, as deep in it as they are found to stand. One
    /// that still does not meet it is bedded when it does.
    fn bed(&mut self, handle: RigidBodyHandle) {
        let Some(body) = self.bodies.get(handle.0).filter(|b| b.meets_static()) else {
            return;
        };
        for collider in body.colliders() {
            if let Some(collider) = self.colliders.get_mut(collider.0) {
                collider.set_bedding(f32::INFINITY);
            }
        }
    }

    /// Bed `collider` in static geometry no deeper than `cut_from` was, the
    /// collider it is a piece of, now detached.
    pub fn bed_as(&mut self, collider: ColliderHandle, cut_from: &Collider) {
        if let Some(collider) = self.colliders.get_mut(collider.0) {
            collider.set_bedding(cut_from.bedding());
        }
    }

    /// Apply an instantaneous linear impulse to one body, waking it.
    ///
    /// Prefer this over `body_mut(h).apply_impulse(..)`. The body-level methods
    /// know nothing about the sleep manager, so an impulse applied through them
    /// lands on a sleeping body's velocity and is then ignored — the body sits
    /// there accumulating speed it never uses until something else wakes it.
    /// Waking belongs with the impulse, not with the caller's memory.
    ///
    /// Returns false if the handle refers to no body.
    pub fn apply_impulse(&mut self, handle: RigidBodyHandle, impulse: Vector3<f32>) -> bool {
        let Some(body) = self.body_mut(handle) else {
            return false;
        };
        body.apply_impulse(impulse);
        self.wake_body(handle);
        true
    }

    /// Apply an instantaneous impulse to one body at a world point, which
    /// also turns it about its centre, waking it. See
    /// [`apply_impulse`](Self::apply_impulse) for why this exists.
    ///
    /// Returns false if the handle refers to no body.
    pub fn apply_impulse_at_point(
        &mut self,
        handle: RigidBodyHandle,
        impulse: Vector3<f32>,
        point: Point3<f32>,
    ) -> bool {
        let Some(body) = self.body_mut(handle) else {
            return false;
        };
        body.apply_impulse_at_point(impulse, point);
        self.wake_body(handle);
        true
    }

    /// Strike a body: `shove` its impulse, which nothing pays for with an
    /// equal one, and keep it among this frame's [`shoves`](Self::shoves),
    /// which last until the next step.
    ///
    /// Returns false if it names no dynamic body.
    pub fn strike(&mut self, shove: Shove) -> bool {
        let dynamic = self.body(shove.body).is_some_and(|body| body.is_dynamic());
        if dynamic {
            self.apply_impulse_at_point(shove.body, shove.impulse, shove.point);
            self.shoves.push(shove);
        }
        dynamic
    }

    /// Apply an instantaneous angular impulse to one body, waking it.
    ///
    /// See [`apply_impulse`](Self::apply_impulse) for why this exists.
    ///
    /// Returns false if the handle refers to no body.
    pub fn apply_angular_impulse(
        &mut self,
        handle: RigidBodyHandle,
        angular_impulse: Vector3<f32>,
    ) -> bool {
        let Some(body) = self.body_mut(handle) else {
            return false;
        };
        body.apply_angular_impulse(angular_impulse);
        self.wake_body(handle);
        true
    }

    /// The impulse `impulse` gives `handle`: by the area the body's
    /// envelope shows it, bounded by the gas's speed for its mass. `None`
    /// for no body, or one out of its reach.
    pub fn impulse_on(
        &self,
        handle: RigidBodyHandle,
        impulse: &PhysicsImpulse,
    ) -> Option<Vector3<f32>> {
        blast_impulse_on(self.body(handle)?, &self.colliders, impulse)
    }

    /// Shove `handle` with `impulse` as a step would: by the area its
    /// envelope shows the blast, at the blast's centre of pressure on it,
    /// waking it. For tools that blast a world outside its step. Returns
    /// false for no body, or one out of reach.
    pub fn apply_blast(&mut self, handle: RigidBodyHandle, impulse: &PhysicsImpulse) -> bool {
        let Some(body) = self.body(handle) else {
            return false;
        };
        let Some(shove) = blast_impulse_on(body, &self.colliders, impulse) else {
            return false;
        };
        let point = blast_point_on(body, &self.colliders, impulse);
        self.apply_impulse_at_point(handle, shove, point)
    }

    /// The impulse `impulse` gives `colliders` of `handle` alone, struck at
    /// their centre of mass by the area their envelope shows it and bounded
    /// by the gas's speed for their mass, and that centre in the world: what
    /// one part of a body takes of a blast.
    /// `None` for no body, colliders with no mass, or out of reach.
    pub fn impulse_on_colliders(
        &self,
        handle: RigidBodyHandle,
        colliders: &[ColliderHandle],
        impulse: &PhysicsImpulse,
    ) -> Option<(Vector3<f32>, Point3<f32>)> {
        let body = self.body(handle)?;
        let (mass, centre) = self.mass_centre_of(handle, colliders)?;
        let struck = impulse.impulse_on(centre, |travel| {
            silhouette::struck_area(
                bulk::envelope(colliders, &self.colliders),
                body.rotation().inverse() * travel,
            )
        })?;
        Some((impulse.borne_by(struck, mass, centre), centre))
    }

    /// What `colliders` of `handle` weigh together, kg, and where their
    /// centre of mass is in the world. `None` for no body or no mass.
    pub fn mass_centre_of(
        &self,
        handle: RigidBodyHandle,
        colliders: &[ColliderHandle],
    ) -> Option<(f32, Point3<f32>)> {
        let body = self.body(handle)?;
        let mass: f32 = colliders
            .iter()
            .filter_map(|c| self.colliders.get(c.0))
            .map(Collider::mass)
            .sum();
        let centre = bulk::mass_parts(colliders, &self.colliders).centre()?;
        Some((mass, body.position() + body.rotation() * centre))
    }

    /// Whether a constraint holds `handle` against the world, so the body
    /// bears its weight through it rather than through its contacts
    /// ([`ConstraintKind::anchors_position`]).
    pub fn is_held_by_world(&self, handle: RigidBodyHandle) -> bool {
        held_by_world(&self.constraints).any(|held| held == handle)
    }

    /// Apply one-shot impulses to all dynamic bodies.
    fn apply_impulses(&mut self, impulses: &[PhysicsImpulse]) {
        self.shoves.clear();
        for (idx, body) in self.bodies.iter_mut() {
            if !body.is_dynamic() {
                continue;
            }
            let mut wake = false;

            for impulse in impulses {
                if let Some(v) = blast_impulse_on(body, &self.colliders, impulse) {
                    let point = blast_point_on(body, &self.colliders, impulse);
                    body.apply_impulse_at_point(v, point);
                    self.shoves.push(Shove {
                        body: RigidBodyHandle(idx),
                        impulse: v,
                        point,
                        completes: 0.0,
                        by: None,
                        judged_at_most: f32::INFINITY,
                        pressure: blast_pressure_on(body, &self.colliders, impulse),
                    });
                    wake = true;
                }
            }

            if wake {
                self.sleep_manager.wake_body(RigidBodyHandle(idx));
            }
        }
    }

    // === Body Management ===

    /// Create a new rigid body and return its handle.
    ///
    /// Dynamic bodies with zero velocity are created asleep so that pre-placed
    /// level geometry doesn't pay broadphase/solver cost until something
    /// interacts with it.
    pub fn create_body(&mut self, desc: RigidBodyDesc) -> RigidBodyHandle {
        let start_asleep = self.config.sleep.enabled
            && desc.body_type == BodyType::Dynamic
            && desc.linear_velocity.magnitude_squared() < 1e-12
            && desc.angular_velocity.magnitude_squared() < 1e-12;

        let body = RigidBody::new(desc);
        let handle = RigidBodyHandle(self.bodies.insert(body));
        self.pose_epoch += 1;

        if start_asleep {
            self.sleep_manager.sleep_body(handle);
        }

        handle
    }

    /// Remove a rigid body, all its attached colliders, and any constraints
    /// referencing it. What rests on it wakes.
    pub fn remove_body(&mut self, handle: RigidBodyHandle) -> bool {
        let Some(body) = self.bodies.get(handle.0) else {
            return false;
        };
        let colliders = body.colliders().to_vec();
        self.wake_bodies_held_up_by(handle, &colliders);
        self.sleep_manager.wake_beside(handle);
        for collider_handle in colliders {
            self.record_taken_away(handle, collider_handle);
            self.manifold_cache.remove_collider(collider_handle);
            self.colliders.remove(collider_handle.0);
        }
        self.bodies.remove(handle.0);
        self.pose_epoch += 1;

        // A suspension standing on this body loses its footing, not its
        // existence; every other constraint referencing it goes with it.
        for (_, constraint) in self.constraints.iter_mut() {
            if let ConstraintKind::Suspension(suspension) = &mut constraint.kind {
                suspension.forget_partner(handle);
            }
        }
        let to_remove: Vec<_> = self
            .constraints
            .iter()
            .filter(|(_, c)| c.kind.references_body(handle))
            .map(|(idx, _)| idx)
            .collect();
        for idx in to_remove {
            self.constraints.remove(idx);
        }

        self.sleep_manager.sync_bodies(&self.bodies);
        true
    }

    /// Get a reference to a rigid body.
    pub fn body(&self, handle: RigidBodyHandle) -> Option<&RigidBody> {
        self.bodies.get(handle.0)
    }

    /// Get a mutable reference to a rigid body.
    pub fn body_mut(&mut self, handle: RigidBodyHandle) -> Option<&mut RigidBody> {
        self.pose_epoch += 1;
        self.bodies.get_mut(handle.0)
    }

    /// Get a reference to a collider.
    pub fn collider(&self, handle: ColliderHandle) -> Option<&Collider> {
        self.colliders.get(handle.0)
    }

    /// Append every body collider whose bounds, padded by
    /// `collider_bounds::BOUNDS_MARGIN`, meet `region`, in the order a scan
    /// of the arenas visits them: the scene queries' broadphase.
    pub(crate) fn colliders_meeting(
        &self,
        region: &AABB,
        out: &mut Vec<(RigidBodyHandle, ColliderHandle)>,
    ) {
        self.collider_bounds
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .meeting(self.pose_epoch, &self.bodies, &self.colliders, region, out);
    }

    /// The first thing a sphere swept along a ray touches: `static_geometry`
    /// or any body not in the cast's exclusion list. `None` if it travels
    /// the whole way.
    pub fn cast_sphere(
        &self,
        static_geometry: &dyn StaticGeometry,
        cast: &SphereCast<'_>,
    ) -> Option<SphereCastHit> {
        let sphere = ConvexShape::Sphere {
            radius: cast.radius,
        };
        let view = ShapeView {
            center: cast.origin,
            rotation: UnitQuaternion::identity(),
            shape: &sphere,
        };
        let mut sweep = BodySweep::new(self)
            .against_static(static_geometry)
            .as_collider(cast.filter);
        if cast.solid_bodies {
            sweep = sweep.solid_bodies();
        }
        match cast.obstacles {
            CastObstacles::Everything => {}
            CastObstacles::Scenery => sweep = sweep.scenery_only(),
            CastObstacles::Settled { fastest, seen } => {
                sweep = sweep.slower_than(fastest).seeing(seen)
            }
        }
        let hit = sweep.cast_shape(&view, cast.direction * cast.length, cast.exclude)?;
        Some(SphereCastHit {
            point: hit.point,
            normal: hit.normal,
            face_normal: hit.face_normal,
            distance: hit.distance,
            body: match hit.obstacle {
                SweepObstacle::Body(handle) => Some(handle),
                SweepObstacle::Static => None,
            },
            surface: hit.surface,
        })
    }

    /// What a fluid sees of a body: each collider's declared envelope, or the
    /// collider.
    /// Empty for a body that does not exist.
    pub fn envelope(&self, handle: RigidBodyHandle) -> impl Iterator<Item = EnvelopePart<'_>> {
        self.bodies
            .get(handle.0)
            .into_iter()
            .flat_map(|body| body.envelope(&self.colliders))
    }

    /// The collider of a body that `at`, in the world, is in or nearest to, and
    /// how far off it is, m. `None` for a body with none, or that does not
    /// exist.
    pub fn nearest_collider(
        &self,
        handle: RigidBodyHandle,
        at: &Point3<f32>,
    ) -> Option<(ColliderHandle, f32)> {
        let body = self.body(handle)?;
        let in_body = body.rotation().inverse() * (at - body.position());
        body.colliders()
            .iter()
            .filter_map(|&handle| {
                let collider = self.collider(handle)?;
                let in_collider = collider.offset().inverse_transform_point(&in_body.into());
                Some((handle, collider.shape().solid().distance_to(in_collider)))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
    }

    /// The fastest any point of a body's envelope moves, m/s, at most: its
    /// origin's speed and its spin at its reach.
    pub fn surface_speed(&self, handle: RigidBodyHandle) -> f32 {
        self.body(handle).map_or(0.0, |body| {
            body.linear_velocity().norm() + body.angular_velocity().norm() * self.reach(handle)
        })
    }

    /// The world-space box round a body's envelope, where the body is now.
    /// `None` for one with no envelope, or that does not exist.
    pub fn envelope_bounds(&self, handle: RigidBodyHandle) -> Option<AABB> {
        let body = self.body(handle)?;
        self.envelope(handle)
            .map(|part| {
                let at = part.world_transform(body.position(), body.rotation());
                ShapeView {
                    center: at.translation.vector.into(),
                    rotation: at.rotation,
                    shape: part.shape,
                }
                .query_aabb(0.0)
            })
            .reduce(|all, part| all.merged(&part))
    }

    /// How far a body's envelope reaches from its origin, m: the radius of
    /// a sphere round it.
    pub fn reach(&self, handle: RigidBodyHandle) -> f32 {
        self.envelope(handle)
            .map(|part| part.offset.translation.vector.norm() + part.shape.bounding_radius())
            .fold(0.0, f32::max)
    }

    // === Constraint Management ===

    /// Create a new constraint and return its handle.
    pub fn create_constraint(
        &mut self,
        kind: super::constraint::ConstraintKind,
    ) -> ConstraintHandle {
        // Wake all bodies referenced by this constraint so the solver
        // processes them immediately (e.g. grabbing a sleeping body).
        for handle in kind.referenced_bodies() {
            self.sleep_manager.wake_body(handle);
        }
        ConstraintHandle(self.constraints.insert(Constraint::new(kind)))
    }

    /// Hold a body up on a suspension (`constraint::suspension`). It finds
    /// its footing on the next frame's cast.
    pub fn create_suspension(&mut self, desc: SuspensionDesc) -> ConstraintHandle {
        self.create_constraint(ConstraintKind::Suspension(Box::new(Suspension::new(desc))))
    }

    /// A suspension's state as of the last step: what it stands on, how far
    /// it is pressed in and what it carries. `None` if `handle` is not a
    /// suspension or its body is gone.
    pub fn suspension(&self, handle: ConstraintHandle) -> Option<SuspensionReadout> {
        let constraint = self.constraints.get(handle.0)?;
        let ConstraintKind::Suspension(suspension) = &constraint.kind else {
            return None;
        };
        let body = self.bodies.get(suspension.body().0)?;
        Some(suspension.readout(body, Suspension::spring_impulse(&constraint.warm_impulses)))
    }

    /// The force a ball joint put on its second body in the last substep, N,
    /// in the world: nothing before the first. `None` if `handle` is not a
    /// ball joint.
    pub fn ball_joint_force(&self, handle: ConstraintHandle) -> Option<Vector3<f32>> {
        let constraint = self.constraints.get(handle.0)?;
        let ConstraintKind::BallJoint { .. } = &constraint.kind else {
            return None;
        };
        let impulse = ball_joint::impulse(&constraint.warm_impulses);
        Some(
            self.last_substep_dt
                .map_or_else(Vector3::zeros, |dt| impulse / dt),
        )
    }

    /// Put a ball joint's first end at `anchor`, in the frame that end is given
    /// in, and set it moving at `velocity`, m/s in the world: it carries its
    /// second body along at that. `None` if `handle` is not a ball joint.
    pub fn drive_ball_joint(
        &mut self,
        handle: ConstraintHandle,
        anchor: Vector3<f32>,
        velocity: Vector3<f32>,
    ) -> Option<()> {
        let ConstraintKind::BallJoint {
            local_anchor_a,
            anchor_velocity,
            ..
        } = &mut self.constraint_mut(handle)?.kind
        else {
            return None;
        };
        *local_anchor_a = anchor;
        *anchor_velocity = velocity;
        Some(())
    }

    /// Every suspension whose body still exists: its handle, the body it
    /// holds up, and its readout.
    pub fn suspensions(
        &self,
    ) -> impl Iterator<Item = (ConstraintHandle, RigidBodyHandle, SuspensionReadout)> + '_ {
        self.constraints
            .iter()
            .filter_map(|(index, constraint)| match &constraint.kind {
                ConstraintKind::Suspension(suspension) => {
                    let handle = ConstraintHandle(index);
                    let body = suspension.body();
                    Some((handle, body, self.suspension(handle)?))
                }
                _ => None,
            })
    }

    /// Cast every awake suspension for the frame and store what it hit.
    ///
    /// Before the narrowphase, so a sleeping body a suspension now stands on
    /// is woken in time to have its own contacts generated this frame. A
    /// suspension whose partner changed, or that hit nothing, starts again
    /// from no warm impulse.
    fn cast_suspensions(&mut self, static_geometry: &dyn StaticGeometry, dt: f32) {
        let frame_dt = dt * self.substeps_this_frame as f32;
        let casts: Vec<_> = self
            .constraints
            .iter()
            .filter_map(|(index, constraint)| {
                let ConstraintKind::Suspension(suspension) = &constraint.kind else {
                    return None;
                };
                if !constraint.active || self.sleep_manager.is_sleeping(suspension.body()) {
                    return None;
                }
                let body = self.bodies.get(suspension.body().0)?;
                let hit = cast_suspension(self, static_geometry, suspension, body, frame_dt);
                Some((index, hit))
            })
            .collect();

        for (index, hit) in casts {
            let Some(constraint) = self.constraints.get_mut(index) else {
                continue;
            };
            let ConstraintKind::Suspension(suspension) = &mut constraint.kind else {
                continue;
            };
            if suspension.land(hit, dt) {
                constraint.warm_impulses.fill(0.0);
            }
            if let Some(partner) = hit.and_then(|hit| hit.partner) {
                if self.sleep_manager.is_sleeping(partner) {
                    self.sleep_manager.wake_body(partner);
                }
            }
        }
    }

    /// Remove a constraint.
    pub fn remove_constraint(&mut self, handle: ConstraintHandle) -> bool {
        self.constraints.remove(handle.0).is_some()
    }

    /// Get a reference to a constraint.
    pub fn constraint(&self, handle: ConstraintHandle) -> Option<&Constraint> {
        self.constraints.get(handle.0)
    }

    /// Get a mutable reference to a constraint.
    pub fn constraint_mut(&mut self, handle: ConstraintHandle) -> Option<&mut Constraint> {
        self.constraints.get_mut(handle.0)
    }

    /// Update a kinematic body's transform (position + rotation).
    pub fn set_kinematic_transform(
        &mut self,
        handle: RigidBodyHandle,
        position: Point3<f32>,
        rotation: UnitQuaternion<f32>,
    ) -> bool {
        let Some(body) = self.bodies.get_mut(handle.0) else {
            return false;
        };
        if !body.is_kinematic() {
            return false;
        }
        body.set_position(position);
        body.set_rotation(rotation);
        self.pose_epoch += 1;
        self.sleep_manager.note_kinematic_move(handle);
        true
    }

    /// Update a kinematic body's velocities.
    pub fn set_kinematic_velocity(
        &mut self,
        handle: RigidBodyHandle,
        linear: Vector3<f32>,
        angular: Vector3<f32>,
    ) -> bool {
        let Some(body) = self.bodies.get_mut(handle.0) else {
            return false;
        };
        if !body.is_kinematic() {
            return false;
        }
        body.set_linear_velocity(linear);
        body.set_angular_velocity(angular);
        self.sleep_manager.note_kinematic_move(handle);
        true
    }

    /// Set velocity on any non-static body.
    ///
    /// Directly overwrites the body's velocity. Suitable for one-shot pushes
    /// or initial conditions. For per-frame velocity control (player character,
    /// moving platforms), use `set_body_drive` instead.
    #[allow(unused)]
    pub fn set_body_velocity(
        &mut self,
        handle: RigidBodyHandle,
        linear: Vector3<f32>,
        angular: Vector3<f32>,
    ) -> bool {
        let Some(body) = self.bodies.get_mut(handle.0) else {
            return false;
        };
        if body.is_static() {
            return false;
        }
        body.set_linear_velocity(linear);
        body.set_angular_velocity(angular);
        self.sleep_manager.wake_body(handle);
        true
    }

    /// Push one frame's drive command into a non-static body.
    ///
    /// The single entry point for driving a body, and the reason a body can
    /// never hold two drives at once: the command's `anchor` decides which
    /// delivery path this call establishes, and establishing one retires the
    /// other. A body carrying both a support drive and medium rows toward the
    /// same target would get roughly twice the authority its actuator
    /// declares, and the rows' bounds would stop meaning anything.
    ///
    /// - `ReactionAnchor::Support` records a support-relative target, which
    ///   the traction planner turns into a target for the tangential row at
    ///   each contact holding the body up. The reaction lands on the support,
    ///   and the authority is the contact's own `μ·N`.
    /// - `ReactionAnchor::Medium` maintains world-anchored motor rows in the
    ///   constraint arena, solved alongside gravity and every contact.
    ///
    /// Wakes the body either way. The wake is load-bearing rather than
    /// incidental: `EnergyTracker` is purely velocity-based, so a driven body
    /// with a saturated bound and near-zero velocity — a character walking
    /// into a wall — would otherwise sleep and stop being solved, and stay
    /// asleep after the command changed. A sleeping body discards any impulse
    /// aimed at it, so the player would freeze against the wall and stay
    /// frozen after releasing the stick.
    ///
    /// That makes this one of R11's three surviving drive-aware sites, and the
    /// only one the design expected to keep. Sleep is the exception because it
    /// is the one subsystem that reasons about a body's *future* from its
    /// present velocity, and a drive is exactly the thing that invalidates
    /// that inference.
    pub fn set_body_drive(&mut self, handle: RigidBodyHandle, command: &DriveCommand) -> bool {
        let Some(body) = self.bodies.get(handle.0) else {
            return false;
        };
        if body.is_static() {
            return false;
        }

        match command.anchor {
            ReactionAnchor::Support => {
                self.retire_medium_drive(handle);
                let Some(body) = self.bodies.get_mut(handle.0) else {
                    return false;
                };
                body.set_support_drive(SupportDrive {
                    linear_target: command.linear_target,
                    angular_target: command.angular_target,
                    gain: command.drive_gain,
                    patch_radius: command.patch_radius,
                });
            }
            ReactionAnchor::Medium => self.set_medium_drive(handle, command),
        }

        if let Some(body) = self.bodies.get_mut(handle.0) {
            // Verbs a frame without a substep left untaken still fire.
            let mut allowance = command.allowance;
            allowance.verbs = body.allowance_command().verbs.then(allowance.verbs);
            body.set_allowance_command(allowance);
        }

        self.sleep_manager.wake_body(handle);
        true
    }

    /// Take a body out of service: no drive, no allowance, honest grip.
    ///
    /// The counterpart to `set_body_drive`, for when the thing that was
    /// commanding a body stops existing. Without it a corpse keeps whatever it
    /// was last asked for — a stale target its contacts still answer, and,
    /// worse, an allowance that has no contact to answer to at all and would
    /// go on steering and turning the body for as long as it lay there.
    pub fn clear_body_drive(&mut self, handle: RigidBodyHandle) -> bool {
        self.retire_medium_drive(handle);
        let Some(body) = self.bodies.get_mut(handle.0) else {
            return false;
        };
        body.take_drive();
        body.set_allowance_command(AllowanceCommand::default());
        body.set_non_support_grip(1.0);
        true
    }

    /// Make `handle` dynamic or static, keeping its colliders, mass and
    /// constraints.
    ///
    /// Made static, it stops where it is and loses its drive. A constraint
    /// that holds it and no body that can move expands to no rows while it
    /// is static ([`expand_constraints`]), so a weld to the world stays,
    /// holding nothing, and holds again once the body is dynamic; it still
    /// counts the body held by the world ([`is_held_by_world`]).
    ///
    /// Made dynamic, its surfaces become their solids
    /// ([`loosen_collider`](Self::loosen_collider)), it is bedded in the
    /// static geometry it stands in ([`set_ignores_static`]), re-centred on
    /// its colliders (a static body is not, so pieces split off it leave its
    /// origin off its centre of mass) and woken; the sleeping bodies resting
    /// on it wake through its contacts in the next step.
    ///
    /// Returns how far its origin moved, in its own frame, as
    /// [`recenter_on_colliders`] does: zero unless made dynamic off its
    /// centre. `None`, with nothing changed, for no body, or for a change to
    /// or from kinematic.
    ///
    /// [`expand_constraints`]: crate::physics::constraint::expand::expand_constraints
    /// [`is_held_by_world`]: Self::is_held_by_world
    /// [`recenter_on_colliders`]: Self::recenter_on_colliders
    /// [`set_ignores_static`]: Self::set_ignores_static
    pub fn set_body_type(
        &mut self,
        handle: RigidBodyHandle,
        body_type: BodyType,
    ) -> Option<Vector3<f32>> {
        let body = self.bodies.get(handle.0)?;
        if body_type == BodyType::Kinematic || body.is_kinematic() {
            return None;
        }
        let was_static = body.is_static();
        match body_type {
            BodyType::Static if !was_static => {
                self.clear_body_drive(handle);
                self.bodies
                    .get_mut(handle.0)?
                    .set_body_type(BodyType::Static);
                self.sleep_manager.wake_body(handle);
                self.pose_epoch += 1;
                Some(Vector3::zeros())
            }
            BodyType::Dynamic if was_static => {
                let colliders = body.colliders().to_vec();
                self.loosen(handle, &colliders);
                self.bodies
                    .get_mut(handle.0)?
                    .set_body_type(BodyType::Dynamic);
                self.bed(handle);
                self.pose_epoch += 1;
                let moved = self.recenter_on_colliders(handle);
                self.sleep_manager.wake_body(handle);
                Some(moved)
            }
            _ => Some(Vector3::zeros()),
        }
    }

    /// Create or update the motor rows behind a medium-anchored drive.
    ///
    /// Updating in place rather than recreating keeps the constraint's
    /// warm-start impulses, which is what stops a platform re-converging on
    /// its target from scratch every frame.
    ///
    /// This and its two counterparts — `retire_medium_drive` and
    /// `clear_body_drive` — are R11's third surviving drive-aware site: the
    /// lifetime of the constraint a `BodyDrive::Medium` names. It survives
    /// because the rows outlive the frame that asked for them and something
    /// has to own them; nothing downstream is aware of them, since the solver
    /// cannot tell a `MediumDrive` row from a hinge's.
    fn set_medium_drive(&mut self, handle: RigidBodyHandle, command: &DriveCommand) {
        let kind = ConstraintKind::MediumDrive {
            body: handle,
            linear_target: command.linear_target,
            angular_target: command.angular_target,
            max_accel: command.max_accel,
            angular_max_accel: command.angular_max_accel,
        };

        let existing = self
            .bodies
            .get(handle.0)
            .and_then(|body| body.medium_drive())
            .filter(|c| self.constraints.contains(c.0));

        match existing {
            Some(constraint) => {
                if let Some(stored) = self.constraints.get_mut(constraint.0) {
                    stored.kind = kind;
                    stored.active = true;
                }
            }
            None => {
                let constraint = self.create_constraint(kind);
                if let Some(body) = self.bodies.get_mut(handle.0) {
                    body.set_medium_drive(constraint);
                }
            }
        }
    }

    /// Drop the motor rows behind a body's medium drive, if it has any.
    ///
    /// Leaves the body undriven: whatever replaces the drive is the caller's
    /// business, and nothing else in the engine may own this constraint.
    fn retire_medium_drive(&mut self, handle: RigidBodyHandle) {
        let Some(body) = self.bodies.get_mut(handle.0) else {
            return;
        };
        if let Some(BodyDrive::Medium(constraint)) = body.take_drive() {
            self.constraints.remove(constraint.0);
        }
    }

    /// Set what fraction of a contact's tangential budget a body may draw
    /// where that contact is not holding it up.
    ///
    /// The actuator's declaration, pushed down each frame. `1.0` — the default
    /// — grips everything the body touches equally; a character sets it near
    /// zero so jumps along vertical surfaces are not grabbed. It scales only
    /// this body's own share, so nothing it leans on inherits the tuning.
    pub fn set_body_non_support_grip(&mut self, handle: RigidBodyHandle, grip: f32) -> bool {
        let Some(body) = self.bodies.get_mut(handle.0) else {
            return false;
        };
        body.set_non_support_grip(grip);
        true
    }

    // === Collider Management ===

    /// Attach a collider to a rigid body. `None` for no such body.
    ///
    /// # Panics
    ///
    /// For a triangle surface on a body that is not static: only a static
    /// body holds one ([`ColliderShape`]).
    pub fn attach_collider(
        &mut self,
        body_handle: RigidBodyHandle,
        desc: ColliderDesc,
    ) -> Option<ColliderHandle> {
        let body = self.bodies.get(body_handle.0)?;
        assert!(
            body.is_static() || matches!(desc.shape, ColliderShape::Convex(_)),
            "a triangle surface on a body that is not static"
        );
        let filter = *body.filter();
        let collider = Collider::new(desc, filter);
        let collider_handle = ColliderHandle(self.colliders.insert(collider));
        self.pose_epoch += 1;

        // Update body's mass properties
        if let Some(body) = self.bodies.get_mut(body_handle.0) {
            body.add_collider(collider_handle);
            self.recompute_mass_properties(body_handle);
        }

        Some(collider_handle)
    }

    /// Detach a single collider from a body, removing it from the physics world.
    ///
    /// Returns the detached `Collider` so the caller can use its shape, offset,
    /// density, and material to create a new body; its bulk goes with it.
    /// Recomputes the body's mass properties after removal. Also purges the
    /// manifold cache for the collider.
    ///
    /// The body wakes, as it may have stood on what has gone, and so does what
    /// stood on that.
    pub fn detach_collider(
        &mut self,
        body_handle: RigidBodyHandle,
        collider_handle: ColliderHandle,
    ) -> Option<Collider> {
        if !self.has_collider(body_handle, collider_handle) {
            return None;
        }
        self.wake_bodies_held_up_by(body_handle, &[collider_handle]);
        self.record_taken_away(body_handle, collider_handle);
        let body = self.bodies.get_mut(body_handle.0)?;
        body.remove_collider(collider_handle);
        self.pose_epoch += 1;

        self.manifold_cache.remove_collider(collider_handle);
        let collider = self.colliders.remove(collider_handle.0)?;
        self.recompute_mass_properties(body_handle);
        self.sleep_manager.wake_body(body_handle);
        Some(collider)
    }

    /// Keeps where `collider` is, as it is about to be taken off `body`.
    fn record_taken_away(&mut self, body: RigidBodyHandle, collider: ColliderHandle) {
        let (Some(body), Some(collider)) =
            (self.bodies.get(body.0), self.colliders.get(collider.0))
        else {
            return;
        };
        let view = collider.view(body.position(), body.rotation());
        self.shape_changes.record(view.query_aabb(BOUNDS_MARGIN));
    }

    /// Where colliders of any body have been detached or given another shape
    /// since the change numbered `from`: the bounds of what was there and of
    /// what came of it. `None` if some of the changes are forgotten, which
    /// leaves nothing seen before them to be trusted.
    pub fn shape_changes_since(&self, from: u64) -> Option<impl Iterator<Item = &AABB>> {
        self.shape_changes.since(from)
    }

    /// The number of the next such change, to ask from next time.
    pub fn next_shape_change(&self) -> u64 {
        self.shape_changes.next()
    }

    /// Make `collider` of `body` touch as its solid from now on, where it
    /// touched as a triangle surface: what a tile struck or about to leave
    /// does before anything cuts or moves it. A convex collider stays as it
    /// is.
    ///
    /// The collider keeps its handle, its place and its mass. Its cached
    /// contacts are dropped, and the bodies at it are woken: the solid is
    /// fitted round the triangles and no better, so what rested on them may
    /// have a little way to settle.
    ///
    /// That it collides as a surface is how a tile is known to be held
    /// (`held::HeldTiles`), so nothing loosened stays held: the tiles beside
    /// it wall themselves up as if it had gone.
    ///
    /// False if `collider` is not on `body`.
    pub fn loosen_collider(&mut self, body: RigidBodyHandle, collider: ColliderHandle) -> bool {
        if !self.has_collider(body, collider) {
            return false;
        }
        self.loosen(body, &[collider]);
        true
    }

    /// Give `collider` of `body`, a triangle surface, the triangles `surface`
    /// in its own frame instead of those it had, its solid staying: what a
    /// tile gains a wall by when the tile beside it has left. Handle, place
    /// and mass are kept, contacts dropped and bodies woken as by
    /// [`loosen_collider`](Self::loosen_collider).
    ///
    /// False, with nothing changed, if `collider` is not on `body` or touches
    /// as a convex solid: a collider once loosened stays so.
    pub fn set_collider_surface(
        &mut self,
        body: RigidBodyHandle,
        collider: ColliderHandle,
        surface: Arc<TriangleSurface>,
    ) -> bool {
        if !self.has_collider(body, collider) {
            return false;
        }
        let Some(ColliderShape::Surface(had)) = self.colliders.get(collider.0).map(Collider::shape)
        else {
            return false;
        };
        let shape = SolidSurface::new(surface, had.solid().clone());
        self.reshape(
            body,
            vec![(collider, ColliderShape::Surface(Arc::new(shape)))],
        );
        true
    }

    fn has_collider(&self, body: RigidBodyHandle, collider: ColliderHandle) -> bool {
        self.bodies
            .get(body.0)
            .is_some_and(|body| body.colliders().contains(&collider))
    }

    /// Each of `colliders`, on `body`, that touches as a surface touches as
    /// its solid from now on.
    fn loosen(&mut self, body: RigidBodyHandle, colliders: &[ColliderHandle]) {
        let loosened = colliders
            .iter()
            .filter_map(|&handle| {
                let shape = self.colliders.get(handle.0)?.shape();
                matches!(shape, ColliderShape::Surface(_)).then(|| (handle, shape.loosened()))
            })
            .collect();
        self.reshape(body, loosened);
    }

    /// Gives colliders of `body` other shapes to touch with, in place, each
    /// with the solid it had. What they met they meet afresh, and every body
    /// at where one was or is wakes.
    fn reshape(&mut self, body: RigidBodyHandle, shapes: Vec<(ColliderHandle, ColliderShape)>) {
        if shapes.is_empty() {
            return;
        }
        let Some((position, rotation)) = self
            .bodies
            .get(body.0)
            .map(|body| (body.position(), body.rotation()))
        else {
            return;
        };
        let mut changed = Vec::with_capacity(shapes.len());
        for (handle, shape) in shapes {
            let Some(collider) = self.colliders.get_mut(handle.0) else {
                continue;
            };
            let bounds =
                |collider: &Collider| collider.view(position, rotation).query_aabb(BOUNDS_MARGIN);
            let was = bounds(collider);
            collider.set_shape(shape);
            let region = was.merged(&bounds(collider));
            self.shape_changes.record(region);
            changed.push(region);
            self.manifold_cache.remove_collider(handle);
        }
        self.pose_epoch += 1;
        self.wake_bodies_at(&changed);
    }

    /// Wakes what may rest on `colliders` of `body`, which are about to leave
    /// where they are, if it is static: nothing wakes a static body, whose
    /// contacts would wake what rests on one that moves.
    fn wake_bodies_held_up_by(&mut self, body: RigidBodyHandle, colliders: &[ColliderHandle]) {
        let Some(body) = self.bodies.get(body.0).filter(|body| body.is_static()) else {
            return;
        };
        let bounds: Vec<AABB> = colliders
            .iter()
            .filter_map(|handle| self.colliders.get(handle.0))
            .map(|collider| {
                collider
                    .view(body.position(), body.rotation())
                    .query_aabb(BOUNDS_MARGIN)
            })
            .collect();
        self.wake_bodies_at(&bounds);
    }

    /// Wakes every dynamic body with a collider whose bounds meet one of
    /// `regions`: one asleep, which keeps no contacts to find it by, and one
    /// about to be.
    fn wake_bodies_at(&mut self, regions: &[AABB]) {
        for (index, body) in self.bodies.iter().filter(|(_, body)| body.is_dynamic()) {
            let is_at = body.colliders().iter().any(|handle| {
                self.colliders.get(handle.0).is_some_and(|collider| {
                    let bounds = collider
                        .view(body.position(), body.rotation())
                        .query_aabb(BOUNDS_MARGIN);
                    regions.iter().any(|region| region.intersects(&bounds))
                })
            });
            if is_at {
                self.sleep_manager.wake_body(RigidBodyHandle(index));
            }
        }
    }

    /// Moves `colliders` off `body` onto a new body with `traits`, keeping
    /// their handles, placed and moving as they were, and rebinds
    /// `constraints` with them. Both bodies are woken, and each that is
    /// dynamic re-centres on what it holds.
    ///
    /// A static body's piece may be static too, still held where it stands,
    /// and keeps the surfaces it collides as; a dynamic piece's become their
    /// solids ([`loosen_collider`](Self::loosen_collider)).
    ///
    /// `None`, with nothing changed, if `colliders` is empty, holds every
    /// collider of `body`, names one twice or names one not on `body`, or if
    /// a constraint listed is named twice, is not on `body`, or is of a kind
    /// that cannot be rebound ([`ConstraintKind::rebinds`]). Also for a
    /// kinematic piece, and for a static piece of a body that is not static:
    /// what moves cannot leave a part of itself standing still.
    ///
    /// A piece that meets static geometry where its source did not is bedded in
    /// it ([`set_ignores_static`](Self::set_ignores_static)).
    ///
    /// The moved colliders' cached contacts are dropped: warm-starting a new
    /// pair of bodies from what the old one met is wrong.
    pub fn split_off(
        &mut self,
        body: RigidBodyHandle,
        colliders: &[ColliderHandle],
        constraints: &[ConstraintHandle],
        traits: BodyTraits,
    ) -> Option<Split> {
        if !self.can_split(body, colliders, constraints, &traits) {
            return None;
        }
        if traits.body_type != BodyType::Static {
            self.wake_bodies_held_up_by(body, colliders);
            self.loosen(body, colliders);
        }
        let source = self.bodies.get(body.0)?;
        let centre = bulk::mass_parts(colliders, &self.colliders)
            .centre()
            .unwrap_or_else(Vector3::zeros);
        let met_static = source.meets_static();
        let rotation = source.rotation();
        let world_centre = source.position() + rotation * centre;
        let desc = traits.body_desc(
            world_centre,
            rotation,
            source.velocity_at(world_centre),
            source.angular_velocity(),
        );
        let split = self.create_body(desc);

        for handle in colliders {
            self.record_taken_away(body, *handle);
            if let Some(source) = self.bodies.get_mut(body.0) {
                source.remove_collider(*handle);
            }
            if let Some(new_body) = self.bodies.get_mut(split.0) {
                new_body.add_collider(*handle);
            }
            if let Some(collider) = self.colliders.get_mut(handle.0) {
                collider.shift_offset(-centre);
                collider.set_filter(traits.filter);
            }
            self.manifold_cache.remove_collider(*handle);
        }
        if !met_static {
            self.bed(split);
        }
        for handle in constraints {
            if let Some(constraint) = self.constraints.get_mut(handle.0) {
                constraint.kind.rebind(body, split, centre);
            }
        }
        self.pose_epoch += 1;
        self.recompute_mass_properties(split);
        self.recompute_mass_properties(body);
        let kept_moved = self.recenter_on_colliders(body);

        self.sleep_manager.wake_body(body);
        self.sleep_manager.wake_body(split);
        Some(Split {
            body: split,
            kept_moved,
            new_frame: Isometry3::translation(centre.x, centre.y, centre.z),
        })
    }

    /// Whether any cached contact manifold involves `collider`.
    #[cfg(test)]
    pub(crate) fn has_cached_manifold(&self, collider: ColliderHandle) -> bool {
        self.manifold_cache.touches(collider)
    }

    /// Whether `split_off` accepts these arguments: see there.
    fn can_split(
        &self,
        body: RigidBodyHandle,
        colliders: &[ColliderHandle],
        constraints: &[ConstraintHandle],
        traits: &BodyTraits,
    ) -> bool {
        let Some(source) = self.bodies.get(body.0) else {
            return false;
        };
        let type_fits = match traits.body_type {
            BodyType::Dynamic => true,
            BodyType::Static => source.is_static(),
            BodyType::Kinematic => false,
        };
        let distinct: FxHashSet<_> = colliders.iter().collect();
        let colliders_fit = !colliders.is_empty()
            && distinct.len() == colliders.len()
            && colliders.len() < source.colliders().len()
            && colliders.iter().all(|c| source.colliders().contains(c));

        let distinct: FxHashSet<_> = constraints.iter().collect();
        let constraints_fit = distinct.len() == constraints.len()
            && constraints.iter().all(|handle| {
                self.constraints.get(handle.0).is_some_and(|constraint| {
                    constraint.kind.rebinds() && constraint.kind.references_body(body)
                })
            });

        type_fits && colliders_fit && constraints_fit
    }

    // === Simulation ===

    /// Generate this frame's contacts into the narrowphase work buffer, and
    /// wake the sleeping bodies they touch.
    ///
    /// A sleeping body starts no contacts, so one woken here has none yet: a
    /// further pass generates its contacts, which may wake its neighbours in
    /// turn, until a pass wakes nobody. A stack woken at the top is then solved
    /// whole on the frame it wakes, down to the ground it stands on.
    fn generate_contacts(&mut self, dt: f32, static_geometry: &dyn StaticGeometry) {
        let narrowphase_config = self.config.narrowphase();
        let horizon = ContactHorizon {
            substep_dt: dt,
            substeps: self.substeps_this_frame,
        };
        let mut sleeping = self
            .config
            .sleep
            .enabled
            .then(|| self.sleep_manager.sleeping_snapshot());
        let mut woken: Option<FxHashSet<RigidBodyHandle>> = None;
        loop {
            let scope = match (&woken, &sleeping) {
                (Some(woken), Some(sleeping)) => ContactScope::woken(woken, sleeping),
                _ => ContactScope::awake(sleeping.as_ref()),
            };
            let first_new = self.narrowphase_work_buffer.manifolds().len();
            let lap = Instant::now();
            generate_static_contacts(
                &self.bodies,
                &mut self.colliders,
                static_geometry,
                &narrowphase_config,
                horizon,
                scope,
                &mut self.narrowphase_work_buffer,
            );
            self.profile
                .record(PhysicsStage::StaticNarrowphase, lap.elapsed());
            let lap = Instant::now();
            generate_dynamic_contacts(
                &self.bodies,
                &self.colliders,
                &narrowphase_config,
                horizon,
                scope,
                &mut self.pair_caches,
                &mut self.narrowphase_work_buffer,
            );
            self.profile
                .record(PhysicsStage::DynamicNarrowphase, lap.elapsed());

            let Some(still_sleeping) = sleeping.as_mut() else {
                break;
            };
            let new_manifolds = &self.narrowphase_work_buffer.manifolds()[first_new..];
            let up = -self.config.gravity.try_normalize(0.0).unwrap_or_default();
            let newly_woken =
                self.sleep_manager
                    .wake_near(woken.as_ref(), new_manifolds, &self.bodies, up);
            if newly_woken.is_empty() {
                break;
            }
            still_sleeping.retain(|handle| !newly_woken.contains(handle));
            woken = Some(newly_woken);
        }
        self.pair_caches.end_frame();
    }

    /// Run narrowphase contact generation and manifold cache update.
    ///
    /// Call once before a series of `substep()` calls. `substeps` is how many
    /// `substep()` calls will follow; contacts generated here must cover that
    /// whole span, so CCD sizes its activation gate and query cache from it.
    /// This performs:
    /// 1. Sleep bookkeeping
    /// 2. One-shot impulse application
    /// 3. Narrowphase contact generation (static + dynamic), waking the
    ///    sleeping bodies it touches
    /// 4. Manifold cache merge (warm-start population)
    /// 5. Debug contact processing
    ///
    /// The resulting manifolds are cached internally for `substep()` to consume.
    pub fn update_contacts(
        &mut self,
        dt: f32,
        substeps: u32,
        static_geometry: &dyn StaticGeometry,
        impulses: &[PhysicsImpulse],
        debug_lines: &mut DebugLines,
    ) {
        let _ = debug_lines;

        self.profile.open();
        let lap = Instant::now();
        if self.manifold_cache_stale {
            self.flush_manifold_cache();
        }
        self.substeps_this_frame = substeps.max(1);
        self.frame_index = self.frame_index.wrapping_add(1);
        self.sleep_manager.sync_bodies(&self.bodies);
        self.sleep_manager.apply_wake_events();

        // Apply one-shot impulses and persistent force fields
        self.apply_impulses(impulses);

        // Every narrowphase pass appends to one buffer, so the caller owns the
        // reset rather than any pass.
        self.narrowphase_work_buffer.begin_frame();
        self.profile
            .record(PhysicsStage::Bookkeeping, lap.elapsed());
        let lap = Instant::now();
        self.cast_suspensions(static_geometry, dt);
        self.profile
            .record(PhysicsStage::SuspensionCast, lap.elapsed());
        self.sleep_manager
            .open_frame(&self.bodies, &self.constraints);
        self.generate_contacts(dt, static_geometry);
        let lap = Instant::now();
        let raw_manifolds = self.narrowphase_work_buffer.manifolds();

        // Merge with manifold cache (populates warm-start impulses)
        let solver_manifolds = self
            .manifold_cache
            .merge(raw_manifolds, self.config.deterministic_contact_ordering);

        self.last_contacts.clear();
        self.impacts.clear();
        self.hits.begin_frame(held_by_world(&self.constraints));
        self.contact_work.clear();
        for manifold in &solver_manifolds {
            for contact in &manifold.contacts {
                self.last_contacts.push(ContactEvent::from_solver(
                    &manifold.header,
                    contact,
                    ContactSource::Narrowphase,
                ));
            }
        }
        self.profile
            .record(PhysicsStage::ManifoldMerge, lap.elapsed());
        let lap = Instant::now();

        let active_manifolds = self
            .sleep_manager
            .filter_active_manifolds(&solver_manifolds);

        self.debugger.update(
            &self.bodies,
            &raw_manifolds,
            &solver_manifolds,
            &active_manifolds,
            &self.last_contacts,
        );

        // Record narrowphase ownership for CCD exclusion, anchored at the
        // separation each manifold was generated at so ownership can expire as
        // the pair integrates away from it across substeps.
        self.narrowphase_ownership.clear();
        for manifold in active_manifolds.iter() {
            let header = &manifold.header;
            let Some(key) = ContactPairKey::from_header(header) else {
                continue;
            };
            if let Some(separation) = pair_separation(&self.bodies, header.body_a, header.body_b) {
                self.narrowphase_ownership.insert(key, separation);
            }
        }

        self.cached_active_manifolds = active_manifolds;
        self.cached_all_manifolds = solver_manifolds;
        self.solve_sleepers_as_ground();
        self.profile
            .record(PhysicsStage::Bookkeeping, lap.elapsed());
        let lap = Instant::now();

        // Condition manifolds (reorder + compute shock scales) before solving
        self.conditioner.condition(
            &self.bodies,
            &self.constraints,
            &mut self.cached_active_manifolds,
            self.config.gravity,
            dt,
            &mut self.manifold_conditions,
        );

        // What a body may draw at each contact, and what it is driving that
        // contact toward, are both decided once, here, from the same slice the
        // solver is about to read: a Support Set names contacts by position in
        // it, and the conditioner has already finished reordering it.
        self.frame_supports = self.support_resolver.resolve(
            &self.cached_active_manifolds,
            self.config.gravity_direction(),
        );
        stamp_non_support_grip(
            &self.bodies,
            &self.frame_supports,
            &mut self.cached_active_manifolds,
        );

        // A drive is friction with a non-zero target, and this is where the
        // target is written: at the contacts holding a driven body up, in the
        // same slice the grip was just stamped on.
        self.traction_planner.plan(
            &self.bodies,
            &self.frame_supports,
            &mut self.cached_active_manifolds,
        );
        self.traction_ledger.open_frame();
        self.substeps_taken = 0;

        let sleeping = self
            .config
            .sleep
            .enabled
            .then(|| self.sleep_manager.sleeping());
        self.solver
            .prepare(&self.bodies, &self.constraints, sleeping, dt);

        // Static geometry is fixed for the frame; let CCD reset the query
        // cache it reuses across this frame's substeps.
        if let Some(ccd) = self.ccd.as_mut() {
            ccd.begin_frame(self.substeps_this_frame);
        }
        self.profile
            .record(PhysicsStage::Conditioning, lap.elapsed());
    }

    /// Solve velocity constraints and integrate positions using cached manifolds.
    ///
    /// Call one or more times after `update_contacts()`. Each call performs:
    /// 1. Integrate forces (gravity) into velocities
    /// 2. Spend the frame's allowances, where a body has authority no contact
    ///    could bound
    /// 3. Solve velocity constraints (warm-start + sequential impulses)
    /// 4. Write solved impulses back to manifold cache
    /// 5. Integrate positions
    /// 6. CCD pass (fast bodies only)
    /// 7. Watch who is still; after the frame's last substep, put them to sleep
    pub fn substep(
        &mut self,
        dt: f32,
        static_geometry: &dyn StaticGeometry,
        force_providers: &[&dyn SubstepForceProvider],
    ) {
        self.profile.substeps += 1;
        self.pose_epoch += 1;
        self.last_substep_dt = Some(dt);
        let lap = Instant::now();

        // Apply per-substep external forces from providers.
        // Forces are cleared first so bodies that leave an affected region
        // stop receiving stale forces.
        self.apply_substep_forces(force_providers);

        // Nothing below changes who sleeps until the sleep update at the end.
        let sleeping = self
            .config
            .sleep
            .enabled
            .then(|| self.sleep_manager.sleeping());

        // Integrate forces (gravity) into velocities
        integrate_forces(&mut self.bodies, dt, self.config.gravity, sleeping);

        // Non-conservative authority, spent before the solve so that whatever
        // it conjures is still answerable to every contact and constraint. The
        // edge-triggered verbs fire on the frame's first substep only: a jump
        // repeated per substep would be as strong as the frame rate is slow.
        apply_allowances(
            &mut self.bodies,
            &self.frame_supports,
            self.config.gravity_direction().map(|down| -down),
            dt,
            self.substeps_taken == 0,
            &mut self.allowance_ledger,
        );
        if self.substeps_taken == 0 {
            for (_, body) in self.bodies.iter_mut() {
                body.note_set_out_velocity();
            }
        }
        self.substeps_taken += 1;
        let mut integrate_time = lap.elapsed();
        let lap = Instant::now();

        // Solve velocity constraints + position correction
        self.contact_work
            .snapshot(&self.bodies, &self.cached_active_manifolds);
        self.solver.solve(
            &mut self.bodies,
            &mut self.cached_active_manifolds,
            &self.manifold_conditions,
            &self.constraints,
            dt,
        );
        let overcome = self.sleep_manager.overcome(
            &self.bodies,
            &self.cached_active_manifolds,
            self.config.gravity,
            dt,
        );
        self.impacts.record_solved(&self.cached_active_manifolds);
        self.hits.record_solved(
            &self.config.hits,
            &self.cached_active_manifolds,
            &self.bodies,
            &self.colliders,
            &self.constraints,
            dt,
        );
        self.contact_work.record_solved(
            &self.bodies,
            &self.cached_active_manifolds,
            &self.manifold_conditions,
        );
        self.traction_ledger.record_substep(
            &self.cached_active_manifolds,
            &self.frame_supports,
            dt,
        );
        self.debugger
            .update_post_solve(&self.bodies, &self.cached_active_manifolds);

        // Solved impulses go back to the manifold cache once, after the
        // frame's last substep: each substep's would overwrite the last's.
        self.manifold_cache_stale = true;

        // Write solved constraint impulses back to persistent constraints
        self.solver.write_back(&mut self.constraints);

        // Hard projection: remove angular velocity components forbidden by
        // constraints. This guarantees correctness regardless of solver
        // iteration count and handles large-angle tilt where linearized
        // Jacobians become degenerate.
        self.solver.project_velocities(&mut self.bodies, dt);
        self.profile.record(PhysicsStage::Solve, lap.elapsed());
        let lap = Instant::now();

        // Save pre-integration state for CCD
        let pre_states: FxHashMap<generational_arena::Index, (Point3<f32>, UnitQuaternion<f32>)> =
            self.bodies
                .iter()
                .filter(|(idx, body)| {
                    if body.is_static() {
                        return false;
                    }
                    if let Some(sleeping) = sleeping {
                        return !sleeping.contains(&RigidBodyHandle(*idx));
                    }
                    true
                })
                .map(|(idx, body)| (idx, (body.position(), body.rotation())))
                .collect();
        self.profile.record(PhysicsStage::CcdSetup, lap.elapsed());
        let lap = Instant::now();

        // Integrate positions
        integrate_bodies(&mut self.bodies, dt, sleeping);
        integrate_time += lap.elapsed();
        self.profile.record(PhysicsStage::Integrate, integrate_time);
        let lap = Instant::now();

        // CCD pass (fast bodies only, excluding narrowphase-managed bodies)
        let narrowphase_ownership = std::mem::take(&mut self.narrowphase_ownership);
        if let Some(mut ccd) = self.ccd.take() {
            let mut ctx = CcdContext {
                bodies: &mut self.bodies,
                colliders: &self.colliders,
                constraints: &self.constraints,
                contact_events: &mut self.last_contacts,
                impacts: &mut self.impacts,
                hits: &mut self.hits,
                hit_config: self.config.hits,
                narrowphase_ownership: &narrowphase_ownership,
                sleeping,
                pre_states: &pre_states,
                contact_margin: self.config.contact_margin,
                restitution_velocity_threshold: self.config.restitution_velocity_threshold,
                ccd_threshold: self.config.ccd_threshold,
                ccd_frame_coverage: self.config.ccd_frame_coverage,
                substeps_per_frame: self.substeps_this_frame,
            };
            self.profile.ccd_corrections += ccd.run(&mut ctx, dt, static_geometry);
            self.ccd = Some(ccd);
        }
        self.narrowphase_ownership = narrowphase_ownership;
        self.profile.record(PhysicsStage::Ccd, lap.elapsed());
        let lap = Instant::now();

        self.sleep_manager.wake_next_frame(overcome);
        self.sleep_manager
            .watch(&self.bodies, &self.constraints, dt);
        if self.substeps_taken >= self.substeps_this_frame {
            self.sleep_manager
                .fall_asleep(&mut self.bodies, &self.constraints);
        }
        self.profile
            .record(PhysicsStage::SleepUpdate, lap.elapsed());

        if self.substeps_taken >= self.substeps_this_frame {
            self.release_sleepers();
            self.flush_manifold_cache();
        }
    }

    /// Has the solver take for ground, until the frame ends, the sleepers that
    /// touch an awake body.
    fn solve_sleepers_as_ground(&mut self) {
        self.release_sleepers();
        for manifold in &self.cached_active_manifolds {
            let header = &manifold.header;
            for handle in [header.body_a, Some(header.body_b)].into_iter().flatten() {
                if !self.sleep_manager.is_sleeping(handle) {
                    continue;
                }
                if let Some(body) = self.bodies.get_mut(handle.0) {
                    body.set_solved_as_ground(true);
                    self.solved_as_ground.push(handle);
                }
            }
        }
    }

    fn release_sleepers(&mut self) {
        for handle in self.solved_as_ground.drain(..) {
            if let Some(body) = self.bodies.get_mut(handle.0) {
                body.set_solved_as_ground(false);
            }
        }
    }

    /// Write the solved impulses back to the manifold cache, for the next
    /// frame's warm start, and drop the points it has stopped refreshing.
    fn flush_manifold_cache(&mut self) {
        self.manifold_cache
            .write_back(&self.cached_active_manifolds);
        self.manifold_cache.prune();
        self.manifold_cache_stale = false;
    }

    /// Where the most recent frame's time went: the stages of the last
    /// `update_contacts()` and of every `substep()` run since.
    pub fn frame_profile(&self) -> &FrameProfile {
        &self.profile
    }

    /// Contacts generated in the most recent step.
    pub fn contact_events(&self) -> &[ContactEvent] {
        &self.last_contacts
    }

    /// Normal impulses delivered to each body over the current frame.
    ///
    /// Unlike `contact_events`, these are post-solve, so they describe how much
    /// momentum each contact actually transferred rather than merely that a
    /// contact occurred.
    pub fn impacts(&self) -> &ImpactLedger {
        &self.impacts
    }

    /// Contacts that closed faster than [`HitConfig::speed`] this frame and
    /// took impulse: one per pair, from the substep it closed fastest in.
    /// What a blow was is read here, not from [`Self::impacts`], which is
    /// the load contacts carried.
    pub fn hits(&self) -> &[Hit] {
        self.hits.hits()
    }

    /// This frame's hits on `body`, from either side.
    pub fn hits_on(&self, body: RigidBodyHandle) -> impl Iterator<Item = &Hit> {
        self.hits().iter().filter(move |hit| hit.involves(body))
    }

    /// What this frame's blasts gave each body, one per blast and body, and
    /// what it has been struck with since ([`strike`](Self::strike)).
    pub fn shoves(&self) -> &[Shove] {
        &self.shoves
    }

    /// What this frame's blasts and strikes gave `body`.
    pub fn shoves_on(&self, body: RigidBodyHandle) -> impl Iterator<Item = &Shove> + Clone {
        self.shoves.iter().filter(move |shove| shove.body == body)
    }

    /// Work contacts did on each body over the current frame, and which body
    /// did it. Empty unless [`PhysicsWorld::record_contact_work`] switched it
    /// on.
    pub fn contact_work(&self) -> &ContactWorkLedger {
        &self.contact_work
    }

    /// Start or stop recording the work contacts do. Off by default: only an
    /// energy audit reads it.
    pub fn record_contact_work(&mut self, enabled: bool) {
        self.contact_work.set_enabled(enabled);
    }

    /// Get access to the rigid bodies arena.
    pub fn bodies(&self) -> &Arena<RigidBody> {
        &self.bodies
    }

    /// Get access to the collider arena.
    pub fn colliders_arena(&self) -> &Arena<Collider> {
        &self.colliders
    }

    /// Apply per-substep forces from external providers.
    ///
    /// Resets every body's force and torque, and its drag to the air's
    /// ([`PhysicsConfig::atmosphere`]), then asks each provider
    /// to recompute forces for its affected bodies based on current positions.
    /// A body two providers affect gets both.
    fn apply_substep_forces(&mut self, providers: &[&dyn SubstepForceProvider]) {
        // A sleeping body does not integrate, so neither a force on it nor its
        // drag is ever felt; both are computed afresh on the substep it wakes,
        // its drag areas too if its shape changed while it slept.
        let sleeping = self
            .config
            .sleep
            .enabled
            .then(|| self.sleep_manager.sleeping());
        let is_awake = |handle: RigidBodyHandle| !sleeping.is_some_and(|s| s.contains(&handle));
        // Clear accumulators so bodies that leave a force region get zero,
        // leaving each in the air alone, which providers' media join.
        let air = self.config.atmosphere;
        for (index, body) in self.bodies.iter_mut() {
            if !body.is_dynamic() || !is_awake(RigidBodyHandle(index)) {
                body.set_force(Vector3::zeros());
                body.set_torque(Vector3::zeros());
                body.set_drag(MediumDrag::NONE);
                continue;
            }
            if body.drag_area_is_stale() {
                body.set_drag_area(DragArea::of(body.envelope(&self.colliders)));
            }
            let drag = air.drag(body, body.envelope(&self.colliders));
            body.set_force(Vector3::zeros());
            body.set_torque(Vector3::zeros());
            body.set_drag(drag);
        }

        if providers.is_empty() {
            return;
        }

        // Collect outputs first (immutable borrow of bodies/colliders),
        // then apply them (mutable borrow of bodies).
        let ctx = ForceContext {
            bodies: &self.bodies,
            colliders: &self.colliders,
            gravity: self.config.gravity,
            gravity_magnitude: self.config.gravity.magnitude(),
        };

        let mut outputs: Vec<(RigidBodyHandle, ForceOutput)> = Vec::new();
        for provider in providers {
            for &handle in provider.affected_bodies() {
                if !is_awake(handle) {
                    continue;
                }
                let output = provider.compute_force(handle, &ctx);
                outputs.push((handle, output));
            }
        }

        for (handle, output) in outputs {
            if let Some(body) = self.bodies.get_mut(handle.0) {
                body.accumulate_external(&output);
            }
        }
    }

    /// Bodies something held up in the most recent step, each with the normal
    /// holding it up.
    ///
    /// The projection of `support_sets` a character reads, plus the carry-over
    /// that keeps a sleeping body standing on the floor it fell asleep on.
    pub fn grounded_bodies(&mut self) -> GroundedBodies {
        let supports = self.support_sets();
        let sleeping = self.sleep_manager.sleeping_snapshot();
        let bodies = &self.bodies;
        self.grounding_detector
            .grounded_bodies(&supports, &sleeping, |handle, point| {
                bodies
                    .get(handle.0)
                    .map(|body| body.velocity_at(point))
                    .unwrap_or_else(Vector3::zeros)
            })
    }

    /// What a body's allowance has conjured, since the world was created.
    ///
    /// `None` for every body that has never spent one — which is every body
    /// without an actuator that declared an allowance.
    pub fn allowance_usage(&self, handle: RigidBodyHandle) -> Option<&AllowanceUsage> {
        self.allowance_ledger.usage(handle)
    }

    /// What a body's drive gain spent, over the most recent frame.
    ///
    /// `None` for every body driving at the honest `μ·N`, which is every body
    /// that has not declared a gain above `1.0`.
    pub fn traction_usage(&self, handle: RigidBodyHandle) -> Option<&TractionUsage> {
        self.traction_ledger.usage(handle)
    }

    /// Which contacts hold each body up, from the most recent step.
    pub fn support_sets(&self) -> SupportSets {
        self.support_resolver
            .resolve(&self.cached_all_manifolds, self.config.gravity_direction())
    }

    // === Internal Methods ===

    /// Move a body's origin onto the centre of mass of its colliders, leaving
    /// every collider where it is in the world.
    ///
    /// The body origin *is* the centre of mass everywhere else in the engine:
    /// gravity is applied there, contact arms are measured from it, and the
    /// body spins about it. A compound whose colliders are laid out around the
    /// origin satisfies that by construction, but detaching colliders (fracture)
    /// leaves the survivors clustered off to one side. The body then swings
    /// about a phantom pivot metres away and carries the Steiner inertia of an
    /// arm that no longer exists. Re-centring restores the invariant.
    ///
    /// Linear velocity is corrected so the new origin keeps the velocity that
    /// point of the body actually had, and mass properties are recomputed
    /// against the new offsets.
    ///
    /// Returns how far the origin moved, in the body's own frame, so that a
    /// caller holding anything else measured from that origin can follow it.
    /// Zero when the body was already centred.
    pub fn recenter_on_colliders(&mut self, body_handle: RigidBodyHandle) -> Vector3<f32> {
        let Some(body) = self.bodies.get(body_handle.0) else {
            return Vector3::zeros();
        };
        if body.is_static() {
            return Vector3::zeros();
        }

        let collider_handles: Vec<_> = body.colliders().to_vec();
        let Some(local_com) = body.mass_parts(&self.colliders).centre() else {
            return Vector3::zeros();
        };
        const RECENTER_EPSILON: f32 = 1e-4;
        if local_com.norm_squared() < RECENTER_EPSILON * RECENTER_EPSILON {
            return Vector3::zeros();
        }
        self.pose_epoch += 1;

        for ch in &collider_handles {
            if let Some(collider) = self.colliders.get_mut(ch.0) {
                collider.shift_offset(-local_com);
            }
        }
        // Joints hold their anchors on the body from its origin.
        for (_, constraint) in self.constraints.iter_mut() {
            if constraint.kind.references_body(body_handle) {
                constraint.kind.shift_anchor(body_handle, local_com);
            }
        }

        if let Some(body) = self.bodies.get_mut(body_handle.0) {
            let world_shift = body.rotation() * local_com;
            let angular = body.angular_velocity();
            let linear = body.linear_velocity();
            body.set_position(body.position() + world_shift);
            body.set_linear_velocity(linear + angular.cross(&world_shift));
        }

        self.recompute_mass_properties(body_handle);
        local_com
    }

    fn recompute_mass_properties(&mut self, body_handle: RigidBodyHandle) {
        let Some(body) = self.bodies.get(body_handle.0) else {
            return;
        };

        let mut total_mass = 0.0f32;
        let mut total_inertia = Matrix3::zeros();

        for part in body.mass_parts(&self.colliders) {
            total_mass += part.mass;
            // About the body's origin, its centre of mass once re-centred.
            total_inertia += part.inertia_in_frame();
        }

        if let Some(body) = self.bodies.get_mut(body_handle.0) {
            body.set_mass_properties(total_mass, total_inertia);
            body.invalidate_drag_area();
        }
    }

    /// Ray probe that identifies which body was hit.
    /// Skips static bodies and any body in `exclude`, and colliders that meet
    /// nothing ([`CollisionFilter::seeing`]).
    pub fn probe_bodies(
        &self,
        origin: Point3<f32>,
        direction: Vector3<f32>,
        length: f32,
        exclude: &[RigidBodyHandle],
    ) -> Option<BodyProbeHit> {
        self.raycast_bodies(
            origin,
            direction,
            length,
            true,
            exclude,
            CollisionFilter::seeing(Layers::ALL),
        )
        .map(|(body, hit)| BodyProbeHit { body, hit })
    }

    /// Ray probe against every body, static ones included, skipping any body
    /// in `exclude` and colliders that meet nothing
    /// ([`CollisionFilter::seeing`]).
    ///
    /// The exclusion list is what a *predicted* cast needs and a sensing probe
    /// does not: a trajectory launched from inside the thrower would otherwise
    /// report its first hit on the thrower's own capsule, and a held object is
    /// the projectile rather than something for it to hit.
    pub fn raycast_excluding(
        &self,
        origin: Point3<f32>,
        direction: Vector3<f32>,
        length: f32,
        exclude: &[RigidBodyHandle],
    ) -> Option<ProbeHit> {
        self.raycast_as(
            origin,
            direction,
            length,
            exclude,
            CollisionFilter::seeing(Layers::ALL),
        )
    }

    /// [`Self::raycast_excluding`] for a ray filtered as `filter`: it hits
    /// only colliders that meet it, as a cast for a body passes through what
    /// the body would.
    pub fn raycast_as(
        &self,
        origin: Point3<f32>,
        direction: Vector3<f32>,
        length: f32,
        exclude: &[RigidBodyHandle],
        filter: CollisionFilter,
    ) -> Option<ProbeHit> {
        self.raycast_bodies(origin, direction, length, false, exclude, filter)
            .map(|(_, hit)| hit)
    }

    /// What `body` is to other colliders: the filter its colliders share. A
    /// query cast for the body uses it, so it touches what the body would.
    ///
    /// The filter `body` is filtered by ([`RigidBody::filter`]), or
    /// `DEFAULT` for a body that is gone.
    pub fn filter_of(&self, body: RigidBodyHandle) -> CollisionFilter {
        self.bodies
            .get(body.0)
            .map_or(CollisionFilter::DEFAULT, |rigid| *rigid.filter())
    }

    /// The one ray-versus-bodies loop behind `probe_bodies`, `raycast_excluding`
    /// and the [`ProbeTarget`] impl. Returns the earliest hit and the body it
    /// belongs to.
    fn raycast_bodies(
        &self,
        origin: Point3<f32>,
        direction: Vector3<f32>,
        length: f32,
        skip_static: bool,
        exclude: &[RigidBodyHandle],
        filter: CollisionFilter,
    ) -> Option<(RigidBodyHandle, ProbeHit)> {
        debug_assert!(length.is_finite(), "a ray's bounds need a finite length");
        let end = origin + direction * length;
        let mut earliest: Option<(RigidBodyHandle, ProbeHit)> = None;

        let mut candidates = Vec::new();
        self.colliders_meeting(
            &AABB::new(origin.inf(&end), origin.sup(&end)),
            &mut candidates,
        );
        for (handle, ch) in candidates {
            let Some(body) = self.bodies.get(handle.0) else {
                continue;
            };
            if (skip_static && body.is_static()) || exclude.contains(&handle) {
                continue;
            }
            let Some(collider) = self.colliders.get(ch.0) else {
                continue;
            };
            if !filter.meets(collider.filter()) {
                continue;
            }
            let view = collider.view(body.position(), body.rotation());
            let hit = ray_vs_collider(origin, direction, length, &view);
            if let Some(hit) = hit {
                if earliest.as_ref().map_or(true, |(_, e)| hit.t < e.t) {
                    earliest = Some((handle, hit));
                }
            }
        }

        earliest
    }
}

/// Result of a body-identifying probe.
pub struct BodyProbeHit {
    pub body: RigidBodyHandle,
    pub hit: ProbeHit,
}

/// Probes see every solid thing the world holds, static bodies included.
///
/// A foot probe asks "how high is the ground under here, and which way does
/// it face". A level's floor is as often a spawned body as it is terrain — the
/// deck of a platform, the steps of a temple — and whether that body happens
/// to be able to move is nothing to do with whether a foot can stand on it. A
/// probe that skipped static bodies would report no ground under a character
/// plainly standing on one, and the placer reads no ground as a ledge: it
/// shortens the step and lands the foot behind the hip, which is a foot
/// dragging.
impl ProbeTarget for PhysicsWorld {
    fn raycast(
        &self,
        origin: Point3<f32>,
        direction: Vector3<f32>,
        length: f32,
    ) -> Option<ProbeHit> {
        self.raycast_excluding(origin, direction, length, &[])
    }
}

impl Default for PhysicsWorld {
    fn default() -> Self {
        Self::new(PhysicsConfig::default())
    }
}

/// Per-step manifold cache diagnostics for harness/metrics export.
use super::pipeline::manifold::ManifoldFrameStats;
impl PhysicsWorld {
    pub fn manifold_frame_stats(&self) -> ManifoldFrameStats {
        self.manifold_cache.frame_stats()
    }
}

/// The bodies `constraints` hold against the world
/// ([`ConstraintKind::anchored_body`]).
fn held_by_world(constraints: &Arena<Constraint>) -> impl Iterator<Item = RigidBodyHandle> + '_ {
    constraints
        .iter()
        .filter(|(_, constraint)| constraint.active)
        .filter_map(|(_, constraint)| constraint.kind.anchored_body())
}

/// The impulse `impulse` gives `body`, by the area its envelope shows it,
/// each part weighed by its solidity ([`silhouette::struck_area`]), and
/// bounded by the gas's speed for its mass ([`PhysicsImpulse::borne_by`]).
/// `None` out of its reach.
fn blast_impulse_on(
    body: &RigidBody,
    colliders: &Arena<Collider>,
    impulse: &PhysicsImpulse,
) -> Option<Vector3<f32>> {
    let struck = impulse.impulse_on(body.position(), |travel| {
        silhouette::struck_area(body.envelope(colliders), body.rotation().inverse() * travel)
    })?;
    Some(impulse.borne_by(struck, body.mass(), body.position()))
}

/// How hard `impulse` strikes the nearest of `body`'s envelope to it, N·s/m².
/// Zero out of its reach.
fn blast_pressure_on(
    body: &RigidBody,
    colliders: &Arena<Collider>,
    impulse: &PhysicsImpulse,
) -> f32 {
    let pose = Isometry3::from_parts(body.position().coords.into(), body.rotation());
    let centre = impulse.centre();
    let away = body
        .envelope(colliders)
        .into_iter()
        .map(|part| {
            let local = (pose * part.offset).inverse_transform_point(&centre);
            part.shape.distance_to(local)
        })
        .fold(f32::INFINITY, f32::min);
    impulse.pressure_at(away)
}

/// Where `impulse` pushes `body`: the centre of its pressure on the body's
/// envelope ([`pressure::centre_of_pressure`]), or the centre of mass where
/// it loads none of it.
fn blast_point_on(
    body: &RigidBody,
    colliders: &Arena<Collider>,
    impulse: &PhysicsImpulse,
) -> Point3<f32> {
    let pose = Isometry3::from_parts(body.position().coords.into(), body.rotation());
    pressure::centre_of_pressure(body.envelope(colliders), &pose, |at| impulse.loading_at(at))
        .unwrap_or(body.position())
}

#[cfg(test)]
mod tests {
    use std::f32::consts::FRAC_PI_2;
    use std::sync::Arc;

    use super::*;
    use crate::collision::convex_hull::cube_hull;

    /// A body placed at rest, which `create_body` starts asleep.
    ///
    /// The collider is not incidental: mass and inertia come from it, and the
    /// body-level impulse methods no-op on a body with neither.
    fn sleeping_body(world: &mut PhysicsWorld) -> RigidBodyHandle {
        let handle = world.create_body(RigidBodyDesc::dynamic().position(Point3::origin()));
        world.attach_collider(handle, ColliderDesc::sphere(0.5).density(1000.0));
        assert!(
            world.is_sleeping(handle),
            "a body placed at rest is expected to start asleep — the rest of \
             this test is meaningless otherwise"
        );
        handle
    }

    /// A body at the origin wearing one collider, turned a quarter about z
    /// by the collider's own offset, not the body's.
    fn turned_collider(world: &mut PhysicsWorld, desc: ColliderDesc) -> RigidBodyHandle {
        let handle = world.create_body(RigidBodyDesc::dynamic().position(Point3::origin()));
        let quarter = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), FRAC_PI_2);
        world.attach_collider(handle, desc.density(1000.0).offset_rotation(quarter));
        handle
    }

    /// A long box along x, turned upright by its offset, is hit where it
    /// stands and not where it would lie unturned.
    #[test]
    fn a_ray_sees_a_box_turned_by_its_collider_offset() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        turned_collider(
            &mut world,
            ColliderDesc::box_shape(Vector3::new(2.0, 0.1, 0.1)),
        );
        let up_the_post = world.raycast(Point3::new(0.0, 1.5, -5.0), Vector3::z(), 10.0);
        assert!(up_the_post.is_some(), "missed the upright box");
        let along_x = world.raycast(Point3::new(1.5, 0.0, -5.0), Vector3::z(), 10.0);
        assert!(along_x.is_none(), "hit the box where it would lie unturned");
    }

    /// A capsule along y, turned onto its side by its offset, is hit along x.
    #[test]
    fn a_ray_sees_a_capsule_turned_by_its_collider_offset() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        turned_collider(&mut world, ColliderDesc::capsule(2.0, 0.1));
        let along_x = world.raycast(Point3::new(1.5, 0.0, -5.0), Vector3::z(), 10.0);
        assert!(along_x.is_some(), "missed the capsule lying on its side");
        let up_y = world.raycast(Point3::new(0.0, 1.5, -5.0), Vector3::z(), 10.0);
        assert!(
            up_y.is_none(),
            "hit the capsule where it would stand unturned"
        );
    }

    /// A ray starting inside a hull reports nothing, as one inside a sphere
    /// or a box does, rather than a hit with no normal.
    #[test]
    fn a_ray_from_inside_a_hull_is_no_hit() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let hull = Arc::new(cube_hull(Vector3::new(1.0, 1.0, 1.0)));
        let body = world.create_body(RigidBodyDesc::dynamic().position(Point3::origin()));
        world.attach_collider(body, ColliderDesc::convex_hull(hull).density(1000.0));
        assert!(world.raycast(Point3::origin(), Vector3::x(), 5.0).is_none());
        let from_outside = world.raycast(Point3::new(-3.0, 0.0, 0.0), Vector3::x(), 5.0);
        assert!(from_outside.is_some_and(|hit| hit.normal.x < -0.9));
    }

    /// A jump commanded on a frame no substep took survives the next frame's
    /// command, which carries no jump of its own.
    #[test]
    fn an_untaken_jump_outlives_the_next_drive_command() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let body = sleeping_body(&mut world);
        let mut jumping = DriveCommand::support(Vector3::zeros(), Vector3::zeros(), 10.0, 10.0);
        jumping.allowance.verbs.jump_speed = Some(6.0);
        world.set_body_drive(body, &jumping);

        let walking = DriveCommand::support(Vector3::x(), Vector3::zeros(), 10.0, 10.0);
        world.set_body_drive(body, &walking);

        let verbs = world.bodies.get(body.0).unwrap().allowance_command().verbs;
        assert_eq!(verbs.jump_speed, Some(6.0));
    }

    #[test]
    fn applying_an_angular_impulse_wakes_the_body() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let handle = sleeping_body(&mut world);

        world.apply_angular_impulse(handle, Vector3::new(0.0, 0.0, 50.0));

        assert!(
            !world.is_sleeping(handle),
            "a driven body must wake, or it accumulates spin the integrator ignores"
        );
        assert!(world.body(handle).unwrap().angular_velocity().magnitude() > 0.0);
    }

    #[test]
    fn applying_a_linear_impulse_wakes_the_body() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let handle = sleeping_body(&mut world);

        world.apply_impulse(handle, Vector3::new(0.0, 0.0, 50.0));

        assert!(!world.is_sleeping(handle));
    }

    /// Nothing else would: a body asleep keeps no contacts to find it by, and
    /// a static one never wakes what rests on it.
    #[test]
    fn what_sleeps_on_a_static_body_wakes_when_it_is_removed() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let ball = sleeping_body(&mut world);
        let under = RigidBodyDesc::static_body().position(Point3::new(0.0, -1.0, 0.0));
        let under = world.create_body(under);
        world.attach_collider(under, ColliderDesc::box_shape(Vector3::repeat(0.5)));

        assert!(world.remove_body(under));

        assert!(!world.is_sleeping(ball), "it sleeps on over nothing");
    }

    #[test]
    fn impulses_to_a_removed_body_report_failure_rather_than_panicking() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let handle = sleeping_body(&mut world);
        world.remove_body(handle);

        assert!(!world.apply_impulse(handle, Vector3::z()));
        assert!(!world.apply_angular_impulse(handle, Vector3::z()));
    }

    /// The number of motor rows a medium drive on `handle` currently owns.
    fn medium_rows(world: &PhysicsWorld, handle: RigidBodyHandle) -> usize {
        world
            .body(handle)
            .unwrap()
            .medium_drive()
            .and_then(|c| world.constraint(c))
            .map_or(0, |c| c.kind.row_count())
    }

    #[test]
    fn a_medium_anchor_puts_its_command_in_the_constraint_arena() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let handle = sleeping_body(&mut world);

        assert!(world.set_body_drive(
            handle,
            &DriveCommand::medium(Vector3::y() * 2.0, Vector3::zeros(), 40.0, 0.0),
        ));

        assert_eq!(medium_rows(&world, handle), 4);
        assert!(
            !world.is_sleeping(handle),
            "a driven body must wake, or its rows are never solved"
        );
    }

    #[test]
    fn a_second_command_updates_the_rows_rather_than_growing_them() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let handle = sleeping_body(&mut world);

        world.set_body_drive(
            handle,
            &DriveCommand::medium(Vector3::y() * 2.0, Vector3::zeros(), 40.0, 0.0),
        );
        let first = world.body(handle).unwrap().medium_drive().unwrap();
        world.set_body_drive(
            handle,
            &DriveCommand::medium(Vector3::y() * -2.0, Vector3::zeros(), 40.0, 0.0),
        );

        assert_eq!(
            world.body(handle).unwrap().medium_drive(),
            Some(first),
            "the rows are updated in place so their warm-start impulses survive"
        );
        assert_eq!(world.constraints.len(), 1);
        assert!(matches!(
            world.constraint(first).unwrap().kind,
            ConstraintKind::MediumDrive { linear_target, .. } if linear_target.y == -2.0
        ));
    }

    /// The exclusivity the whole stage turns on: a body carrying both a support
    /// drive and medium rows toward the same target would get roughly twice the
    /// authority its actuator declares, and the rows' bounds would stop meaning
    /// anything. `BodyDrive` makes that unrepresentable; this is the check that
    /// the world's entry point maintains it in both directions.
    #[test]
    fn a_body_may_hold_only_one_drive_at_a_time() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let handle = sleeping_body(&mut world);

        world.set_body_drive(
            handle,
            &DriveCommand::medium(Vector3::y() * 2.0, Vector3::zeros(), 40.0, 0.0),
        );
        world.set_body_drive(
            handle,
            &DriveCommand::support(Vector3::x() * 5.0, Vector3::zeros(), 40.0, 0.0),
        );

        assert_eq!(
            medium_rows(&world, handle),
            0,
            "taking the support anchor must retire the motor rows"
        );
        assert!(
            world.constraints.is_empty(),
            "and retire them from the arena, not merely forget them"
        );

        world.set_body_drive(
            handle,
            &DriveCommand::medium(Vector3::y() * 2.0, Vector3::zeros(), 40.0, 0.0),
        );
        assert_eq!(medium_rows(&world, handle), 4);
    }

    #[test]
    fn removing_a_body_takes_its_motor_rows_with_it() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let handle = sleeping_body(&mut world);

        world.set_body_drive(
            handle,
            &DriveCommand::medium(Vector3::y() * 2.0, Vector3::zeros(), 40.0, 0.0),
        );
        world.remove_body(handle);

        assert!(world.constraints.is_empty());
    }

    #[test]
    fn a_static_body_takes_no_drive_at_all() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let handle = world.create_body(RigidBodyDesc::static_body().position(Point3::origin()));

        assert!(!world.set_body_drive(
            handle,
            &DriveCommand::medium(Vector3::y(), Vector3::zeros(), 40.0, 0.0),
        ));
        assert!(world.constraints.is_empty());
    }

    /// The floor a character walks on is as often a spawned body as it is
    /// terrain, and a foot probe has to find it: the right height, facing up.
    /// A stepped stylobate is the shape that matters — the collider is offset
    /// from the body it belongs to, which is where a probe that took the
    /// body's own position for the collider's would go wrong.
    #[test]
    fn a_foot_probe_finds_the_top_of_a_spawned_floor() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let slab =
            world.create_body(RigidBodyDesc::dynamic().position(Point3::new(12.0, 3.0, -7.0)));
        world.attach_collider(
            slab,
            ColliderDesc::box_shape(Vector3::new(6.0, 0.15, 6.0))
                .offset_translation(Vector3::new(0.0, 0.4, 0.0)),
        );
        let top = 3.0 + 0.4 + 0.15;

        for step in 0..16 {
            let x = 12.0 - 2.0 + step as f32 * 0.137;
            let z = -7.0 + step as f32 * 0.311;
            let origin = Point3::new(x, top + 0.35, z);
            let hit = ProbeTarget::raycast(&world, origin, -Vector3::y(), 1.2)
                .expect("a probe over the slab must find it");
            assert!(
                (hit.point.y - top).abs() < 1e-3,
                "probe found the floor at {:.4} m, not {top:.4} m",
                hit.point.y
            );
            assert!(
                hit.normal.y > 0.99,
                "the top of a slab faces up; got {:?}",
                hit.normal
            );
        }
    }

    /// And whether that body can move is nothing to do with whether a foot can
    /// stand on it. Skipping static bodies reports no ground under a character
    /// plainly standing on one, which the foot placer reads as a ledge.
    #[test]
    fn a_probe_sees_a_floor_that_cannot_move() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let plinth =
            world.create_body(RigidBodyDesc::static_body().position(Point3::new(0.0, 1.0, 0.0)));
        world.attach_collider(plinth, ColliderDesc::box_shape(Vector3::new(2.0, 0.5, 2.0)));

        let hit = ProbeTarget::raycast(&world, Point3::new(0.3, 2.0, -0.4), -Vector3::y(), 1.0)
            .expect("a static floor is still a floor");
        assert!(
            (hit.point.y - 1.5).abs() < 1e-3,
            "found it at {:.4} m",
            hit.point.y
        );
    }
    /// A foot probe onto the top of a spawned floor must report a floor, from
    /// wherever it is cast.
    ///
    /// This is the shape of a real probe — a ray from the hip toward a point
    /// near the foot, not a vertical drop — onto the shape of a real floor: a
    /// temple's stylobate, three nested boxes on one dynamic body, tilted by
    /// the fraction of a degree that settling leaves behind.
    ///
    /// The tilt is the whole test. Against an axis-aligned box a hit point
    /// lands on its own closest surface point and any way of recovering the
    /// normal looks right. Rotate the box by a thousandth of a radian and the
    /// two disagree by more than float noise, so a normal recovered from the
    /// hit point starts answering with the nearest *side* face. On a recording
    /// of a character walking on a temple, 168 of 362 hits on the floor came
    /// back as walls, and the foot placer reads a wall underfoot as no ground
    /// at all: it shortens the step, plants the foot behind the hip, and the
    /// foot drags.
    #[test]
    fn a_probe_onto_a_spawned_floor_always_finds_a_floor() {
        const TOP: f32 = 1.0;
        const STANDING_HEIGHT: f32 = 0.425;

        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        // The stylobate of `spawnables::temple` at its default size: three
        // steps, each wider than the one above it.
        let step_h = 1.0 / 3.0;
        let settled = UnitQuaternion::from_euler_angles(0.0009, 0.0004, -0.0006);
        let body = world.create_body(
            RigidBodyDesc::dynamic()
                .position(Point3::new(30.0, TOP / 2.0, -30.0))
                .rotation(settled),
        );
        for step in 0..3 {
            let grow = (2 - step) as f32 * 0.367;
            let offset = step as f32 * step_h + step_h / 2.0 - TOP / 2.0;
            world.attach_collider(
                body,
                ColliderDesc::box_shape(Vector3::new(8.67 + grow, step_h / 2.0, 13.26 + grow))
                    .offset_translation(Vector3::new(0.0, offset, 0.0)),
            );
        }

        let mut walls = 0;
        let mut casts = 0;
        let mut first: Option<(Point3<f32>, Vector3<f32>)> = None;
        for step_x in 0..40 {
            for step_z in 0..40 {
                for turn in 0..8 {
                    let hip = Point3::new(
                        24.0 + step_x as f32 * 0.25,
                        TOP + STANDING_HEIGHT,
                        -36.0 + step_z as f32 * 0.3,
                    );
                    let yaw = turn as f32 * std::f32::consts::TAU / 8.0;
                    // Probes aim at the placer's anchor: a foot's own ground,
                    // up to a stride away, and reach a standing height past it.
                    let aim = hip
                        + Vector3::new(yaw.sin(), 0.0, yaw.cos()) * (0.05 + step_x as f32 * 0.02)
                        - Vector3::y() * STANDING_HEIGHT;
                    let to_aim = aim - hip;
                    let length = to_aim.magnitude() + STANDING_HEIGHT;

                    casts += 1;
                    let hit = ProbeTarget::raycast(&world, hip, to_aim.normalize(), length)
                        .unwrap_or_else(|| panic!("no ground under a hip at {hip}"));
                    if hit.normal.y <= 0.6 {
                        walls += 1;
                        first.get_or_insert((hip, hit.normal));
                    }
                }
            }
        }

        assert_eq!(
            walls,
            0,
            "{walls} of {casts} probes onto a floor came back as a wall, first \
             {:?} from a hip at {:?} — the placer discards any normal under 0.6 \
             as not a floor",
            first.map(|f| f.1),
            first.map(|f| f.0),
        );
    }

    /// A welded body that loses a collider and re-centres keeps its weld on
    /// the same point of itself: the anchor follows the origin.
    #[test]
    fn recentring_keeps_a_weld_on_the_same_point() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let handle = world.create_body(RigidBodyDesc::dynamic().position(Point3::origin()));
        let gone = world
            .attach_collider(
                handle,
                ColliderDesc::sphere(0.3).offset_translation(Vector3::new(-1.0, 0.0, 0.0)),
            )
            .unwrap();
        world.attach_collider(
            handle,
            ColliderDesc::sphere(0.3).offset_translation(Vector3::new(1.0, 0.0, 0.0)),
        );
        let weld = world.create_constraint(ConstraintKind::world_fixed(
            handle,
            Point3::new(1.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            &UnitQuaternion::identity(),
            0.0,
            f32::MAX,
        ));

        world.detach_collider(handle, gone);
        world.recenter_on_colliders(handle);

        let ConstraintKind::Fixed { local_anchor_b, .. } = world.constraint(weld).unwrap().kind
        else {
            unreachable!("a weld")
        };
        let body = world.body(handle).unwrap();
        let anchored = body.position() + body.rotation() * local_anchor_b;
        assert!(
            (anchored - Point3::new(1.0, 0.0, 0.0)).norm() < 1e-4,
            "the weld moved to {anchored:?}"
        );
    }

    /// The fracture remnant case: a compound loses every child but one, and
    /// the survivor sits far from the body origin.
    #[test]
    fn recentring_moves_the_origin_onto_the_lone_survivor() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let handle = world.create_body(RigidBodyDesc::dynamic().position(Point3::origin()));
        let near = world
            .attach_collider(
                handle,
                ColliderDesc::box_shape(Vector3::new(0.5, 0.1, 0.4))
                    .offset_translation(Vector3::new(0.0, 0.0, 0.0))
                    .density(500.0),
            )
            .unwrap();
        world.attach_collider(
            handle,
            ColliderDesc::box_shape(Vector3::new(0.5, 0.1, 0.4))
                .offset_translation(Vector3::new(0.0, 0.0, 4.0))
                .density(500.0),
        );

        world.detach_collider(handle, near);
        world.recenter_on_colliders(handle);

        let body = world.body(handle).unwrap();
        assert!(
            (body.position() - Point3::new(0.0, 0.0, 4.0)).norm() < 1e-4,
            "the origin must land on the survivor, not stay at the vanished compound's centre: {:?}",
            body.position()
        );
        let survivor_offset = world
            .collider(*body.colliders().first().unwrap())
            .unwrap()
            .offset()
            .translation
            .vector;
        assert!(
            survivor_offset.norm() < 1e-4,
            "the survivor must not move in the world: offset {:?}",
            survivor_offset
        );

        // The phantom arm's Steiner inertia is gone: the same angular impulse
        // now spins the plank far faster than it did about the old origin.
        world.apply_angular_impulse(handle, Vector3::new(10.0, 0.0, 0.0));
        let recentred_spin = world.body(handle).unwrap().angular_velocity().magnitude();

        let mut stale = PhysicsWorld::new(PhysicsConfig::default());
        let stale_handle = stale.create_body(RigidBodyDesc::dynamic().position(Point3::origin()));
        stale.attach_collider(
            stale_handle,
            ColliderDesc::box_shape(Vector3::new(0.5, 0.1, 0.4))
                .offset_translation(Vector3::new(0.0, 0.0, 4.0))
                .density(500.0),
        );
        stale.apply_angular_impulse(stale_handle, Vector3::new(10.0, 0.0, 0.0));
        let stale_spin = stale
            .body(stale_handle)
            .unwrap()
            .angular_velocity()
            .magnitude();

        assert!(
            recentred_spin > stale_spin * 10.0,
            "recentred spin {recentred_spin} should dwarf the off-origin body's {stale_spin}"
        );
    }
}
