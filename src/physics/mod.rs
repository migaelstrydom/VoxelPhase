//! Rigid body physics engine.
//!
//! This module provides a handle-based physics simulation with:
//! - Rigid bodies with position, rotation, and velocities
//! - Collision shapes (sphere, with more to come)
//! - Collision detection and response
//! - Integration with external static geometry (terrain)
//!
//! # Architecture
//!
//! The physics engine is self-contained and communicates with the game via:
//! - Handles (opaque identifiers for physics objects)
//! - Descriptors (immutable specs for creating objects)
//! - The StaticGeometry trait (for terrain collision)
//!
//! # Usage
//!
//! ```ignore
//! use physics::{PhysicsWorld, PhysicsConfig, RigidBodyDesc, ColliderDesc};
//!
//! // Create the physics world
//! let mut physics = PhysicsWorld::new(PhysicsConfig::default());
//!
//! // Create a dynamic body
//! let body = physics.create_body(RigidBodyDesc::dynamic().position(Point3::new(0.0, 10.0, 0.0)));
//!
//! // Attach a sphere collider
//! physics.attach_collider(body, ColliderDesc::sphere(0.5).restitution(0.8));
//!
//! // Step simulation
//! physics.step(1.0 / 60.0, &terrain);
//!
//! // Read back state
//! let pos = physics.body(body).unwrap().position();
//! ```

mod atmosphere;
pub mod bench_harness;
mod body;
mod broadphase;
mod bulk;
pub mod ccd;
mod collider;
mod collider_bounds;
mod collider_shape;
mod collider_view;
mod collision_filter;
pub mod constraint;
mod contact_event;
mod contact_work;
mod debug;
pub mod drive;
mod energy_audit;
pub mod fluid_drag;
mod force_provider;
pub mod grounding;
mod handle;
mod hit;
mod impact;
mod impulses;
mod math;
mod narrowphase;
mod pipeline;
mod pressure;
pub mod profile;
mod ray_cast;
mod rest_pose;
mod shape_cast;
mod shape_changes;
mod silhouette;
mod sleep;
pub mod solver;
mod sphere_cast;
mod split;
mod static_geometry;
mod static_surface;
pub mod stepping;
mod sweep;
mod world;

pub use atmosphere::Atmosphere;
pub use body::{BodyType, RigidBody, RigidBodyDesc};
pub use bulk::{BulkShape, Envelope, EnvelopePart, MassPartRef, MassParts, Volume};
pub use ccd::{CcdStrategy, SweepClampCcd};
pub use collider::{Collider, ColliderDesc, ColliderMaterial, FrictionModel, HARD_GIVE};
pub use collider_shape::{ColliderShape, SolidSurface, CORNER_ROUNDING};
pub use collider_view::ColliderView;
pub use collision_filter::{CollisionFilter, Layers};
pub use constraint::keep_attitude::Righting;
pub use constraint::spring::Spring;
pub use constraint::spring_slider::SpringSlider;
pub use constraint::suspension::{
    SuspensionAxis, SuspensionDesc, SuspensionHit, SuspensionReadout,
};
pub use constraint::{Constraint, ConstraintHandle, ConstraintKind};
pub use contact_event::{ContactEvent, ContactSource};
pub use contact_work::ContactWorkLedger;
pub use debug::add_suspension_overlay;
pub use drive::{
    Allowance, AllowanceCommand, AllowanceUsage, DriveCommand, ReactionAnchor, SupportConfig,
    SupportContact, SupportResolver, SupportSet, SupportSets, VerticalProjection, VerticalVerbs,
};
pub use energy_audit::{energy_per_kg, EnergyAudit};
pub use force_provider::{ForceContext, ForceOutput, MediumDrag, SubstepForceProvider};
pub use handle::{ColliderHandle, RigidBodyHandle};
pub use hit::{Hit, HitConfig, HitSide, Patch, Shove};
pub use impact::{Impact, ImpactLedger};
pub use impulses::{Loading, PhysicsImpulse, PhysicsImpulseQueue};
pub use profile::{FrameProfile, PhysicsStage};
pub use rest_pose::resting_turn;
pub use solver::{
    ConstraintSolver, IdentityConditioner, ManifoldConditioner, ManifoldConditions, PgsNgsConfig,
    PgsNgsSolver, ShockPropagationConditioner, ShockPropagationConfig, TeamConfig,
};
pub use sphere_cast::{CastObstacles, SphereCast, SphereCastHit};
pub use split::{BodyTraits, Split};
pub use static_geometry::StaticGeometry;
pub use static_surface::{StaticSurface, SurfaceResponse, YIELDING_GIVE};
pub use stepping::{FixedTimestep, SequentialStepper, Stepper};
pub use sweep::{BodySweep, SweepHit, SweepObstacle, SweptSurface};
pub use world::{BodyProbeHit, PhysicsConfig, PhysicsWorld};
