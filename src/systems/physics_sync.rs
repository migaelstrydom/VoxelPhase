//! Physics synchronization system.
//!
//! This system is the single point of integration between the physics engine
//! and the ECS world. It:
//! 1. Steps the physics simulation
//! 2. Syncs physics state back to ECS components

use nalgebra::Vector3;
use specs::{Entities, Join, Read, ReadStorage, System, Write, WriteStorage};

use crate::components::{Orientation, Position, RigidBodyComponent, Velocity};
use crate::debug::{DebugLines, DebugLog, DebugOverlays};
use crate::drive::{apply_drive, Actuator, BodyMotion, DriveIntent};
use crate::foliage::{Foliage, FoliageDrag, LeafDrag};
use crate::physics::{
    FrameProfile, PhysicsImpulseQueue, PhysicsWorld, SequentialStepper, Stepper,
    SubstepForceProvider,
};
use crate::pump::{PumpRecoil, WaterPump};
use crate::terrain::TerrainWorld;
use crate::time::{Time, MAX_FRAME_DELTA};
use crate::water::buoyancy::BuoyancyForceProvider;
use crate::water::{WaterSleepTracker, WaterWorld};

/// ECS resource wrapping the physics world and its stepping strategy.
pub struct PhysicsResource {
    pub world: PhysicsWorld,
    stepper: Option<Box<dyn Stepper>>,
}

impl PhysicsResource {
    pub fn new(world: PhysicsWorld, stepper: Box<dyn Stepper>) -> Self {
        Self {
            world,
            stepper: Some(stepper),
        }
    }

    pub fn stepper(&self) -> &dyn Stepper {
        self.stepper
            .as_ref()
            .expect("stepper taken during step")
            .as_ref()
    }
}

/// The game's fixed physics step, in seconds.
pub const PHYSICS_STEP: f32 = 1.0 / 240.0;

impl Default for PhysicsResource {
    fn default() -> Self {
        Self {
            world: PhysicsWorld::default(),
            // The substep cap covers the longest frame the game advances,
            // MAX_FRAME_DELTA: 12 × 1/240 = 0.05 s, so physics keeps real
            // time down to 20 FPS and steps exactly what every other system
            // does on a frame longer than that. At 8 the budget was 0.0333 s
            // — exactly 30 FPS — which a 30Hz display sits right on,
            // discarding ~2% of every frame.
            //
            // The cap only binds below its own frame rate, so this costs
            // nothing above 20 FPS: the substep count comes from the
            // accumulator, not the cap. Verified in `tests/substep_budget.rs`.
            stepper: Some(Box::new(SequentialStepper::new(
                PHYSICS_STEP,
                (MAX_FRAME_DELTA / PHYSICS_STEP).round() as u32,
            ))),
        }
    }
}

/// Steps physics simulation and syncs state to ECS.
pub struct PhysicsSyncSystem {
    water_sleep_tracker: WaterSleepTracker,
}

impl Default for PhysicsSyncSystem {
    fn default() -> Self {
        Self {
            water_sleep_tracker: WaterSleepTracker::new(),
        }
    }
}

impl PhysicsSyncSystem {
    /// Push this frame's command down into the engine.
    ///
    /// The discrete verbs are consumed here — on gameplay's side of the seam,
    /// so the physics world never writes back into an ECS component and
    /// `DriveIntent` stays write-only from gameplay's side.
    ///
    /// The `Actuator`'s anchor rides along in the command, and the engine
    /// picks the delivery path from it: a character's reaction goes into what
    /// holds it up, a platform's into the world.
    fn push_drive_intent(
        physics: &mut PhysicsWorld,
        intents: &mut WriteStorage<DriveIntent>,
        actuators: &ReadStorage<Actuator>,
        bodies: &ReadStorage<RigidBodyComponent>,
    ) {
        for (intent, actuator, body) in (intents, actuators, bodies).join() {
            apply_drive(physics, body.0, intent, actuator);
        }
    }

    fn sync_physics_to_ecs(
        physics: &PhysicsWorld,
        positions: &mut WriteStorage<Position>,
        velocities: &mut WriteStorage<Velocity>,
        orientations: &mut WriteStorage<Orientation>,
        bodies: &ReadStorage<RigidBodyComponent>,
    ) {
        for (pos, vel, orient, body) in (positions, velocities, orientations, bodies).join() {
            if let Some(rb) = physics.body(body.0) {
                pos.0 = Vector3::new(rb.position().x, rb.position().y, rb.position().z);
                vel.0 = rb.linear_velocity();
                orient.0 = rb.rotation();
            }
        }
    }

    /// Report what each gained actuator borrowed from its contacts.
    ///
    /// `Actuator::drive_gain` above `1.0` lets a body push harder through a
    /// contact than that contact's friction permits (§11, decision D1). The
    /// decision is settled; the obligation it came with is that the cheat be
    /// watchable rather than merely admitted, so every driven body that has
    /// one reports the force it borrowed and how often its rows ran out of
    /// budget. A body driving at the honest bound prints nothing.
    /// Where the last physics frame's time went, stage by stage, so a slow
    /// frame in the game can be read against `physics_perf`'s numbers.
    fn log_frame_profile(profile: &FrameProfile, debug_log: &mut DebugLog) {
        for (stage, time) in profile.iter() {
            debug_log.add(
                format!("Physics/Time/{}", stage.label()),
                format!("{:.3} ms", time.as_secs_f64() * 1000.0),
            );
        }
        debug_log.add(
            "Physics/Time/total",
            format!(
                "{:.3} ms over {} substeps",
                profile.total().as_secs_f64() * 1000.0,
                profile.substeps
            ),
        );
    }

    fn log_traction_usage(
        physics: &PhysicsWorld,
        actuators: &ReadStorage<Actuator>,
        bodies: &ReadStorage<RigidBodyComponent>,
        debug_log: &mut DebugLog,
    ) {
        for (actuator, body) in (actuators, bodies).join() {
            if actuator.drive_gain <= 1.0 {
                continue;
            }
            let Some(usage) = physics.traction_usage(body.0) else {
                continue;
            };
            let weight = physics
                .body(body.0)
                .map(|rb| rb.mass() * physics.config().gravity.magnitude())
                .unwrap_or(0.0);
            let borrowed_weights = if weight > 0.0 {
                usage.borrowed_force / weight
            } else {
                0.0
            };
            let key = format!("Physics/Traction/{}", body.0 .0.into_raw_parts().0);
            debug_log.add(
                key,
                format!(
                    "gain {:.1} borrowed {:.0} N ({:.2} body weights), saturated {:.0}% of {} frames",
                    actuator.drive_gain,
                    usage.borrowed_force,
                    borrowed_weights,
                    usage.saturation() * 100.0,
                    usage.driving_frames,
                ),
            );
        }
    }

    /// Report what each granted actuator has conjured.
    ///
    /// The other half of R8's obligation. An allowance does not borrow against
    /// a contact the way the drive gain does — it invents momentum outright —
    /// so what it spends is counted as it is spent, and the two kinds of jump
    /// are reported separately: decision D2a's whole cost is that the same
    /// player action is conservative or not depending on a one-frame timing,
    /// and `conjured` is how often that actually happened.
    fn log_allowance_usage(
        physics: &PhysicsWorld,
        actuators: &ReadStorage<Actuator>,
        bodies: &ReadStorage<RigidBodyComponent>,
        debug_log: &mut DebugLog,
    ) {
        for (actuator, body) in (actuators, bodies).join() {
            if actuator.allowance.is_none() {
                continue;
            }
            let Some(usage) = physics.allowance_usage(body.0) else {
                continue;
            };
            let key = format!("Physics/Allowance/{}", body.0 .0.into_raw_parts().0);
            debug_log.add(
                key,
                format!(
                    "steer {:.0} N·s, shaping {:.0} N·s, yaw {:.0} N·m·s, jumps {} \
                     ({} conjured, {:.0} N·s)",
                    usage.steer_impulse,
                    usage.shaping_impulse,
                    usage.yaw_impulse,
                    usage.supported_jumps + usage.unsupported_jumps,
                    usage.unsupported_jumps,
                    usage.jump_impulse,
                ),
            );
        }
    }

    /// Pull the measurement channel up out of the engine.
    ///
    /// Separate from `sync_physics_to_ecs` because it is a different channel,
    /// not a different field: `BodyMotion` is what a drive's commander reads
    /// to decide what to command next, and nothing writes to it but this.
    fn pull_body_motion(
        physics: &PhysicsWorld,
        motions: &mut WriteStorage<BodyMotion>,
        bodies: &ReadStorage<RigidBodyComponent>,
    ) {
        for (motion, body) in (motions, bodies).join() {
            if let Some(rb) = physics.body(body.0) {
                motion.linear = rb.linear_velocity();
                motion.angular = rb.angular_velocity();
            }
        }
    }
}

impl<'a> System<'a> for PhysicsSyncSystem {
    type SystemData = (
        Write<'a, PhysicsResource>,
        Option<Read<'a, TerrainWorld>>,
        Read<'a, Time>,
        WriteStorage<'a, Position>,
        WriteStorage<'a, Velocity>,
        WriteStorage<'a, Orientation>,
        ReadStorage<'a, RigidBodyComponent>,
        WriteStorage<'a, DriveIntent>,
        ReadStorage<'a, Actuator>,
        WriteStorage<'a, BodyMotion>,
        Write<'a, DebugLines>,
        Write<'a, DebugLog>,
        Write<'a, DebugOverlays>,
        Write<'a, PhysicsImpulseQueue>,
        Option<Read<'a, WaterWorld>>,
        ReadStorage<'a, Foliage>,
        Entities<'a>,
        ReadStorage<'a, WaterPump>,
    );

    fn run(
        &mut self,
        (
            mut physics,
            terrain_opt,
            time,
            mut positions,
            mut velocities,
            mut orientations,
            bodies,
            mut drive_intents,
            actuators,
            mut body_motions,
            mut debug_lines,
            mut debug_log,
            mut debug_overlays,
            mut impulse_queue,
            water_opt,
            foliage,
            entities,
            pumps,
        ): Self::SystemData,
    ) {
        let frame_dt = time.delta_seconds();
        let logging = debug_log.is_recording();
        physics.world.keep_contact_snapshot(logging);

        // Push the drive command for actuated bodies (player, platforms, etc.)
        Self::push_drive_intent(&mut physics.world, &mut drive_intents, &actuators, &bodies);

        let impulses: Vec<_> = impulse_queue.drain().collect();

        let water_query = water_opt.as_deref().map(WaterWorld::query);

        // Wake sleeping bodies whose water surface has changed, or that
        // falling water strikes.
        if let Some(ref query) = water_query {
            let sleeping = physics.world.sleeping_bodies();
            for handle in &sleeping {
                if let Some(body) = physics.world.body(*handle) {
                    let reach = physics.world.reach(*handle);
                    if self
                        .water_sleep_tracker
                        .should_wake(*handle, query, body.position(), reach)
                    {
                        physics.world.wake_body(*handle);
                    }
                }
            }
        }

        // Build per-substep force providers.
        let buoyancy_provider = water_query.as_ref().map(|query| {
            let affected: Vec<_> = (&bodies)
                .join()
                .filter_map(|b| {
                    let body = physics.world.body(b.0)?;
                    body.is_dynamic().then_some(b.0)
                })
                .collect();
            BuoyancyForceProvider::new(query, affected)
        });
        let foliage_drag = {
            let volumes: Vec<_> = foliage.join().map(Foliage::drag_volume).collect();
            (!volumes.is_empty()).then(|| {
                FoliageDrag::new(
                    LeafDrag::default(),
                    volumes,
                    &physics.world,
                    (&bodies).join().map(|b| b.0),
                    frame_dt,
                )
            })
        };
        // Each running pump pushed back by the water it throws.
        let pump_recoil = water_opt.as_deref().map(|water| {
            PumpRecoil::of(
                (&entities, &pumps, &bodies)
                    .join()
                    .map(|(entity, pump, body)| (entity, pump, body.0)),
                water,
            )
        });
        let mut providers: Vec<&dyn SubstepForceProvider> = Vec::new();
        if let Some(p) = buoyancy_provider.as_ref() {
            providers.push(p);
        }
        if let Some(p) = pump_recoil.as_ref().filter(|p| !p.is_idle()) {
            providers.push(p);
        }
        if let Some(p) = foliage_drag.as_ref().filter(|p| !p.is_idle()) {
            providers.push(p);
        }

        // Step physics with terrain as static geometry
        let mut physics_substeps = 0u32;
        if let Some(ref terrain) = terrain_opt {
            if let Some(mut stepper) = physics.stepper.take() {
                let result = stepper.step(
                    &mut physics.world,
                    frame_dt,
                    &**terrain,
                    &impulses,
                    &providers,
                    &mut debug_lines,
                );
                physics_substeps = result.substeps;
                physics.stepper = Some(stepper);
            }
        }

        // Record water levels for awake buoyant bodies (used next frame
        // to detect surface changes under sleeping bodies).
        if let Some(ref query) = water_query {
            for body_comp in (&bodies).join() {
                let handle = body_comp.0;
                if physics.world.is_sleeping(handle) {
                    continue;
                }
                if let Some(body) = physics.world.body(handle) {
                    if body.is_dynamic() {
                        self.water_sleep_tracker
                            .record(handle, query, body.position());
                    }
                }
            }
            self.water_sleep_tracker
                .retain_existing(|handle| physics.world.body(handle).is_some());
        }

        // Debug visualization and logging
        physics.world.debugger().add_contact_overlays(
            physics.world.contact_events(),
            &mut debug_overlays,
            &mut debug_lines,
        );
        let sleeping_bodies = physics.world.sleeping_bodies();
        physics.world.debugger().add_sleep_overlays(
            physics.world.bodies(),
            physics.world.colliders_arena(),
            &sleeping_bodies,
            &mut debug_overlays,
        );
        if let Some(ref terrain) = terrain_opt {
            physics.world.debugger().add_broadphase_patch_overlays(
                physics.world.bodies(),
                physics.world.colliders_arena(),
                &**terrain,
                physics.world.config().contact_margin,
                &sleeping_bodies,
                &mut debug_overlays,
            );
        }
        physics.world.debugger().add_collider_shape_overlays(
            physics.world.bodies(),
            physics.world.colliders_arena(),
            &mut debug_overlays,
        );
        physics.world.debugger().add_suspension_overlays(
            physics.world.suspensions().map(|(_, _, readout)| readout),
            &mut debug_overlays,
        );
        if logging {
            Self::log_frame_profile(physics.world.frame_profile(), &mut debug_log);
            Self::log_traction_usage(&physics.world, &actuators, &bodies, &mut debug_log);
            Self::log_allowance_usage(&physics.world, &actuators, &bodies, &mut debug_log);
            physics.world.debugger().write_debug_log(
                &mut debug_log,
                physics.world.config().contact_margin,
                physics.world.config().warm_start_depth_slop,
            );
            let fixed_dt = physics.stepper().fixed_dt();
            let gravity = physics.world.config().gravity;
            debug_log.add("Physics/Config/FrameDt", format!("{:.5}", frame_dt));
            debug_log.add("Physics/Config/FixedDt", format!("{:.5}", fixed_dt));
            debug_log.add("Physics/Config/Substeps", physics_substeps.to_string());
            debug_log.add(
                "Physics/Config/Gdt",
                format!("{:.5}", gravity.magnitude() * fixed_dt),
            );
            debug_log.add(
                "Physics/Config/GyDt",
                format!("{:.5}", gravity.y * fixed_dt),
            );
        }

        // Sync physics state back to ECS components
        Self::sync_physics_to_ecs(
            &physics.world,
            &mut positions,
            &mut velocities,
            &mut orientations,
            &bodies,
        );

        Self::pull_body_motion(&physics.world, &mut body_motions, &bodies);
    }
}
