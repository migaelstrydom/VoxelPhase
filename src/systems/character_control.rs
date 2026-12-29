use crate::animation::humanoid::BodyFrame;
use crate::character::grab::{self, GrabConfig, ReachFrame};
use crate::character::ledge::{Grip, GripFrame, SensedEdge};
use crate::character::locomotion::{AirSteering, Jump, JumpKind};
use crate::character::{
    approach, facing_from_rotation, ArmState, AttitudeControl, CharacterIntent, CharacterState,
    Dragged, EntryEffects, Facts, Grounding, Immersion, LocomotionConfig, LocomotionInput,
    LocomotionState, MovementRule, RuleSpeeds, Throws,
};
use crate::components::{Position, RigidBodyComponent, Rotation};
use crate::debug::DebugOverlays;
use crate::drive::{Actuator, BodyMotion, DriveIntent};
use crate::foliage::{leaf_depth, Foliage, LeafDrag};
use crate::harm::Harm;
use crate::physics::constraint::keep_attitude;
use crate::physics::{PhysicsWorld, RigidBodyHandle};
use crate::rendering::colour::Colour;
use crate::systems::PhysicsResource;
use crate::time::Time;
use nalgebra::{Point3, UnitQuaternion, Vector3};
use specs::{Join, LendJoin, Read, ReadExpect, ReadStorage, System, Write, WriteStorage};

/// Owns all `CharacterState` transitions (locomotion and arm) and applies
/// physics effects. Reads `CharacterIntent` as input and `Grounding` as the
/// world's answer.
///
/// This system is deliberately blind to *who* it is driving: it joins on the
/// locomotion components alone, so the player and every AI creature carrying
/// them go through exactly the same FSM, coyote time, jump buffering and
/// grabbing. Whoever fills the intent decides the behaviour.
///
/// The locomotion state machine is `LocomotionState`'s own: this system
/// conditions the intent and the contacts into its facts and requests, ticks
/// it, and applies what entering a state does.
///
/// A swimmer lies over to stroke and stands up to tread or come ashore: the
/// pitch is eased here and handed to the body's `AttitudeControl`.
pub struct CharacterControlSystem;

impl<'a> System<'a> for CharacterControlSystem {
    type SystemData = (
        Read<'a, Time>,
        ReadExpect<'a, GrabConfig>,
        Write<'a, PhysicsResource>,
        WriteStorage<'a, CharacterIntent>,
        WriteStorage<'a, CharacterState>,
        ReadStorage<'a, LocomotionConfig>,
        ReadStorage<'a, Grounding>,
        ReadStorage<'a, Position>,
        ReadStorage<'a, RigidBodyComponent>,
        WriteStorage<'a, Rotation>,
        WriteStorage<'a, DriveIntent>,
        ReadStorage<'a, Actuator>,
        ReadStorage<'a, BodyMotion>,
        ReadStorage<'a, Immersion>,
        ReadStorage<'a, AttitudeControl>,
        ReadStorage<'a, Throws>,
        Write<'a, DebugOverlays>,
        ReadStorage<'a, Foliage>,
        WriteStorage<'a, Harm>,
        ReadStorage<'a, Dragged>,
    );

    fn run(&mut self, data: Self::SystemData) {
        let (
            time,
            grab_config,
            mut physics_res,
            mut intents,
            mut character_states,
            configs,
            groundings,
            positions,
            rigid_bodies,
            mut rotations,
            mut drive_intents,
            actuators,
            body_motions,
            immersions,
            attitudes,
            throws,
            mut debug_overlays,
            foliage,
            mut harms,
            dragged,
        ) = data;
        let dt = time.delta_seconds();

        // The axis the vertical verbs and the gait's speed measure are taken
        // along. A world with no gravity has no up, and then every axis is a
        // walking axis.
        let up = physics_res
            .world
            .config()
            .gravity_direction()
            .map(|down| -down.into_inner())
            .unwrap_or_else(Vector3::zeros);

        for (
            target,
            state,
            config,
            grounding,
            pos,
            rb,
            rotation,
            drive,
            motion,
            _,
            immersion,
            attitude,
            throws,
            harm,
            held,
        ) in (
            &mut intents,
            &mut character_states,
            &configs,
            &groundings,
            &positions,
            &rigid_bodies,
            &mut rotations,
            &mut drive_intents,
            &body_motions,
            &actuators,
            (&immersions).maybe(),
            (&attitudes).maybe(),
            (&throws).maybe(),
            (&mut harms).maybe(),
            (&dragged).maybe(),
        )
            .join()
        {
            let immersion = immersion.copied().unwrap_or_default();
            // Grounding is one contact-derived answer for every body, and a
            // contact set chatters where a probe's reach did not: a walking
            // capsule leaves the floor between footfalls. The forgiveness
            // window is where that leniency now lives, named and tunable.
            let support = state.conditioning.support(grounding, dt, config);
            let is_grounded = support.is_grounded;
            let move_dir = target.direction;
            let character_body = rb.0;
            // Dragged, a character that does not push gives way.
            let gives_way = held.is_some() && move_dir.magnitude() <= f32::EPSILON;
            // Staggered by a blow, the feet slide and nothing steers the
            // body in the air: the blow carries it.
            let staggering = harm.as_ref().is_some_and(|harm| harm.staggering > 0.0);

            // Dragged, its hands are at what has it: it catches no edge.
            if held.is_some() {
                target.edge = None;
            }

            // --- Locomotion state transition ---
            let requests = state.conditioning.requests(target, dt, config);
            target.takeoff = None;
            target.landing = None;
            target.edge = None;
            let sensed_edge = requests.edge;
            let attitude_now = physics_res
                .world
                .body(character_body)
                .map(|body| body.rotation());
            let input = LocomotionInput {
                dt,
                facts: Facts {
                    grounded: is_grounded,
                    ground_normal: support.normal.filter(|_| is_grounded),
                    immersion,
                    position: Point3::from(pos.0),
                    velocity: motion.linear,
                    tilt: attitude_now.map_or(0.0, |rotation| tilt_of(&rotation)),
                    face_up: attitude_now.is_some_and(|rotation| (rotation * Vector3::z()).y > 0.0),
                    since_contact: state.conditioning.since_contact(),
                    knocked: harm.and_then(|harm| harm.knock.take()),
                },
                requests,
                config,
            };
            let (next, effects) = state.locomotion.advance(&input);
            state.locomotion = next;
            state.conditioning.apply(&effects);
            if let Some(vy) = effects.vertical_speed {
                drive.jump(vy);
            }
            if let Some(air) = effects.air_speed {
                state.air_speed = air;
            }
            if effects.cut_rise {
                drive.cut_rise(config.jump_cutoff_factor);
            }
            set_velocity_for_entry(
                &mut physics_res.world,
                character_body,
                &effects,
                is_grounded,
            );
            if effects.buckle {
                buckle(
                    &mut physics_res.world,
                    character_body,
                    config.down.buckle_rate,
                );
            }
            let hanging = matches!(state.locomotion, LocomotionState::Ledge(_));
            let in_control = state.locomotion.in_control();
            Grip::reconcile(
                &mut state.grip,
                &mut physics_res.world,
                &GripFrame {
                    body: character_body,
                    state: &state.locomotion,
                    sensed: sensed_edge.as_ref(),
                    config,
                    dt,
                },
            );

            // Variable-height jump: cut upward velocity on early release. The
            // cut acts on a rise only, so there is nothing to test here — a
            // falling character has no jump left to shorten.
            if target.jump_released && state.locomotion.allows_jump_cutoff() {
                drive.cut_rise(config.jump_cutoff_factor);
            }

            let ground_speed = resolve_ground_speed(target, config)
                * wading_stride(
                    &foliage,
                    &physics_res.world,
                    character_body,
                    state.arm.held(),
                );

            // --- Yaw drive (physics body → Rotation, input → angular velocity) ---
            // Read against the pitch the body is being held at: a swimmer's
            // front faces the floor, and its heading is along its length.
            let current_yaw = {
                let body = physics_res.world.body(character_body);
                body.map(|b| {
                    keep_attitude::yaw_of(&keep_attitude::heading(&b.rotation(), state.body_pitch))
                })
                .unwrap_or(rotation.0)
            };
            // Knocked down, the character heads the way its body lies, as
            // its figure is drawn, and gets up facing that way.
            rotation.0 = physics_res
                .world
                .body(character_body)
                .filter(|_| !in_control)
                .map_or(current_yaw, |b| {
                    keep_attitude::yaw_of(&BodyFrame::of(&b.rotation()).heading)
                });

            // A hanger faces the wall it hangs on, whichever way the stick
            // shimmies it; a thrower faces its throw, whichever way it is
            // moving.
            let wall = sensed_edge
                .filter(|_| hanging)
                .map(|sensed| -sensed.at.outward.into_inner());
            // A back-jump going straight out, the stick no say in it, turns to
            // face where it flies.
            let flight = matches!(
                state.locomotion,
                LocomotionState::Jump(Jump {
                    kind: JumpKind::BackJump,
                    steering: AirSteering::Locked { .. },
                    ..
                })
            )
            .then(|| across(motion.linear, &up))
            .filter(|planar| planar.magnitude() > 0.5)
            .map(|planar| planar.normalize());
            let heading = match (wall, throws.and_then(Throws::facing), flight) {
                _ if !in_control => None,
                (Some(wall), _, _) => Some((wall, config.turn_aggression)),
                (None, Some(aim), _) => Some((aim, config.throw_turn_aggression)),
                (None, None, Some(flight)) => Some((flight, config.turn_aggression)),
                // One dragged off faces what has them, and pulls away from it
                // backwards.
                (None, None, None) => held
                    .map(|dragged| across(dragged.by.coords - pos.0, &up))
                    .or(target.face)
                    .filter(|face| face.magnitude() > 0.001)
                    .or_else(|| (move_dir.magnitude() > 0.001).then_some(move_dir))
                    .map(|heading| (heading, config.turn_aggression)),
            };
            if let Some((heading, aggression)) = heading {
                let target_yaw = -heading.z.atan2(heading.x) + std::f32::consts::PI / 2.0;
                let yaw_error = wrap_angle(target_yaw - current_yaw);
                drive.angular_target = Vector3::new(0.0, yaw_error * aggression, 0.0);
            } else {
                drive.angular_target = Vector3::zeros();
            }

            // --- Apply the movement rule for the resolved locomotion state ---
            //
            // The rule states a speed relative to whatever is holding the
            // character up, because that is what a walk is: asking for 0 m/s
            // while standing on a moving platform is asking to be dragged off
            // the back of it.
            //
            // At a supporting contact that frame costs nothing to state: the
            // traction row drives the *relative* velocity across the contact,
            // so the target is already read in the support's frame and adding
            // the platform's velocity here would hand the character the deck
            // twice — a passenger who walks off on his own.
            //
            // The one case that does need it stated is the forgiveness
            // window. There the contacts are gone and the same target is
            // chased out of the actuator's allowance instead, which is a
            // world-frame chase with no support left to be relative to. A
            // walker on a platform is in that window at every footfall, and
            // aiming him at a world standstill for it drags him off the back
            // a few centimetres at a time.
            let swimming = matches!(state.locomotion, LocomotionState::Swim(_));
            let mut rule = state.locomotion.movement_rule(
                move_dir,
                &RuleSpeeds {
                    ground: ground_speed,
                    air: state.air_speed,
                    air_accel: config.air_steer_speed,
                    swim: config.swim.speed(target.sprint),
                    swim_accel: config.swim.accel(target.sprint),
                },
            );
            if is_grounded && !grounding.is_grounded {
                rule.target += across(support.surface_velocity, &up);
            }
            // A swimmer's speed is through the water, and the water moves: one
            // treading in a river goes down it, as drag would take it anyway.
            if swimming {
                rule.target += across(immersion.current(), &up);
            }
            // Standing over a drop, held by the brink alone, the body is
            // steered off it through the same support that holds it.
            if let (LocomotionState::OnFoot(_), Some(outward), Some(probe)) =
                (state.locomotion, grounding.over_drop, config.drop_probe)
            {
                rule.target = probe.slide_off(rule.target, outward);
            }
            // Whether the ground the character last stood on was still as it
            // left. `support` has let go by the time a walk-off clamps, so the
            // ground left is asked for by name.
            let left_still_ground =
                state.conditioning.departed().surface_velocity.norm() <= STILL_GROUND;
            apply_movement_rule(drive, rule, left_still_ground);
            if staggering || gives_way {
                drive.slack = true;
                drive.steer_accel = None;
            }

            // --- Attitude: lie over to stroke, stand up to tread or wade;
            // knocked down, lie along the heading until getting up ---
            let stroking = swimming && move_dir.magnitude() > 0.001;
            let target_pitch = if swimming {
                config.swim.pitch(stroking)
            } else {
                0.0
            };
            let rate = config
                .swim
                .pitch_rate_toward(state.body_pitch, target_pitch);
            // A body caught by an edge stands up as the grip carries it.
            state.body_pitch = match state.locomotion {
                LocomotionState::Ledge(_) => state.grip.map_or(0.0, |grip| grip.pitch(config)),
                LocomotionState::Down(down) => down.pitch(state.body_pitch, &config.down, dt),
                _ => approach(state.body_pitch, target_pitch, rate, dt),
            };
            if let Some(attitude) = attitude {
                attitude.hold(
                    &mut physics_res.world,
                    state.body_pitch,
                    state.locomotion.attitude_hold(config),
                );
            }

            // --- Arm state transitions ---
            let facing = facing_from_rotation(rotation.0);
            let character_pos = Point3::new(pos.0.x, pos.0.y, pos.0.z);

            let was_holding = matches!(state.arm, ArmState::Holding { .. });
            if let ArmState::Holding { constraint, .. } = state.arm {
                if !state.arm_state_allowed(&state.arm) {
                    grab::release(&mut physics_res.world, constraint);
                    state.arm = ArmState::Idle;
                }
            }
            // Knocked down, the hands stop reaching.
            if !in_control {
                state.arm = ArmState::Idle;
            }
            state.arm = match state.arm {
                ArmState::Idle => {
                    if target.grab_just_pressed && !swimming && in_control {
                        grab::begin_reach(
                            &physics_res.world,
                            character_pos,
                            facing,
                            config.collider_half_height,
                            character_body,
                            &grab_config,
                        )
                    } else {
                        ArmState::Idle
                    }
                }

                ArmState::Reaching {
                    mut elapsed,
                    target: probe_target,
                } => {
                    elapsed += dt;
                    if elapsed >= grab_config.reach_duration {
                        if let Some((body, hit_point)) = probe_target {
                            if target.grab_held {
                                grab::finalize_grab(
                                    &mut physics_res.world,
                                    character_body,
                                    body,
                                    hit_point,
                                    &grab_config,
                                )
                                .unwrap_or(ArmState::Idle)
                            } else {
                                ArmState::Idle
                            }
                        } else {
                            ArmState::Idle
                        }
                    } else {
                        ArmState::Reaching {
                            elapsed,
                            target: probe_target,
                        }
                    }
                }

                ArmState::Holding {
                    target_body,
                    constraint,
                    ..
                } => {
                    if !grab::is_body_alive(&physics_res.world, target_body) {
                        grab::release(&mut physics_res.world, constraint);
                        ArmState::Idle
                    } else if target.grab_just_released || !target.grab_held {
                        grab::release(&mut physics_res.world, constraint);
                        ArmState::Idle
                    } else if target.throw {
                        grab::throw(
                            &mut physics_res.world,
                            target_body,
                            constraint,
                            facing,
                            &grab_config.throw,
                        );
                        ArmState::Idle
                    } else {
                        let new_height = grab::update_lift(
                            &mut physics_res.world,
                            character_body,
                            target_body,
                            constraint,
                            dt,
                            &grab_config,
                        );
                        ArmState::Holding {
                            target_body,
                            constraint,
                            current_hold_height: new_height,
                        }
                    }
                }
            };

            // Resolve throw intent: if throw wasn't consumed by a grab-throw
            // (arm was Holding), pass it through as a grenade throw.
            if target.throw && !was_holding && in_control {
                target.throw_grenade = true;
            }

            // --- Debug visualization ---
            if grab_config.debug_draw {
                draw_grab_debug(
                    &mut debug_overlays,
                    &state.arm,
                    character_pos,
                    facing,
                    config.collider_half_height,
                    &grab_config,
                    &physics_res.world,
                );
            }
        }
    }
}

/// The twelve edges of a box whose corners are indexed by
/// [`GrabProbe::corners`](crate::character::grab::GrabProbe::corners).
const REACH_VOLUME_EDGES: [(usize, usize); 12] = [
    (0, 1),
    (2, 3),
    (4, 5),
    (6, 7),
    (0, 2),
    (1, 3),
    (4, 6),
    (5, 7),
    (0, 4),
    (1, 5),
    (2, 6),
    (3, 7),
];

fn draw_grab_debug(
    overlays: &mut DebugOverlays,
    arm: &ArmState,
    character_pos: Point3<f32>,
    facing: Vector3<f32>,
    ground_depth: f32,
    config: &GrabConfig,
    physics: &crate::physics::PhysicsWorld,
) {
    let hold_point = grab::desired_hold_point(character_pos, facing, config);

    // Reach volume (cyan box the probe gathers candidates from)
    if let Some(frame) = ReachFrame::new(character_pos, facing, ground_depth) {
        let corners = config.probe.corners(&frame);
        for (a, b) in REACH_VOLUME_EDGES {
            overlays.add_line_with_radius(corners[a], corners[b], 0.01, Colour::rgb(0.0, 0.8, 0.8));
        }
    }

    // Hold point (where the object is pulled toward)
    overlays.add_sphere(hold_point, 0.05, Colour::YELLOW);

    match arm {
        ArmState::Idle => {}
        ArmState::Reaching { target, .. } => {
            if let Some((body_handle, hit_point)) = target {
                // Hit point on body surface (orange)
                overlays.add_sphere(*hit_point, 0.05, Colour::rgb(1.0, 0.5, 0.0));
                if let Some(body) = physics.body(*body_handle) {
                    // Targeted body CoM
                    overlays.add_sphere(body.position(), 0.04, Colour::rgb(1.0, 0.3, 0.0));
                }
            }
        }
        ArmState::Holding {
            target_body,
            constraint,
            ..
        } => {
            if let Some(c) = physics.constraint(*constraint) {
                if let crate::physics::ConstraintKind::FollowPoint {
                    body_a,
                    local_anchor_a,
                    local_anchor_b,
                    ..
                } = &c.kind
                {
                    // Hold point on holder body (magenta)
                    if let Some(holder) = physics.body(*body_a) {
                        let r_a = holder.rotation() * local_anchor_a;
                        let hold = holder.position() + r_a;
                        overlays.add_sphere(hold, 0.06, Colour::rgb(1.0, 0.0, 1.0));

                        // Grab point on held body (green)
                        if let Some(body) = physics.body(*target_body) {
                            let r_b = body.rotation() * local_anchor_b;
                            let grab_point = body.position() + r_b;
                            overlays.add_sphere(grab_point, 0.05, Colour::GREEN);
                            // Line from hold point to grab point (constraint stretch)
                            overlays.add_line_with_radius(hold, grab_point, 0.01, Colour::GREEN);
                        }
                    }
                }
            }
        }
    }
}

/// The share of its stride a character keeps for the leaves it is wading
/// through (`foliage::thicket`): all of it clear of any. A clump it is
/// carrying is not one it wades through.
fn wading_stride(
    foliage: &ReadStorage<Foliage>,
    world: &PhysicsWorld,
    body: RigidBodyHandle,
    held: Option<RigidBodyHandle>,
) -> f32 {
    let Some(rigid) = world.body(body) else {
        return 1.0;
    };
    let reach = world.reach(body);
    let waded = foliage
        .join()
        .filter(|clump| held.is_none() || clump.body() != held);
    let depth = leaf_depth(waded, world, rigid.position(), reach);
    LeafDrag::default().stride(depth)
}

/// Resolve effective ground speed from gait intent. Crouch wins over sprint.
pub fn resolve_ground_speed(target: &CharacterIntent, config: &LocomotionConfig) -> f32 {
    let mul = if target.crouch {
        config.crouch_speed_mul
    } else if target.sprint {
        config.sprint_speed_mul
    } else {
        1.0
    };
    config.walk_speed * mul
}

/// Turn a `MovementRule` into a linear drive target: steer the planar axes
/// from where the body actually is toward the rule's target at `accel`
/// (infinite = snap), and optionally cancel any rise.
///
/// The vertical axis is not this system's to command. The target carries the
/// measured value forward unchanged, so the drive asks for no vertical
/// authority at all and gravity keeps the axis to itself — only a jump verb
/// says otherwise.
/// Command the movement rule's target, as a velocity **relative to whatever is
/// holding the character up**.
///
/// The rule's target goes down untouched. It is not blended with the measured
/// velocity and it is not rate-limited here, because both jobs moved into the
/// engine: the tangential row at each supporting contact drives relative
/// velocity toward this target under the contact's own `μ·N`, so the ramp from
/// standstill to walk speed is the traction budget rather than a number this
/// system counts out. Reading the measurement to steer a target back toward
/// itself was the read-modify-write R5 exists to remove, and with the target
/// now support-relative it would also be the wrong quantity: an idle passenger
/// on a running deck asks for zero and is carried.
///
/// The rate travels with it for the one case the contacts cannot answer: with
/// nothing underneath, the same target is chased out of the actuator's
/// allowance instead, at this rate and no faster.
///
/// A rule that clamps the rise does so only when `left_still_ground`. The
/// clamp is for a crest of still ground, which would otherwise launch a
/// walker on the climb rate it carried over the top. Ground that was moving
/// gave the character its motion honestly: a trampoline bed's throw, a
/// lift's climb. A light bed has often turned back by the time its jumper
/// leaves it, so whether it was moving says more than which way.
fn apply_movement_rule(drive: &mut DriveIntent, rule: MovementRule, left_still_ground: bool) {
    drive.linear_target = rule.target;
    drive.steer_accel = rule.steer_accel;
    drive.slack = rule.slack;
    drive.limp = rule.limp;
    if rule.clamp_up && left_still_ground {
        drive.clamp_rise();
    }
}

/// The velocity an entry sets outright: a back-jump's launch off the wall,
/// and the velocity of an edge's body at its grip on catching or leaving it.
/// Off the ground, the edge's body takes the equal and opposite impulse at
/// the grip: a platform's deck is tugged by a catch and kicked away by a
/// back-jump, as it is by a jump from its top. A body on its feet (a mantle
/// begun walking) stops on its feet, not its hands.
fn set_velocity_for_entry(
    world: &mut PhysicsWorld,
    body: RigidBodyHandle,
    effects: &EntryEffects,
    grounded: bool,
) {
    let Some((before, angular, mass)) = world
        .body(body)
        .map(|b| (b.linear_velocity(), b.angular_velocity(), b.mass()))
    else {
        return;
    };
    let edge = effects.match_edge.or(effects.push_against);
    let edge_velocity = |world: &PhysicsWorld, sensed: &SensedEdge| {
        sensed
            .edge
            .body
            .and_then(|edge| world.body(edge))
            .map_or(Vector3::zeros(), |edge| edge.velocity_at(sensed.at.grip()))
    };
    let after = match (effects.launch, effects.match_edge) {
        (Some(launch), _) => launch,
        (None, Some(sensed)) => edge_velocity(world, &sensed),
        (None, None) => return,
    };
    world.set_body_velocity(body, after, angular);
    let pushed = edge
        .filter(|_| !grounded)
        .and_then(|s| s.edge.body.map(|b| (b, s)));
    if let Some((edge_body, sensed)) = pushed {
        let reaction = -(after - before) * mass;
        world.apply_impulse_at_point(edge_body, reaction, sensed.at.grip());
    }
}

/// The legs giving way under a body knocked down: one still standing pitches
/// forward at `rate`, rad/s. One already leaning falls on its own.
fn buckle(world: &mut PhysicsWorld, body: RigidBodyHandle, rate: f32) {
    /// The lean, as the cosine of its angle, past which a body is no longer
    /// standing.
    const STANDING: f32 = 0.87;
    let Some((rotation, linear, angular)) = world
        .body(body)
        .map(|b| (b.rotation(), b.linear_velocity(), b.angular_velocity()))
    else {
        return;
    };
    let up = rotation * Vector3::y();
    if up.y < STANDING {
        return;
    }
    let front = keep_attitude::heading(&rotation, 0.0);
    world.set_body_velocity(body, linear, angular + up.cross(&front) * rate);
}

/// How far a body at `rotation` leans off upright, in radians, whichever
/// way it faces.
fn tilt_of(rotation: &UnitQuaternion<f32>) -> f32 {
    (rotation * Vector3::y()).y.clamp(-1.0, 1.0).acos()
}

/// How slow, in m/s, the ground a character leaves must be moving to count
/// as still: above a resting body's settling, below anything that moves.
const STILL_GROUND: f32 = 0.05;

/// The part of `velocity` that lies across `up` — the plane a gait is walked
/// in. Zero `up` (a world with no gravity) leaves the velocity untouched,
/// which is the same answer every other planar term gives there.
fn across(velocity: Vector3<f32>, up: &Vector3<f32>) -> Vector3<f32> {
    velocity - up * velocity.dot(up)
}

/// Wrap an angle to the range [-π, π].
#[inline]
fn wrap_angle(angle: f32) -> f32 {
    let pi = std::f32::consts::PI;
    let mut a = angle % (2.0 * pi);
    if a > pi {
        a -= 2.0 * pi;
    } else if a < -pi {
        a += 2.0 * pi;
    }
    a
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::character::ledge::{Edge, WorldEdge};
    use crate::character::locomotion::{Jump, Ledge, LedgePhase, TakeoffPhase};
    use crate::character::Grounding;
    use crate::components::Orientation;
    use crate::physics::ColliderDesc;
    use crate::physics::RigidBodyDesc;
    use nalgebra::Unit;
    use specs::{Builder, Entity, RunNow, World, WorldExt};
    use traversal_planner::section::Footing;

    /// The gait rule the FSM hands to the driver while walking east.
    /// The lean is the body's, not the way it faces.
    #[test]
    fn tilt_is_the_bodys_lean_whatever_its_heading() {
        for yaw in [0.0f32, 0.5, 1.0, 3.0] {
            let facing = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), yaw);
            assert!(tilt_of(&facing) < 1e-3, "upright at yaw {yaw}");
            let leaning = facing * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 1.2);
            assert!(
                (tilt_of(&leaning) - 1.2).abs() < 1e-3,
                "leaning at yaw {yaw}"
            );
        }
    }

    fn walk_east(steer_accel: f32) -> MovementRule {
        MovementRule {
            target: Vector3::new(5.0, 0.0, 0.0),
            steer_accel: Some(steer_accel),
            clamp_up: false,
            slack: false,
            limp: false,
        }
    }

    /// The gait's target goes down as commanded. Under the traction drive the
    /// ramp toward it is the contact's own budget, so there is nothing for this
    /// system to steer from and no measurement it needs to read.
    #[test]
    fn the_gaits_target_is_commanded_as_it_stands() {
        let mut drive = DriveIntent::default();
        apply_movement_rule(&mut drive, walk_east(8.0), true);
        assert_eq!(drive.linear_target, Vector3::new(5.0, 0.0, 0.0));
    }

    /// The rate rides along with the target for the airborne case, and a
    /// committed arc asks for none.
    #[test]
    fn the_steering_rate_crosses_with_the_target() {
        let mut drive = DriveIntent::default();
        apply_movement_rule(&mut drive, walk_east(8.0), true);
        assert_eq!(drive.steer_accel, Some(8.0));

        apply_movement_rule(
            &mut drive,
            MovementRule {
                steer_accel: None,
                ..walk_east(8.0)
            },
            true,
        );
        assert_eq!(drive.steer_accel, None);
    }

    /// The target is support-relative, so a zero is "hold station on whatever
    /// I am standing on" rather than "come to rest in the world". That is the
    /// whole of R4, and it is why an idle passenger rides a moving deck.
    #[test]
    fn a_released_stick_asks_to_hold_station_on_the_support() {
        let mut drive = DriveIntent::default();
        apply_movement_rule(
            &mut drive,
            MovementRule {
                target: Vector3::zeros(),
                ..walk_east(8.0)
            },
            true,
        );
        assert_eq!(drive.linear_target, Vector3::zeros());
    }

    #[test]
    fn a_walk_off_asks_for_the_rise_to_be_cancelled() {
        let mut drive = DriveIntent::default();
        apply_movement_rule(
            &mut drive,
            MovementRule {
                clamp_up: true,
                ..walk_east(8.0)
            },
            true,
        );
        // The verb is a command, not an edit: the projection is what cancels
        // the rise, and the planar target is untouched by it.
        assert_eq!(drive.linear_target.x, 5.0);
        assert!(drive.vertical_projection.clamp_positive);
    }

    /// Leaving a trampoline bed or a lift keeps what it gave.
    #[test]
    fn a_walk_off_from_moving_ground_keeps_its_rise() {
        let mut drive = DriveIntent::default();
        apply_movement_rule(
            &mut drive,
            MovementRule {
                clamp_up: true,
                ..walk_east(8.0)
            },
            false,
        );
        assert!(!drive.vertical_projection.clamp_positive);
    }

    /// A world holding one grounded character, with everything
    /// `CharacterControlSystem` reads present.
    fn character_world(actuated: bool) -> (World, Entity) {
        let mut world = World::new();
        world.register::<CharacterIntent>();
        world.register::<CharacterState>();
        world.register::<LocomotionConfig>();
        world.register::<Grounding>();
        world.register::<Immersion>();
        world.register::<Foliage>();
        world.register::<Dragged>();
        world.register::<AttitudeControl>();
        world.register::<Harm>();
        world.register::<Throws>();
        world.register::<Position>();
        world.register::<RigidBodyComponent>();
        world.register::<Rotation>();
        world.register::<DriveIntent>();
        world.register::<Actuator>();
        world.register::<BodyMotion>();
        world.register::<Orientation>();
        world.insert(Time::new());
        world.insert(GrabConfig::default());
        world.insert(DebugOverlays::default());

        let mut physics = PhysicsResource::default();
        let body = physics.world.create_body(RigidBodyDesc::dynamic());
        world.insert(physics);

        let mut builder = world
            .create_entity()
            .with(CharacterIntent::default())
            .with(CharacterState::default())
            .with(LocomotionConfig::player())
            .with(Grounding::on(Vector3::y()))
            .with(Position(Vector3::zeros()))
            .with(RigidBodyComponent(body))
            .with(Rotation(0.0))
            .with(DriveIntent::default())
            .with(BodyMotion::default());
        if actuated {
            builder = builder.with(Actuator::character());
        }
        let entity = builder.build();
        (world, entity)
    }

    fn press_jump(world: &World, entity: Entity) {
        world
            .write_storage::<CharacterIntent>()
            .get_mut(entity)
            .unwrap()
            .jump = true;
    }

    fn intent_of(world: &World, entity: Entity) -> DriveIntent {
        world
            .read_storage::<DriveIntent>()
            .get(entity)
            .expect("the character keeps its drive intent")
            .clone()
    }

    #[test]
    fn a_jump_travels_as_a_verb_and_not_as_a_velocity() {
        let (world, entity) = character_world(true);
        world
            .write_storage::<BodyMotion>()
            .get_mut(entity)
            .unwrap()
            .linear = Vector3::new(0.0, -0.5, 0.0);
        press_jump(&world, entity);

        CharacterControlSystem.run_now(&world);

        let drive = intent_of(&world, entity);
        let config = LocomotionConfig::player();
        assert_eq!(drive.jump_speed, Some(config.jump_speed));
        // The continuous channel never learns about the jump. It no longer
        // carries the measured fall either: the target is the gait's planar
        // ask, stated relative to the support, and the vertical axis belongs
        // to gravity and to the verb.
        assert_eq!(drive.linear_target.y, 0.0);
    }

    fn set_grounding(world: &World, entity: Entity, grounding: Grounding) {
        let _ = world
            .write_storage::<Grounding>()
            .insert(entity, grounding)
            .expect("the character keeps its grounding");
    }

    /// Dragged by what is east of them, somebody who does nothing slides
    /// after it, somebody who pushes digs in, and both turn to face it.
    #[test]
    fn a_dragged_character_faces_what_has_it_and_slides_unless_it_pushes() {
        let (world, entity) = character_world(true);
        let dragged = Dragged {
            by: Point3::new(0.3, 0.2, 0.0),
            since_tug: 1.0,
        };
        let _ = world.write_storage::<Dragged>().insert(entity, dragged);
        CharacterControlSystem.run_now(&world);
        let drive = intent_of(&world, entity);
        assert!(drive.slack);
        assert!(drive.angular_target.y > 0.0, "{:?}", drive.angular_target);

        world
            .write_storage::<CharacterIntent>()
            .get_mut(entity)
            .unwrap()
            .direction = -Vector3::x();
        CharacterControlSystem.run_now(&world);
        let drive = intent_of(&world, entity);
        assert!(!drive.slack);
        assert!(drive.linear_target.x < 0.0, "{:?}", drive.linear_target);
        assert!(drive.angular_target.y > 0.0, "it turned its back to it");
    }

    /// The passenger case, end to end: no input, standing on a deck running
    /// east. The target is already read in the deck's frame at the contact
    /// that holds him up, so "ride it" is stated by asking for nothing.
    /// Handing him the deck's velocity here as well would command him to walk
    /// off along the platform under his own steam, which is what a second
    /// helping of the same number looks like on screen.
    #[test]
    fn an_idle_passenger_asks_for_nothing_and_rides_the_deck() {
        let (world, entity) = character_world(true);
        let deck = Vector3::new(3.0, 0.0, 0.0);
        set_grounding(&world, entity, Grounding::on(Vector3::y()).carried_by(deck));

        CharacterControlSystem.run_now(&world);

        assert_eq!(intent_of(&world, entity).linear_target, Vector3::zeros());
    }

    /// And walking on it is walking *on it*: the same stick input asks for the
    /// same speed wherever it is walked, because the contact reads it against
    /// the floor either way.
    #[test]
    fn a_walk_on_a_moving_deck_asks_for_the_same_walk() {
        let (world, entity) = character_world(true);
        let deck = Vector3::new(3.0, 0.0, 0.0);
        set_grounding(&world, entity, Grounding::on(Vector3::y()).carried_by(deck));
        world
            .write_storage::<CharacterIntent>()
            .get_mut(entity)
            .unwrap()
            .direction = Vector3::new(0.0, 0.0, 1.0);

        CharacterControlSystem.run_now(&world);

        let walk = LocomotionConfig::player().walk_speed;
        let target = intent_of(&world, entity).linear_target;
        assert!((target - Vector3::new(0.0, 0.0, walk)).magnitude() < 1e-4);
    }

    /// Between footfalls the contacts go, the forgiveness window keeps the
    /// character grounded, and the drive falls back to chasing the target in
    /// the world. That chase is the one place the deck has to be named: aimed
    /// at a world standstill instead, a rider loses a little ground every step
    /// until he is off the back of the platform.
    #[test]
    fn a_rider_between_footfalls_is_still_carried() {
        let (world, entity) = character_world(true);
        let deck = Vector3::new(3.0, 0.0, 0.0);
        set_grounding(&world, entity, Grounding::on(Vector3::y()).carried_by(deck));
        CharacterControlSystem.run_now(&world);

        set_grounding(&world, entity, Grounding::airborne());
        CharacterControlSystem.run_now(&world);

        assert_eq!(intent_of(&world, entity).linear_target, deck);
    }

    /// Nothing carries an airborne character. A deck's velocity reaching a
    /// jump would be free momentum granted every frame of the flight.
    #[test]
    fn a_character_with_nothing_under_it_is_carried_by_nothing() {
        let (world, entity) = character_world(true);
        set_forgiveness_window(&world, entity, 0.0);
        set_grounding(
            &world,
            entity,
            Grounding::airborne().carried_by(Vector3::new(3.0, 0.0, 0.0)),
        );

        CharacterControlSystem.run_now(&world);

        assert_eq!(intent_of(&world, entity).linear_target, Vector3::zeros());
    }

    fn set_forgiveness_window(world: &World, entity: Entity, window: f32) {
        world
            .write_storage::<LocomotionConfig>()
            .get_mut(entity)
            .unwrap()
            .ground_forgiveness_window = window;
    }

    fn locomotion_of(world: &World, entity: Entity) -> LocomotionState {
        world
            .read_storage::<CharacterState>()
            .get(entity)
            .unwrap()
            .locomotion
    }

    #[test]
    fn a_frame_without_contact_does_not_leave_the_ground() {
        // What the forgiveness window is for: a walking capsule loses its
        // contacts between footfalls, and the state machine must not read
        // that as walking off a ledge.
        let (world, entity) = character_world(true);
        CharacterControlSystem.run_now(&world);
        set_grounding(&world, entity, Grounding::airborne());

        CharacterControlSystem.run_now(&world);

        assert_eq!(locomotion_of(&world, entity), LocomotionState::default());
    }

    #[test]
    fn without_a_window_the_same_frame_is_a_walk_off() {
        // The same input with the window closed, so the test above is
        // measuring the window rather than something else.
        let (world, entity) = character_world(true);
        set_forgiveness_window(&world, entity, 0.0);
        CharacterControlSystem.run_now(&world);
        set_grounding(&world, entity, Grounding::airborne());

        CharacterControlSystem.run_now(&world);

        assert_eq!(locomotion_of(&world, entity).tag(), "grace");
    }

    #[test]
    fn a_jump_spends_no_forgiveness_on_the_way_up() {
        // Leaving on purpose is not a loss of support: the window must not
        // hold a jump in its launch, or report ground once it is in flight.
        let (world, entity) = character_world(true);
        press_jump(&world, entity);
        CharacterControlSystem.run_now(&world);
        assert!(matches!(
            locomotion_of(&world, entity),
            LocomotionState::Jump(Jump {
                phase: TakeoffPhase::Launch { .. },
                ..
            })
        ));

        set_grounding(&world, entity, Grounding::airborne());
        CharacterControlSystem.run_now(&world);

        assert!(matches!(
            locomotion_of(&world, entity),
            LocomotionState::Jump(Jump {
                phase: TakeoffPhase::Flight,
                ..
            })
        ));
    }

    #[test]
    fn an_unactuated_body_is_not_driven() {
        // What `DeathSystem` relies on: take the actuator away and the FSM
        // stops writing commands, without the entity losing anything else.
        let (world, entity) = character_world(false);
        press_jump(&world, entity);

        CharacterControlSystem.run_now(&world);

        let drive = intent_of(&world, entity);
        assert_eq!(drive.jump_speed, None);
        assert_eq!(drive.linear_target, Vector3::zeros());
    }

    /// A hanger on a loose box's edge pressing jump leaves with the back-jump's
    /// launch, and the box takes the equal and opposite push at the grip, as
    /// it would from a jump off its top.
    #[test]
    fn a_back_jump_pushes_the_edge_it_leaves_away() {
        let (world, entity) = character_world(true);
        set_grounding(&world, entity, Grounding::default());
        let player = world
            .read_storage::<RigidBodyComponent>()
            .get(entity)
            .unwrap()
            .0;
        let (sensed, crate_body) = {
            let mut physics = world.write_resource::<PhysicsResource>();
            physics
                .world
                .attach_collider(player, ColliderDesc::capsule(0.5, 0.25));
            let crate_body = physics
                .world
                .create_body(RigidBodyDesc::dynamic().position(Point3::new(1.0, 0.0, 0.0)));
            physics.world.attach_collider(
                crate_body,
                ColliderDesc::box_shape(Vector3::new(0.5, 0.5, 0.5)),
            );
            let at = WorldEdge {
                hands: [Point3::new(0.54, 0.5, -0.15), Point3::new(0.54, 0.5, 0.15)],
                outward: Unit::new_normalize(-Vector3::x()),
                face_depth: 0.04,
                stand: None,
            };
            let edge = Edge::from_world(&physics.world, Some(crate_body), &at, Footing::Fixed)
                .expect("the crate is there");
            let sensed = SensedEdge {
                edge,
                at,
                room: [true; 2],
            };
            (sensed, crate_body)
        };
        world
            .write_storage::<CharacterState>()
            .get_mut(entity)
            .unwrap()
            .locomotion = LocomotionState::Ledge(Ledge {
            edge: sensed.edge,
            phase: LedgePhase::Hang {
                lean: None,
                stick: None,
                shimmy: Vector3::zeros(),
            },
        });
        {
            let mut intents = world.write_storage::<CharacterIntent>();
            let intent = intents.get_mut(entity).unwrap();
            intent.edge = Some(sensed);
            intent.jump = true;
        }

        CharacterControlSystem.run_now(&world);

        assert!(matches!(
            locomotion_of(&world, entity),
            LocomotionState::Jump(Jump {
                kind: JumpKind::BackJump,
                ..
            })
        ));
        let physics = world.read_resource::<PhysicsResource>();
        let (hanger, crate_box) = (
            physics.world.body(player).unwrap(),
            physics.world.body(crate_body).unwrap(),
        );
        assert!(
            hanger.linear_velocity().x < -1.0,
            "left the wall at {}",
            hanger.linear_velocity()
        );
        assert!(
            crate_box.linear_velocity().x > 0.0,
            "the crate pushed back at {}",
            crate_box.linear_velocity()
        );
        let momentum = hanger.linear_velocity() * hanger.mass()
            + crate_box.linear_velocity() * crate_box.mass();
        assert!(
            momentum.norm() < 1.0e-3,
            "momentum made from nothing: {momentum}"
        );
    }
}
