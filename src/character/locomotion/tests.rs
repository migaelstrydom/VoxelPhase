use std::f32::consts::FRAC_PI_2;

use nalgebra::{Point3, Vector3};

use super::*;
use crate::character::{AttitudeHold, Immersion, LocomotionConfig, WaterAtBody};

const DT: f32 = 1.0 / 60.0;

/// One frame's facts and requests.
#[derive(Clone, Copy)]
struct Frame {
    facts: Facts,
    requests: Requests,
}

/// Standing on dry ground at the origin, asking nothing.
fn ground() -> Frame {
    Frame {
        facts: Facts {
            grounded: true,
            ground_normal: Some(Vector3::y()),
            immersion: Immersion::dry(),
            position: Point3::new(0.0, 0.5, 0.0),
            velocity: Vector3::zeros(),
            tilt: 0.0,
            face_up: false,
            since_contact: 0.0,
            knocked: None,
        },
        requests: Requests::default(),
    }
}

/// The same, with nothing under it.
fn air() -> Frame {
    let mut frame = ground();
    frame.facts.grounded = false;
    frame.facts.ground_normal = None;
    frame
}

/// Sea level at 0, floor `depth` under it.
fn sea(depth: f32) -> Immersion {
    Immersion::in_water(WaterAtBody {
        level: 0.0,
        surface: 0.0,
        floor: -depth,
        current: Vector3::zeros(),
    })
}

/// A landing a metre ahead along +x, `in_seconds` from now.
fn landing_ahead(in_seconds: f32) -> PlannedLanding {
    PlannedLanding {
        at: Point3::new(1.0, 0.0, 0.0),
        in_seconds,
        reach: 0.6,
    }
}

const HOP: PlannedTakeoff = PlannedTakeoff {
    planar: Vector3::new(4.0, 0.0, 0.0),
    climb: Some(1.5),
    landing: None,
};

impl Frame {
    fn jump(mut self) -> Self {
        self.requests.jump = true;
        self
    }
    fn long_jump(mut self) -> Self {
        self.requests.move_dir = Vector3::x();
        self.requests.long_jump_armed = true;
        self.jump()
    }
    fn takeoff(mut self, takeoff: PlannedTakeoff) -> Self {
        self.requests.takeoff = Some(takeoff);
        self
    }
    fn moving(mut self, velocity: Vector3<f32>) -> Self {
        self.facts.velocity = velocity;
        self
    }
    fn knocked(mut self, seconds: f32) -> Self {
        self.facts.knocked = Some(seconds);
        self
    }
    fn tilted(mut self, tilt: f32) -> Self {
        self.facts.tilt = tilt;
        self
    }
    /// In the sea `depth` deep, the body's centre at `y`.
    fn in_sea(mut self, depth: f32, y: f32) -> Self {
        self.facts.immersion = sea(depth);
        self.facts.position.y = y;
        self
    }
}

fn advance(from: LocomotionState, frame: Frame) -> (LocomotionState, EntryEffects) {
    let config = LocomotionConfig::player();
    from.advance(&LocomotionInput {
        dt: DT,
        facts: frame.facts,
        requests: frame.requests,
        config: &config,
    })
}

fn on_foot() -> LocomotionState {
    LocomotionState::OnFoot(OnFoot::default())
}
fn grace(left: f32) -> LocomotionState {
    LocomotionState::OnFoot(OnFoot { grace: Some(left) })
}
fn hop(phase: TakeoffPhase, landing: PlannedLanding) -> LocomotionState {
    LocomotionState::Hop(Hop {
        phase,
        landing: Some(landing),
        rise_held: None,
        flown: 0.0,
    })
}
fn long_jump_speed() -> f32 {
    let config = LocomotionConfig::player();
    config.walk_speed * config.long_jump_speed_mul
}
fn jump(kind: JumpKind, phase: TakeoffPhase) -> LocomotionState {
    let steering = match kind {
        JumpKind::Jump | JumpKind::OutOfWater | JumpKind::BackJump => AirSteering::Responsive,
        JumpKind::LongJump | JumpKind::Leap => AirSteering::Locked {
            velocity: Vector3::x() * long_jump_speed(),
            remaining: 2.0,
        },
    };
    LocomotionState::Jump(Jump {
        kind,
        phase,
        steering,
    })
}
fn launch() -> TakeoffPhase {
    TakeoffPhase::launch(0.2)
}
const FLIGHT: TakeoffPhase = TakeoffPhase::Flight;

/// Every transition the design's table names, and the ways each state
/// stays put. A body flying toward a landing a metre ahead at 4 m/s comes
/// down a quarter second on.
#[test]
fn the_transitions_are_the_designs() {
    let toward = Vector3::new(4.0, -1.0, 0.0);
    let on_course = hop(FLIGHT, landing_ahead(0.25));
    let rows: Vec<(&str, LocomotionState, Frame, &str)> = vec![
        ("standing", on_foot(), ground(), "on_foot"),
        ("contact lost", on_foot(), air(), "grace"),
        ("contact back in grace", grace(0.05), ground(), "on_foot"),
        ("grace counting down", grace(0.05), air(), "grace"),
        ("grace run out", grace(0.5 * DT), air(), "fall"),
        ("jump pressed", on_foot(), ground().jump(), "jump"),
        ("jump pressed in grace", grace(0.05), air().jump(), "jump"),
        ("long jump in grace", grace(0.05), air().long_jump(), "jump"),
        ("plan's takeoff", on_foot(), ground().takeoff(HOP), "hop"),
        (
            "plan's takeoff in grace",
            grace(0.05),
            air().takeoff(HOP),
            "hop",
        ),
        (
            "a jump wins",
            on_foot(),
            ground().jump().takeoff(HOP),
            "jump",
        ),
        (
            "hop launching",
            hop(launch(), landing_ahead(0.3)),
            ground(),
            "hop",
        ),
        (
            "hop late in launch",
            hop(launch(), landing_ahead(-1.0)),
            ground(),
            "hop",
        ),
        (
            "hop off the ground",
            hop(launch(), landing_ahead(0.3)),
            air(),
            "hop",
        ),
        ("hop on course", on_course, air().moving(toward), "hop"),
        ("hop down", on_course, ground().moving(toward), "on_foot"),
        (
            "hop past its landing",
            hop(FLIGHT, landing_ahead(-0.1)),
            air(),
            "fall",
        ),
        (
            "hop steered away",
            on_course,
            air().moving(Vector3::new(0.0, -1.0, 4.0)),
            "fall",
        ),
        (
            "hop jump pressed",
            on_course,
            air().moving(toward).jump(),
            "jump",
        ),
        (
            "hop jump pressed late",
            hop_flown(0.2),
            air().moving(toward).jump(),
            "hop",
        ),
        (
            "jump launching",
            jump(JumpKind::Jump, launch()),
            ground(),
            "jump",
        ),
        (
            "jump in flight",
            jump(JumpKind::Jump, FLIGHT),
            air(),
            "jump",
        ),
        (
            "jump down",
            jump(JumpKind::Jump, FLIGHT),
            ground(),
            "on_foot",
        ),
        (
            "long jump down",
            jump(JumpKind::LongJump, FLIGHT),
            ground(),
            "on_foot",
        ),
        ("falling", LocomotionState::Fall(Fall), air(), "fall"),
        (
            "fall down",
            LocomotionState::Fall(Fall),
            ground(),
            "on_foot",
        ),
        ("wading in", on_foot(), ground().in_sea(3.0, -0.2), "swim"),
        ("on a pier", on_foot(), ground().in_sea(3.0, 2.5), "on_foot"),
        (
            "falling in",
            LocomotionState::Fall(Fall),
            air().in_sea(3.0, -0.2),
            "swim",
        ),
        (
            "hop into the sea",
            on_course,
            air().in_sea(3.0, -0.2),
            "swim",
        ),
        (
            "jump falling in",
            jump(JumpKind::Jump, FLIGHT),
            air().in_sea(3.0, -0.2).moving(-Vector3::y()),
            "swim",
        ),
        (
            "jump rising out",
            jump(JumpKind::Jump, FLIGHT),
            air().in_sea(3.0, -0.2).moving(Vector3::y()),
            "jump",
        ),
        (
            "swimming",
            LocomotionState::Swim(Swim),
            air().in_sea(3.0, -0.2),
            "swim",
        ),
        (
            "swim jump",
            LocomotionState::Swim(Swim),
            air().in_sea(3.0, -0.2).jump(),
            "jump",
        ),
        (
            "jump from under",
            LocomotionState::Swim(Swim),
            air().in_sea(3.0, -1.0).jump(),
            "swim",
        ),
        (
            "swim at a wall",
            LocomotionState::Swim(Swim),
            ground().in_sea(3.0, -0.2),
            "swim",
        ),
        (
            "feet down wading",
            LocomotionState::Swim(Swim),
            ground().in_sea(0.4, 0.1),
            "on_foot",
        ),
        (
            "afloat in the shallows",
            LocomotionState::Swim(Swim),
            air().in_sea(0.4, 0.1),
            "swim",
        ),
        (
            "swum out over a drop",
            LocomotionState::Swim(Swim),
            air(),
            "fall",
        ),
        (
            "swum ashore",
            LocomotionState::Swim(Swim),
            ground(),
            "on_foot",
        ),
        (
            "risen clear",
            LocomotionState::Swim(Swim),
            air().in_sea(3.0, 0.6),
            "fall",
        ),
    ];
    for (name, from, frame, to) in rows {
        let (next, _) = advance(from, frame);
        assert_eq!(next.tag(), to, "{name}: from {from:?} to {next:?}");
    }
}

/// A jump pressed on the ground launches; in grace it is already flying.
#[test]
fn a_jump_in_grace_is_already_in_flight() {
    let (launched, _) = advance(on_foot(), ground().jump());
    assert!(matches!(
        launched,
        LocomotionState::Jump(Jump {
            phase: TakeoffPhase::Launch { .. },
            ..
        })
    ));
    let (flying, _) = advance(grace(0.05), air().long_jump());
    assert_eq!(flying, jump(JumpKind::LongJump, FLIGHT));
}

/// A jump's impulse and air speed, its press spent and the ground's
/// forgiveness with it; a tap already released is cut up front.
#[test]
fn a_jump_leaves_with_its_impulse() {
    let config = LocomotionConfig::player();
    let (_, effects) = advance(
        on_foot(),
        ground().jump().moving(Vector3::new(7.0, 0.0, 0.0)),
    );
    assert_eq!(
        effects,
        EntryEffects {
            vertical_speed: Some(config.jump_speed),
            air_speed: Some(7.0),
            consume_jump: true,
            cancel_forgiveness: true,
            cut_rise: true,
            arm_crouch_lockout: false,
            ..EntryEffects::default()
        }
    );
    let mut held = ground().jump();
    held.requests.jump_held = true;
    let (_, effects) = advance(on_foot(), held);
    assert!(!effects.cut_rise);
    assert_eq!(effects.air_speed, Some(config.walk_speed));
}

/// A long jump is committed: its lock, its low climb, no cut.
#[test]
fn a_long_jump_is_committed() {
    let config = LocomotionConfig::player();
    let (state, effects) = advance(on_foot(), ground().long_jump());
    let speed = config.walk_speed * config.long_jump_speed_mul;
    assert_eq!(
        state,
        LocomotionState::Jump(Jump {
            kind: JumpKind::LongJump,
            phase: TakeoffPhase::launch(config.launch_window),
            steering: AirSteering::Locked {
                velocity: Vector3::new(speed, 0.0, 0.0),
                remaining: config.long_jump_air_lock_duration,
            },
        })
    );
    assert_eq!(
        effects.vertical_speed,
        Some(config.jump_speed * config.long_jump_vertical_mul)
    );
    assert_eq!(effects.air_speed, Some(speed));
    assert!(!effects.cut_rise && !state.allows_jump_cutoff());
}

/// A leap leaves the ground at the velocity it was aimed at, over a jump
/// pressed the same frame, and holds its way over the ground until it is
/// down.
#[test]
fn a_leap_goes_the_way_it_was_aimed() {
    let config = LocomotionConfig::player();
    let aimed = Vector3::new(5.0, 3.0, -2.0);
    let mut frame = ground().jump();
    frame.requests.leap = Some(aimed);
    let (state, effects) = advance(on_foot(), frame);
    assert_eq!(
        state,
        LocomotionState::Jump(Jump::leap(
            aimed,
            TakeoffPhase::launch(config.launch_window),
            &config
        ))
    );
    assert_eq!(effects.launch, Some(aimed));
    assert_eq!(effects.vertical_speed, None);
    assert!(!state.allows_jump_cutoff());
    let (down, _) = advance(jump(JumpKind::Leap, FLIGHT), ground());
    assert_eq!(down, on_foot());
}

/// A jump out of the water is in flight at once, at the swim jump's speed
/// with the walk's air speed; a tap already released is cut up front, as on
/// the ground.
#[test]
fn a_jump_out_of_the_water_leaves_with_its_impulse() {
    let config = LocomotionConfig::player();
    let (state, effects) = advance(
        LocomotionState::Swim(Swim),
        air()
            .in_sea(3.0, -0.2)
            .jump()
            .moving(Vector3::new(2.0, 0.0, 0.0)),
    );
    assert_eq!(state, LocomotionState::Jump(Jump::out_of_water()));
    assert_eq!(
        effects,
        EntryEffects {
            vertical_speed: Some(config.swim.jump_speed),
            air_speed: Some(config.walk_speed),
            consume_jump: true,
            cancel_forgiveness: true,
            cut_rise: true,
            arm_crouch_lockout: false,
            ..EntryEffects::default()
        }
    );
    assert!(state.allows_jump_cutoff());
    let mut held = air().in_sea(3.0, -0.2).jump();
    held.requests.jump_held = true;
    let (_, effects) = advance(LocomotionState::Swim(Swim), held);
    assert!(!effects.cut_rise);
}

/// A hop leaves with the plan's climb and planar speed; a roll-off with the
/// climb the body has. Either cancels forgiveness, and spends no jump.
#[test]
fn a_planned_takeoff_leaves_as_planned() {
    let (state, effects) = advance(on_foot(), ground().takeoff(HOP));
    assert!(matches!(
        state,
        LocomotionState::Hop(Hop {
            phase: TakeoffPhase::Launch { .. },
            ..
        })
    ));
    assert_eq!(
        effects,
        EntryEffects {
            vertical_speed: Some(1.5),
            air_speed: Some(4.0),
            cancel_forgiveness: true,
            ..EntryEffects::default()
        }
    );
    let roll_off = PlannedTakeoff { climb: None, ..HOP };
    let (_, effects) = advance(on_foot(), ground().takeoff(roll_off));
    assert_eq!(effects.vertical_speed, None);
    assert_eq!(effects.air_speed, Some(4.0));
}

/// The Hop takes its landing from the takeoff, moves it on the plan's
/// request, and ages it on a quiet frame.
#[test]
fn a_hop_keeps_its_landing_until_the_plan_moves_it() {
    let takeoff = PlannedTakeoff {
        landing: Some(landing_ahead(0.3)),
        ..HOP
    };
    let (state, _) = advance(on_foot(), ground().takeoff(takeoff));
    let landing = |state: LocomotionState| match state {
        LocomotionState::Hop(hop) => hop.landing.expect("a landing"),
        other => panic!("{other:?}"),
    };
    assert_eq!(landing(state), landing_ahead(0.3));

    let flying = air().moving(Vector3::new(4.0, -1.0, 0.0));
    let (quiet, _) = advance(state, flying);
    assert!((landing(quiet).in_seconds - (0.3 - DT)).abs() < 1.0e-6);

    let mut moved = flying;
    moved.requests.landing = Some(landing_ahead(0.2));
    let (moved, _) = advance(quiet, moved);
    assert_eq!(landing(moved), landing_ahead(0.2));
}

/// Landing from a long jump arms the crouch lockout; from a jump it does
/// not. A missed Hop keeps the air speed it took off with; a walk-off
/// latches its own.
#[test]
fn entering_depends_on_the_state_left_only_where_it_must() {
    let (_, effects) = advance(jump(JumpKind::LongJump, FLIGHT), ground());
    assert!(effects.arm_crouch_lockout);
    let (_, effects) = advance(jump(JumpKind::Jump, FLIGHT), ground());
    assert!(!effects.arm_crouch_lockout);

    let (_, effects) = advance(hop(FLIGHT, landing_ahead(-1.0)), air());
    assert_eq!(effects.air_speed, None);
    let (_, effects) = advance(grace(0.5 * DT), air().moving(Vector3::new(7.0, 0.0, 0.0)));
    assert_eq!(effects.air_speed, Some(7.0));
}

/// A state moved on is not entered: grace counting down does nothing.
#[test]
fn a_state_moved_on_has_no_entry_effects() {
    let (state, effects) = advance(on_foot(), air());
    assert_eq!(state.tag(), "grace");
    assert_eq!(effects, EntryEffects::default());
    let (_, effects) = advance(jump(JumpKind::Jump, launch()), air());
    assert_eq!(effects, EntryEffects::default());
}

/// A long jump that never reports leaving the ground must not be held in
/// its launch, where it snaps a committed velocity and handles no input:
/// the window runs out, and the next tick lands it.
#[test]
fn a_launch_cannot_be_held_by_grounding_that_never_goes_false() {
    let (mut state, _) = advance(on_foot(), ground().long_jump());
    let mut landed = false;
    for _ in 0..120 {
        state = advance(state, ground()).0;
        landed |= state == on_foot();
    }
    assert!(landed, "{state:?}");
}

/// The steering lock is a duration: time in the launch counts against it.
#[test]
fn the_committed_steering_lock_decays_during_launch() {
    let config = LocomotionConfig::player();
    let (state, _) = advance(on_foot(), ground().long_jump());
    match advance(state, ground()).0 {
        LocomotionState::Jump(Jump {
            phase: TakeoffPhase::Launch { .. },
            steering: AirSteering::Locked { remaining, .. },
            ..
        }) => assert!(remaining < config.long_jump_air_lock_duration),
        other => panic!("expected a still-locked launch, got {other:?}"),
    }
}

const SPEEDS: RuleSpeeds = RuleSpeeds {
    ground: 5.0,
    air: 6.0,
    air_accel: 8.0,
    swim: 2.0,
    swim_accel: 14.0,
};

/// While locked, the rule asks for no steering authority and keeps the
/// committed velocity.
#[test]
fn a_locked_jump_ignores_the_movement_input() {
    let rule = jump(JumpKind::LongJump, launch()).movement_rule(-Vector3::x(), &SPEEDS);
    assert_eq!(rule.steer_accel, None);
    assert!(rule.target.x > 0.0, "target follows takeoff, not input");
}

/// On foot and in a takeoff's launch, the ground speed; in the air, the air
/// cap; grace cancels the rise; a swimmer strokes at the swim rate.
#[test]
fn each_state_moves_by_its_own_rule() {
    let x = Vector3::x();
    let rule = |state: LocomotionState| state.movement_rule(x, &SPEEDS);
    assert_eq!(rule(on_foot()).target.x, 5.0);
    assert!(!rule(on_foot()).clamp_up);
    assert!(rule(grace(0.05)).clamp_up);
    assert_eq!(rule(grace(0.05)).target.x, 5.0);
    assert_eq!(rule(hop(launch(), landing_ahead(0.3))).target.x, 5.0);
    assert_eq!(rule(hop(FLIGHT, landing_ahead(0.3))).target.x, 6.0);
    assert_eq!(rule(jump(JumpKind::Jump, launch())).target.x, 5.0);
    assert_eq!(rule(jump(JumpKind::Jump, FLIGHT)).target.x, 6.0);
    assert_eq!(rule(LocomotionState::Fall(Fall)).target.x, 6.0);
    let swim = rule(LocomotionState::Swim(Swim));
    assert_eq!((swim.target.x, swim.steer_accel), (2.0, Some(14.0)));
}

/// A roll-off keeps the climb it had for its held time off the ground, and
/// then has its rise cancelled; a hop's rise is its own.
#[test]
fn a_roll_off_keeps_its_rise_only_so_long() {
    let config = LocomotionConfig::player();
    let roll_off = PlannedTakeoff { climb: None, ..HOP };
    let (mut state, _) = advance(on_foot(), ground().takeoff(roll_off));
    let rising = air().moving(Vector3::new(4.0, 1.0, 0.0));
    let mut frames = 0;
    while !state.movement_rule(Vector3::x(), &SPEEDS).clamp_up {
        state = advance(state, rising).0;
        frames += 1;
        assert!(frames < 60, "never cancelled: {state:?}");
    }
    let held = (frames - 1) as f32 * DT;
    assert!(
        (held - config.roll_off_rise_held).abs() <= DT,
        "held {held} s"
    );

    // Asked for off the brow already, it has spent that much of its rise.
    let mut late = ground().takeoff(roll_off);
    late.facts.since_contact = config.roll_off_rise_held;
    let (late, _) = advance(on_foot(), late);
    let late = advance(advance(late, rising).0, rising).0;
    assert!(late.movement_rule(Vector3::x(), &SPEEDS).clamp_up);

    let (mut hop, _) = advance(on_foot(), ground().takeoff(HOP));
    for _ in 0..30 {
        hop = advance(hop, rising).0;
        assert!(!hop.movement_rule(Vector3::x(), &SPEEDS).clamp_up);
    }
}

/// Flying toward [`hop_flown`]'s landing.
const ON_COURSE: Vector3<f32> = Vector3::new(4.0, -1.0, 0.0);

/// A Hop `flown` seconds into its flight toward a landing a metre ahead, a
/// quarter second on.
fn hop_flown(flown: f32) -> LocomotionState {
    match hop(FLIGHT, landing_ahead(0.25)) {
        LocomotionState::Hop(hop) => LocomotionState::Hop(Hop { flown, ..hop }),
        _ => unreachable!(),
    }
}

/// Jump pressed as a planned hop launches: that jump, from the ground it
/// launches from, with a jump's impulse, and the press spent.
#[test]
fn a_jump_pressed_as_a_hop_launches_is_that_jump() {
    let (state, effects) = advance(hop(launch(), landing_ahead(0.3)), ground().jump());
    assert!(matches!(
        state,
        LocomotionState::Jump(Jump {
            kind: JumpKind::Jump,
            phase: TakeoffPhase::Launch { .. },
            ..
        })
    ));
    assert_eq!(
        effects.vertical_speed,
        Some(LocomotionConfig::player().jump_speed)
    );
    assert!(effects.consume_jump);
}

/// Just off the ground, the hop still turns into the jump pressed, in flight.
#[test]
fn a_jump_pressed_just_after_a_hop_leaves_is_that_jump() {
    let window = LocomotionConfig::player().hop_jump_window;
    let (state, effects) = advance(hop_flown(window - DT), air().moving(ON_COURSE).jump());
    assert!(matches!(
        state,
        LocomotionState::Jump(Jump {
            phase: TakeoffPhase::Flight,
            ..
        })
    ));
    assert!(effects.consume_jump);
}

/// Further into the hop's flight the press waits, buffered, for the landing.
#[test]
fn a_jump_pressed_late_in_a_hop_waits_for_the_landing() {
    let window = LocomotionConfig::player().hop_jump_window;
    let (state, effects) = advance(hop_flown(window + DT), air().moving(ON_COURSE).jump());
    assert!(matches!(state, LocomotionState::Hop(_)));
    assert!(!effects.consume_jump);
}

/// The Hop's clock runs only in flight.
#[test]
fn a_hop_counts_its_flight_from_leaving_the_ground() {
    let (launching, _) = advance(hop(launch(), landing_ahead(0.3)), ground());
    assert!(matches!(
        launching,
        LocomotionState::Hop(Hop { flown: 0.0, .. })
    ));
    let (flying, _) = advance(hop_flown(0.05), air().moving(ON_COURSE));
    let LocomotionState::Hop(hop) = flying else {
        panic!("still a hop");
    };
    assert!((hop.flown - (0.05 + DT)).abs() < 1e-6);
}

fn limp(remaining: f32) -> LocomotionState {
    LocomotionState::Down(Down {
        phase: DownPhase::Limp { remaining },
    })
}

fn gathered(remaining: f32, elapsed: f32) -> LocomotionState {
    LocomotionState::Down(Down {
        phase: DownPhase::Gathered {
            remaining,
            elapsed,
            face_up: false,
        },
    })
}

fn rising(elapsed: f32) -> LocomotionState {
    LocomotionState::Down(Down {
        phase: DownPhase::Rising {
            elapsed,
            face_up: false,
        },
    })
}

fn is_limp(state: LocomotionState) -> bool {
    matches!(
        state,
        LocomotionState::Down(Down {
            phase: DownPhase::Limp { .. }
        })
    )
}

fn is_gathered(state: LocomotionState) -> bool {
    matches!(
        state,
        LocomotionState::Down(Down {
            phase: DownPhase::Gathered { .. }
        })
    )
}

fn is_rising(state: LocomotionState) -> bool {
    matches!(
        state,
        LocomotionState::Down(Down {
            phase: DownPhase::Rising { .. }
        })
    )
}

/// A knockdown takes the body from whatever it was doing, a jump pressed
/// with it and an edge or deep water at hand notwithstanding, and a jump
/// pressed before it is not kept for getting up.
#[test]
fn a_knockdown_takes_every_state() {
    let from = [
        on_foot(),
        grace(0.05),
        jump(JumpKind::Jump, TakeoffPhase::Flight),
        LocomotionState::Fall(Fall),
        LocomotionState::Swim(Swim),
    ];
    for state in from {
        let (next, effects) = advance(state, air().in_sea(3.0, -0.2).jump().knocked(2.0));
        assert_eq!(next, limp(2.0), "from {}", state.tag());
        assert!(
            effects.consume_jump && effects.buckle,
            "from {}",
            state.tag()
        );
    }
}

/// Knocked again while down, a body stays down for whichever is longer;
/// knocked while getting up, it goes down again.
#[test]
fn a_second_knock_keeps_the_longer_time_down() {
    assert_eq!(advance(limp(1.5), ground().knocked(1.0)).0, limp(1.5));
    assert_eq!(advance(limp(0.5), ground().knocked(2.0)).0, limp(2.0));
    assert_eq!(
        advance(gathered(1.5, 0.3), ground().knocked(1.0)).0,
        limp(1.5)
    );
    assert_eq!(advance(rising(0.3), ground().knocked(2.0)).0, limp(2.0));
}

/// Down, a body does nothing of its own: its rule asks nothing of the
/// supports or the air, its hands catch nothing, a jump is not taken and
/// its attitude is let go.
#[test]
fn a_body_knocked_down_has_no_control() {
    let config = LocomotionConfig::player();
    let speeds = RuleSpeeds {
        ground: 5.0,
        air: 5.0,
        air_accel: 8.0,
        swim: 2.0,
        swim_accel: 4.0,
    };
    for state in [limp(1.0), gathered(1.0, 0.1), rising(0.1)] {
        assert!(!state.in_control());
        assert!(!state.hands_free());
        let rule = state.movement_rule(Vector3::x(), &speeds);
        assert!(rule.limp && rule.slack && rule.steer_accel.is_none());
        let lying = ground().tilted(1.2).jump();
        assert!(matches!(advance(state, lying).0, LocomotionState::Down(_)));
    }
    assert_eq!(limp(1.0).attitude_hold(&config), AttitudeHold::Released);
    for state in [gathered(1.0, 0.1), rising(0.1)] {
        assert!(matches!(
            state.attitude_hold(&config),
            AttitudeHold::Sprung { .. }
        ));
    }
    assert_eq!(on_foot().attitude_hold(&config), AttitudeHold::Rigid);
}

/// A body gathers itself once it lies down, still, on something, with its
/// time down nearly up (`gather_lead`) or past, as it lies: on its front or
/// its back. Not upright, nor in the air, nor while it slides, unless it has
/// slid on past its time by `settle_limit`; nor while it has longer left,
/// when it lies where it fell.
#[test]
fn a_body_gathers_itself_once_it_lies_still() {
    let config = LocomotionConfig::player().down;
    let lying = || ground().tilted(1.5);
    assert!(is_gathered(advance(limp(1.0), lying()).0));
    assert!(
        is_limp(advance(limp(config.gather_lead + 2.0 * DT), lying()).0),
        "dazed, it lies where it fell"
    );
    assert!(
        is_limp(advance(limp(1.0), ground()).0),
        "upright, it buckles over first"
    );
    let mut on_its_back = lying();
    on_its_back.facts.face_up = true;
    assert!(matches!(
        advance(limp(1.0), on_its_back).0,
        LocomotionState::Down(Down {
            phase: DownPhase::Gathered { face_up: true, .. }
        })
    ));
    assert!(is_limp(advance(limp(1.0), air()).0), "still in the air");
    let sliding = lying().moving(Vector3::new(2.0, 0.0, 0.0));
    assert!(is_limp(advance(limp(DT / 2.0), sliding).0), "still sliding");
    let overdue = -config.settle_limit;
    assert!(is_gathered(advance(limp(overdue), sliding).0));
}

/// Come to rest leaning on something rather than lying, a body gets up from
/// where it leans once its time is up, as it faces; never gathered, and
/// never left limp for good.
#[test]
fn a_body_at_rest_leaning_gets_up_once_its_time_is_up() {
    let mut leaning = ground().tilted(0.7);
    leaning.facts.face_up = true;
    assert!(is_limp(advance(limp(1.0), leaning).0), "its time is not up");
    assert_eq!(
        advance(limp(DT / 2.0), leaning).0,
        LocomotionState::Down(Down {
            phase: DownPhase::Rising {
                elapsed: 0.0,
                face_up: true,
            }
        })
    );
}

/// Gathered, a body gets up once its time is up and it has had
/// `gather_time` to turn onto its front or its back, sliding as it turns or
/// not; the ground gone from under it, it is limp again.
#[test]
fn a_gathered_body_gets_up_once_its_time_is_up_and_it_has_rolled_over() {
    let config = LocomotionConfig::player().down;
    let rolled = config.gather_time;
    let rolling = ground().moving(Vector3::new(1.5, 0.0, 0.0));
    assert!(
        is_gathered(advance(gathered(1.0, rolled), ground()).0),
        "its time is not up"
    );
    assert!(
        is_gathered(advance(gathered(DT / 2.0, 0.0), rolling).0),
        "not yet rolled over"
    );
    assert!(is_rising(advance(gathered(DT / 2.0, rolled), rolling).0));
    assert!(is_limp(advance(gathered(1.0, rolled), air()).0));
}

/// Gathered, the body is held lying along its heading at once, on its
/// front or its back as it came to rest; limp, standing, as nothing holds
/// it; getting up, it is pitched toward standing no faster than
/// `rise_rate`.
#[test]
fn a_body_lies_along_its_heading_until_it_gets_up() {
    let config = LocomotionConfig::player().down;
    let pitch = |phase| Down { phase }.pitch(0.3, &config, DT);
    assert_eq!(pitch(DownPhase::Limp { remaining: 1.0 }), 0.0);
    for (face_up, lying) in [(false, FRAC_PI_2), (true, -FRAC_PI_2)] {
        let phase = DownPhase::Gathered {
            remaining: 1.0,
            elapsed: 0.1,
            face_up,
        };
        assert_eq!(pitch(phase), lying);
    }
    let LocomotionState::Down(down) = rising(0.1) else {
        unreachable!()
    };
    let pitched = down.pitch(FRAC_PI_2, &config, DT);
    assert!((FRAC_PI_2 - pitched - config.rise_rate * DT).abs() < 1e-6);
    assert_eq!(down.pitch(0.01, &config, DT), 0.0);
}

/// Getting up ends on its feet once the body stands within `upright_tilt`,
/// or after `rise_limit` however it lies.
#[test]
fn getting_up_ends_on_its_feet() {
    let config = LocomotionConfig::player().down;
    let lying = ground().tilted(1.2);
    assert!(is_rising(advance(rising(0.2), lying).0));
    assert_eq!(advance(rising(0.2), ground()).0, on_foot());
    assert_eq!(advance(rising(config.rise_limit), lying).0, on_foot());
}

/// Deep water takes a body whose time down is up, and not one still limp:
/// that one floats as it lies.
#[test]
fn the_water_takes_a_knocked_body_once_its_time_is_up() {
    let deep = air().in_sea(3.0, -0.2);
    assert!(is_limp(advance(limp(1.0), deep).0));
    assert_eq!(advance(limp(0.0), deep).0, LocomotionState::Swim(Swim));
    assert_eq!(
        advance(gathered(0.0, 0.1), deep).0,
        LocomotionState::Swim(Swim)
    );
}
