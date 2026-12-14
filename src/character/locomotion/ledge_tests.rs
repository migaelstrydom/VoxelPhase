//! The Ledge state on scripted facts: what catches an edge, the settle, the
//! leans that commit and the presses that do not wait, and how a ledge ends.

use nalgebra::{Point3, Unit, Vector3};
use traversal_planner::section::Footing;

use super::*;
use crate::character::ledge::{Edge, SensedEdge, WorldEdge};
use crate::character::{Immersion, LocomotionConfig, WaterAtBody};

const DT: f32 = 1.0 / 60.0;
/// The body's centre: hanging, falling or standing, as each test says.
const CENTRE: Point3<f32> = Point3::new(0.0, 1.0, 0.0);
/// Into the wall, which faces -x.
const INTO: Vector3<f32> = Vector3::new(1.0, 0.0, 0.0);
const OUT: Vector3<f32> = Vector3::new(-1.0, 0.0, 0.0);
const ALONG: Vector3<f32> = Vector3::new(0.0, 0.0, 1.0);

/// A terrain lip `lip` metres above the body's centre, its face at x = 0.3,
/// with a top to stand on if `climbable`.
fn lip(lip: f32, climbable: bool) -> SensedEdge {
    let y = CENTRE.y + lip;
    let at = WorldEdge {
        hands: [Point3::new(0.34, y, -0.15), Point3::new(0.34, y, 0.15)],
        outward: Unit::new_normalize(OUT),
        face_depth: 0.04,
        stand: climbable.then(|| Point3::new(0.65, y + 0.5, 0.0)),
    };
    SensedEdge {
        edge: Edge {
            body: None,
            hands: at.hands,
            outward: at.outward,
            face_depth: at.face_depth,
            stand: at.stand,
            footing: Footing::Fixed,
        },
        at,
        room: [true; 2],
    }
}

/// A hanging grip: the lip above the shoulders.
fn hang_lip() -> SensedEdge {
    lip(0.5, true)
}

#[derive(Clone, Copy)]
struct Frame {
    facts: Facts,
    requests: Requests,
}

fn frame(grounded: bool) -> Frame {
    Frame {
        facts: Facts {
            grounded,
            ground_normal: grounded.then(Vector3::y),
            immersion: Immersion::dry(),
            position: CENTRE,
            velocity: Vector3::zeros(),
            tilt: 0.0,
            face_up: false,
            since_contact: 0.0,
            knocked: None,
        },
        requests: Requests::default(),
    }
}

fn air() -> Frame {
    frame(false)
}

/// `frame` held up by ground sloping `degrees` from level.
fn on_ground(mut frame: Frame, degrees: f32) -> Frame {
    let slope = degrees.to_radians();
    frame.facts.grounded = true;
    frame.facts.ground_normal = Some(Vector3::new(0.0, slope.cos(), -slope.sin()));
    frame
}

impl Frame {
    fn edge(mut self, edge: SensedEdge) -> Self {
        self.requests.edge = Some(edge);
        self
    }
    fn stick(mut self, dir: Vector3<f32>) -> Self {
        self.requests.move_dir = dir;
        self
    }
    fn jump(mut self) -> Self {
        self.requests.jump = true;
        self
    }
    fn crouch(mut self) -> Self {
        self.requests.drop = true;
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

/// `from` ticked for `seconds` on the same frame.
fn hold(mut state: LocomotionState, frame: Frame, seconds: f32) -> LocomotionState {
    for _ in 0..(seconds / DT).round() as usize {
        state = advance(state, frame).0;
    }
    state
}

/// `from` ticked on the same frame until it leaves the ledge: the state it
/// leaves for, and after how long.
fn until_let_go(mut state: LocomotionState, frame: Frame) -> (LocomotionState, f32) {
    for tick in 1..=120 {
        state = advance(state, frame).0;
        if !matches!(state, LocomotionState::Ledge(_)) {
            return (state, tick as f32 * DT);
        }
    }
    (state, f32::INFINITY)
}

fn ledge(edge: SensedEdge, phase: LedgePhase) -> LocomotionState {
    LocomotionState::Ledge(Ledge {
        edge: edge.edge,
        phase,
    })
}

fn hanging() -> LocomotionState {
    ledge(
        hang_lip(),
        LedgePhase::Hang {
            lean: None,
            stick: None,
            shimmy: Vector3::zeros(),
        },
    )
}

fn phase(state: LocomotionState) -> Option<LedgePhase> {
    match state {
        LocomotionState::Ledge(ledge) => Some(ledge.phase),
        _ => None,
    }
}

fn config() -> crate::character::ledge::LedgeConfig {
    LocomotionConfig::player().ledge
}

#[test]
fn a_fall_catches_the_edge_at_its_hands_and_takes_its_velocity() {
    let (state, effects) = advance(LocomotionState::Fall(Fall), air().edge(hang_lip()));
    assert_eq!(phase(state), Some(LedgePhase::Grab { elapsed: 0.0 }));
    assert_eq!(effects.match_edge, Some(hang_lip()));
    assert!(
        effects.consume_jump,
        "a jump pressed on the way up is spent"
    );
}

#[test]
fn a_hop_and_a_jump_still_launching_keep_their_hands() {
    let hop = LocomotionState::Hop(Hop {
        phase: TakeoffPhase::Flight,
        landing: None,
        rise_held: None,
        flown: 0.0,
    });
    assert!(!matches!(
        advance(hop, air().edge(hang_lip())).0,
        LocomotionState::Ledge(_)
    ));
    let launching = LocomotionState::Jump(Jump {
        kind: JumpKind::Jump,
        phase: TakeoffPhase::launch(0.2),
        steering: AirSteering::Responsive,
    });
    assert!(!matches!(
        advance(launching, frame(true).edge(hang_lip())).0,
        LocomotionState::Ledge(_)
    ));
}

#[test]
fn the_water_gives_up_a_swimmer_to_an_edge_and_never_takes_a_hanger() {
    let deep = Immersion::in_water(WaterAtBody {
        level: 2.0,
        surface: 2.0,
        floor: -3.0,
        current: Vector3::zeros(),
    });
    let mut wet = air().edge(hang_lip());
    wet.facts.immersion = deep;
    let (caught, _) = advance(LocomotionState::Swim(Swim), wet);
    assert!(matches!(caught, LocomotionState::Ledge(_)), "{caught:?}");
    assert!(matches!(
        advance(hanging(), wet).0,
        LocomotionState::Ledge(_)
    ));
}

#[test]
fn on_foot_only_a_push_into_a_climbable_edge_at_the_chest_mantles() {
    let chest = lip(0.22, true);
    let mantle = advance(
        LocomotionState::OnFoot(OnFoot::default()),
        frame(true).edge(chest).stick(INTO),
    )
    .0;
    assert_eq!(
        phase(mantle),
        Some(LedgePhase::PullUp {
            elapsed: 0.0,
            duration: config().mantle_time
        })
    );
    let on_foot = LocomotionState::OnFoot(OnFoot::default());
    for (what, frame) in [
        ("stick neutral", frame(true).edge(chest)),
        ("stick along", frame(true).edge(chest).stick(ALONG)),
        (
            "above the shoulders",
            frame(true).edge(hang_lip()).stick(INTO),
        ),
        (
            "nowhere to stand",
            frame(true).edge(lip(0.22, false)).stick(INTO),
        ),
    ] {
        assert_eq!(advance(on_foot, frame).0, on_foot, "{what}");
    }
}

#[test]
fn a_fall_pushing_into_an_edge_at_the_chest_mantles_without_hanging() {
    let state = advance(
        LocomotionState::Fall(Fall),
        air().edge(lip(0.22, true)).stick(INTO),
    )
    .0;
    assert!(matches!(phase(state), Some(LedgePhase::PullUp { .. })));
}

#[test]
fn the_stick_is_ignored_until_the_grab_settles() {
    let grab = ledge(hang_lip(), LedgePhase::Grab { elapsed: 0.0 });
    let away = air().edge(hang_lip()).stick(OUT);
    let settling = hold(grab, away, config().settle - 2.0 * DT);
    assert!(matches!(phase(settling), Some(LedgePhase::Grab { .. })));
    let settled = hold(settling, air().edge(hang_lip()), 2.0 * DT);
    assert_eq!(
        phase(settled),
        Some(LedgePhase::Hang {
            lean: None,
            stick: None,
            shimmy: Vector3::zeros(),
        })
    );
}

#[test]
fn a_drop_held_away_commits_and_one_let_go_early_does_not() {
    let away = air().edge(hang_lip()).stick(OUT);
    let leaning = hold(hanging(), away, config().commit_hold - 2.0 * DT);
    assert!(
        matches!(
            phase(leaning),
            Some(LedgePhase::Hang {
                lean: Some(Lean {
                    towards: LeanTowards::Drop,
                    ..
                }),
                ..
            })
        ),
        "{leaning:?}"
    );
    let released = advance(leaning, air().edge(hang_lip())).0;
    assert_eq!(
        phase(released),
        Some(LedgePhase::Hang {
            lean: None,
            stick: None,
            shimmy: Vector3::zeros(),
        })
    );
    let (dropped, after) = until_let_go(hanging(), away);
    assert_eq!(dropped, LocomotionState::Fall(Fall));
    assert!(
        (after - config().commit_hold).abs() <= DT,
        "dropped after {after} s"
    );
}

#[test]
fn a_pull_up_held_in_commits_only_where_the_body_can_stand() {
    let into = air().edge(hang_lip()).stick(INTO);
    let climbing = hold(hanging(), into, config().commit_hold + DT);
    assert!(matches!(phase(climbing), Some(LedgePhase::PullUp { .. })));

    let narrow = lip(0.5, false);
    let straining = hold(
        ledge(
            narrow,
            LedgePhase::Hang {
                lean: None,
                stick: None,
                shimmy: Vector3::zeros(),
            },
        ),
        air().edge(narrow).stick(INTO),
        1.0,
    );
    assert!(
        matches!(
            phase(straining),
            Some(LedgePhase::Hang { lean: Some(_), .. })
        ),
        "{straining:?}"
    );
}

#[test]
fn a_shimmy_leans_nowhere() {
    let along = hold(hanging(), air().edge(hang_lip()).stick(ALONG), 1.0);
    assert!(
        matches!(phase(along), Some(LedgePhase::Hang { lean: None, .. })),
        "{along:?}"
    );
}

/// The hanging lip with its face turned `degrees` towards +z, as a lip
/// curving under the hands turns it.
fn turned_lip(degrees: f32) -> SensedEdge {
    let mut sensed = hang_lip();
    let angle = degrees.to_radians();
    let outward = Unit::new_normalize(Vector3::new(-angle.cos(), 0.0, angle.sin()));
    sensed.at.outward = outward;
    sensed.edge.outward = outward;
    sensed
}

/// A stick pushed along the lip keeps meaning a shimmy as the face turns
/// under it; pushed afresh the same way against the turned face, it is
/// half away from the face, and drops.
#[test]
fn a_shimmy_around_a_curving_lip_is_no_drop() {
    let shimmying = hold(hanging(), air().edge(hang_lip()).stick(ALONG), 0.5);
    let around = hold(shimmying, air().edge(turned_lip(50.0)).stick(ALONG), 1.0);
    assert!(
        matches!(phase(around), Some(LedgePhase::Hang { lean: None, .. })),
        "{around:?}"
    );
    let (pushed, _) = until_let_go(hanging(), air().edge(turned_lip(50.0)).stick(ALONG));
    assert_eq!(pushed, LocomotionState::Fall(Fall));
}

#[test]
fn crouch_drops_at_once_even_while_settling() {
    let grab = ledge(hang_lip(), LedgePhase::Grab { elapsed: 0.0 });
    assert_eq!(
        advance(grab, air().edge(hang_lip()).crouch()).0,
        LocomotionState::Fall(Fall)
    );
}

#[test]
fn a_back_jump_goes_straight_out_unless_the_stick_steers_it() {
    let push = config().back_jump_speed;
    for stick in [Vector3::zeros(), INTO] {
        let (state, effects) = advance(hanging(), air().edge(hang_lip()).stick(stick).jump());
        let LocomotionState::Jump(jump) = state else {
            panic!("{state:?}");
        };
        assert_eq!(jump.kind, JumpKind::BackJump);
        assert_eq!(
            jump.steering,
            AirSteering::Locked {
                velocity: OUT * push,
                remaining: config().back_jump_lock
            },
            "stick {stick}"
        );
        let player = LocomotionConfig::player();
        let tap = player.jump_speed * player.jump_cutoff_factor;
        assert_eq!(effects.launch, Some(OUT * push + Vector3::y() * tap));
        assert_eq!(effects.vertical_speed, None, "the launch is set whole");
        assert_eq!(
            effects.push_against,
            Some(hang_lip()),
            "it pushes off the edge"
        );
    }
    for stick in [OUT, ALONG] {
        let (state, _) = advance(hanging(), air().edge(hang_lip()).stick(stick).jump());
        assert!(
            matches!(
                state,
                LocomotionState::Jump(Jump {
                    steering: AirSteering::Responsive,
                    ..
                })
            ),
            "stick {stick}: {state:?}"
        );
    }
}

#[test]
fn an_edge_lost_or_found_on_another_body_is_a_fall() {
    assert_eq!(advance(hanging(), air()).0, LocomotionState::Fall(Fall));
    let mut world = crate::physics::PhysicsWorld::new(crate::physics::PhysicsConfig::default());
    let other = world.create_body(crate::physics::RigidBodyDesc::dynamic());
    let mut elsewhere = hang_lip();
    elsewhere.edge.body = Some(other);
    assert_eq!(
        advance(hanging(), air().edge(elsewhere)).0,
        LocomotionState::Fall(Fall)
    );
}

#[test]
fn a_pull_up_runs_its_course_onto_its_feet_at_the_edge_velocity() {
    let duration = config().pull_up_time;
    let climbing = ledge(
        hang_lip(),
        LedgePhase::PullUp {
            elapsed: 0.0,
            duration,
        },
    );
    let held = air().edge(hang_lip()).jump().crouch();
    let almost = hold(climbing, held, duration - 2.0 * DT);
    assert!(
        matches!(phase(almost), Some(LedgePhase::PullUp { .. })),
        "a pull-up is committed: {almost:?}"
    );
    let (done, effects) = advance(
        hold(almost, air().edge(hang_lip()), DT),
        air().edge(hang_lip()),
    );
    assert_eq!(done, LocomotionState::OnFoot(OnFoot::default()));
    assert_eq!(effects.match_edge, Some(hang_lip()));
}

#[test]
fn the_hands_are_free_on_foot_in_flight_and_in_the_water() {
    let jump = |phase| {
        LocomotionState::Jump(Jump {
            kind: JumpKind::Jump,
            phase,
            steering: AirSteering::Responsive,
        })
    };
    assert!(LocomotionState::OnFoot(OnFoot::default()).hands_free());
    assert!(LocomotionState::Fall(Fall).hands_free());
    assert!(LocomotionState::Swim(Swim).hands_free());
    assert!(jump(TakeoffPhase::Flight).hands_free());
    assert!(!jump(TakeoffPhase::launch(0.2)).hands_free());
    assert!(!hanging().hands_free());
}

#[test]
fn a_hanger_whose_feet_find_the_ground_stands() {
    let grounded = on_ground(air().edge(hang_lip()), 0.0);
    assert_eq!(
        advance(hanging(), grounded).0,
        LocomotionState::OnFoot(OnFoot::default())
    );
    let climbing = ledge(
        hang_lip(),
        LedgePhase::PullUp {
            elapsed: 0.0,
            duration: config().pull_up_time,
        },
    );
    assert!(
        matches!(
            phase(advance(climbing, grounded).0),
            Some(LedgePhase::PullUp { .. })
        ),
        "a pull-up meets the top with its feet and carries on"
    );
}

#[test]
fn a_hanger_whose_feet_find_a_face_too_steep_to_stand_on_hangs_on() {
    let flank = on_ground(air().edge(hang_lip()), 59.0);
    let caught = ledge(hang_lip(), LedgePhase::Grab { elapsed: 0.1 });
    assert!(
        matches!(advance(caught, flank).0, LocomotionState::Ledge(_)),
        "a steep flank under the feet is not ground to stand on"
    );
    assert!(matches!(
        advance(hanging(), flank).0,
        LocomotionState::Ledge(_)
    ));
    let floor = on_ground(air().edge(hang_lip()), config().stand_slope_degrees - 1.0);
    assert_eq!(
        advance(caught, floor).0,
        LocomotionState::OnFoot(OnFoot::default())
    );
}

#[test]
fn a_swimmer_still_standing_up_from_its_stroke_is_not_stood_up_by_its_side() {
    let mut leaning = on_ground(air().edge(hang_lip()), 0.0);
    leaning.facts.tilt = 75.0f32.to_radians();
    let caught = ledge(hang_lip(), LedgePhase::Grab { elapsed: 0.1 });
    assert!(
        matches!(advance(caught, leaning).0, LocomotionState::Ledge(_)),
        "a contact along its side is not ground under its feet"
    );
    leaning.facts.tilt = (config().stand_tilt_degrees - 1.0).to_radians();
    assert_eq!(
        advance(caught, leaning).0,
        LocomotionState::OnFoot(OnFoot::default())
    );
}
