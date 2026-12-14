use nalgebra::Vector3;

use super::effects::EntryEffects;
use super::fall::Fall;
use super::input::{LocomotionInput, Requests};
use super::jump::Jump;
use super::on_foot::OnFoot;
use super::rule::MovementRule;
use super::state::LocomotionState;
use crate::character::ledge::{Edge, LedgeConfig, SensedEdge};

/// Hands on an edge: caught from a jump, a fall or the water, or a mantle
/// from the ground. Leaves by dropping (a Fall), jumping backwards (a Jump),
/// pulling up (OnFoot on the top), or losing the edge (a Fall).
/// `docs/LEDGE_GRABS.md`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ledge {
    /// The edge held, in its body's frame.
    pub edge: Edge,
    pub phase: LedgePhase,
}

/// Where in a ledge the body is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LedgePhase {
    /// The hands landing on the edge: the stick is ignored for `settle`.
    Grab { elapsed: f32 },
    /// Hanging, shimmying with the stick along the edge. `lean` is a drop or
    /// a pull-up being held towards commitment; `stick`, how the stick read
    /// when it was pushed, kept while it is held that way; `shimmy`, the
    /// velocity the hands carry the body along the edge at this frame, in
    /// m/s, zero hanging still.
    Hang {
        lean: Option<Lean>,
        stick: Option<HeldStick>,
        shimmy: Vector3<f32>,
    },
    /// Climbing onto the top, `duration` seconds in all.
    PullUp { elapsed: f32, duration: f32 },
}

/// A drop or a pull-up the stick is holding towards.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lean {
    pub towards: LeanTowards,
    /// Seconds held so far.
    pub held: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeanTowards {
    Drop,
    PullUp,
}

/// The stick, read against an edge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StickOnEdge {
    Neutral,
    /// Into the face.
    Towards,
    /// Out from the face.
    Away,
    /// Along the edge.
    Along,
}

impl StickOnEdge {
    /// How `move_dir` reads against a face whose outward normal is
    /// `outward`.
    pub fn of(move_dir: Vector3<f32>, outward: Vector3<f32>, config: &LedgeConfig) -> Self {
        let push = Vector3::new(move_dir.x, 0.0, move_dir.z);
        if push.norm() < config.stick_dead_zone {
            return Self::Neutral;
        }
        let out = push.normalize().dot(&outward);
        let cone = config.lean_cone_degrees.to_radians().cos();
        if out >= cone {
            Self::Away
        } else if out <= -cone {
            Self::Towards
        } else {
            Self::Along
        }
    }
}

/// The stick as it read against the edge when it was pushed, kept while it
/// is held the same way: along a lip curving under the hands the face turns
/// while the stick does not, and a shimmy read afresh each frame became a
/// drop where the face had turned far enough.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeldStick {
    pub reading: StickOnEdge,
    /// Level and unit length: the way the stick was pushed.
    pub push: Vector3<f32>,
}

impl HeldStick {
    /// The stick held as `move_dir` this frame, after `previous`: kept while
    /// it points within [`STICK_TURN_DEGREES`] of where it was pushed, read
    /// afresh against `outward` when it turns further, gone in the dead zone.
    pub fn read(
        previous: Option<Self>,
        move_dir: Vector3<f32>,
        outward: Vector3<f32>,
        config: &LedgeConfig,
    ) -> Option<Self> {
        let push = Vector3::new(move_dir.x, 0.0, move_dir.z);
        if push.norm() < config.stick_dead_zone {
            return None;
        }
        let push = push.normalize();
        let turn = STICK_TURN_DEGREES.to_radians().cos();
        match previous {
            Some(held) if held.push.dot(&push) >= turn => Some(held),
            _ => Some(Self {
                reading: StickOnEdge::of(move_dir, outward, config),
                push,
            }),
        }
    }

    /// What the stick asks of the edge: neutral when not held.
    fn reading(held: Option<Self>) -> StickOnEdge {
        held.map_or(StickOnEdge::Neutral, |held| held.reading)
    }
}

/// How far the stick may turn from where it was pushed and still mean what
/// it meant then, in degrees.
const STICK_TURN_DEGREES: f32 = 45.0;

impl Ledge {
    /// The ledge `from` takes, if its hands are free and the hands found an
    /// edge: climbed straight away if it is under the shoulders, climbable,
    /// and the stick pushes into it (a mantle); otherwise, in the air or the
    /// water, grabbed if it is at the chest or above. On foot only the
    /// mantle.
    pub fn caught(from: &LocomotionState, input: &LocomotionInput) -> Option<Self> {
        let (facts, requests) = (&input.facts, &input.requests);
        let config = &input.config.ledge;
        let sensed = requests.edge.filter(|_| from.hands_free())?;
        let lip = sensed.at.grip().y - facts.position.y;
        let into = StickOnEdge::of(requests.move_dir, sensed.at.outward.into_inner(), config)
            == StickOnEdge::Towards;
        let mantle = into && lip <= config.shoulder && sensed.edge.climbable();
        let grab = lip >= config.catch_low && !matches!(from, LocomotionState::OnFoot(_));
        let phase = match (mantle, grab) {
            (true, _) => LedgePhase::PullUp {
                elapsed: 0.0,
                duration: config.mantle_time,
            },
            (false, true) => LedgePhase::Grab { elapsed: 0.0 },
            (false, false) => return None,
        };
        Some(Self {
            edge: sensed.edge,
            phase,
        })
    }

    /// The edge lost: a Fall. A pull-up runs its course to OnFoot. Otherwise
    /// ground come up to the feet (a platform lowering its hanger) stands
    /// them up, if it is no steeper than a top they would stand on after a
    /// pull-up (a steep flank under a lip is not ground to stand on), once the body stands near enough upright for what it touches
    /// to be under its feet (`LedgeConfig::stand_tilt_degrees`), jump is a back-jump and crouch a drop, at once; after the
    /// settle the stick held away drops and held in pulls up.
    pub fn tick(self, input: &LocomotionInput) -> LocomotionState {
        let (requests, dt) = (&input.requests, input.dt);
        let config = &input.config.ledge;
        let Some(sensed) = requests
            .edge
            .filter(|sensed| sensed.edge.body == self.edge.body)
        else {
            return LocomotionState::Fall(Fall);
        };
        let stick = match self.phase {
            LedgePhase::Hang { stick, .. } => HeldStick::read(
                stick,
                requests.move_dir,
                sensed.at.outward.into_inner(),
                config,
            ),
            _ => None,
        };
        let shimmy = match self.phase {
            LedgePhase::Hang { .. } => shimmy_speed(stick, requests.move_dir, &sensed, config),
            _ => 0.0,
        };
        let edge = match self.phase {
            LedgePhase::PullUp { .. } => self.edge,
            LedgePhase::Grab { .. } | LedgePhase::Hang { .. } => {
                self.edge.held_along(&sensed.edge, shimmy * dt)
            }
        };
        let shimmy = sensed.at.along() * shimmy;
        let held = |phase| LocomotionState::Ledge(Self { edge, phase });
        let let_go = || {
            let feet_down = input.facts.tilt <= config.stand_tilt_degrees.to_radians();
            if input.facts.on_ground_within(config.stand_slope_degrees) && feet_down {
                Some(LocomotionState::OnFoot(OnFoot::default()))
            } else if requests.jump {
                Some(LocomotionState::Jump(Jump::back_jump(
                    requests, &sensed, config,
                )))
            } else if requests.drop {
                Some(LocomotionState::Fall(Fall))
            } else {
                None
            }
        };
        match self.phase {
            LedgePhase::PullUp { elapsed, duration } if elapsed + dt >= duration => {
                LocomotionState::OnFoot(OnFoot::default())
            }
            LedgePhase::PullUp { elapsed, duration } => held(LedgePhase::PullUp {
                elapsed: elapsed + dt,
                duration,
            }),
            LedgePhase::Grab { elapsed } => let_go().unwrap_or_else(|| {
                held(if elapsed + dt < config.settle {
                    LedgePhase::Grab {
                        elapsed: elapsed + dt,
                    }
                } else {
                    LedgePhase::Hang {
                        lean: None,
                        stick: None,
                        shimmy: Vector3::zeros(),
                    }
                })
            }),
            LedgePhase::Hang { lean, .. } => {
                let_go().unwrap_or_else(|| match leaned(lean, stick, dt) {
                    Some(Lean {
                        towards: LeanTowards::Drop,
                        held: t,
                    }) if t >= config.commit_hold => LocomotionState::Fall(Fall),
                    Some(Lean {
                        towards: LeanTowards::PullUp,
                        held: t,
                    }) if t >= config.commit_hold && sensed.edge.climbable() => {
                        held(LedgePhase::PullUp {
                            elapsed: 0.0,
                            duration: config.pull_up_time,
                        })
                    }
                    lean => held(LedgePhase::Hang {
                        lean: lean.map(|lean| Lean {
                            held: lean.held.min(config.commit_hold),
                            ..lean
                        }),
                        stick,
                        shimmy,
                    }),
                })
            }
        }
    }

    /// Entering: the body takes the edge's velocity, so the grip starts with
    /// nothing to stop, and a jump pressed on the way up is spent.
    pub fn entry(requests: &Requests) -> EntryEffects {
        EntryEffects {
            match_edge: requests.edge,
            consume_jump: true,
            cancel_forgiveness: true,
            ..EntryEffects::default()
        }
    }

    /// No authority anywhere: the grip moves the body.
    pub fn movement_rule(&self) -> MovementRule {
        MovementRule::slack()
    }

    /// The water does not take a body hanging from an edge.
    pub fn water_takes(&self) -> bool {
        false
    }
}

/// The lean the stick holds this frame: kept and grown while it holds the
/// same way, started afresh when it turns, gone when it lets go or shimmies.
fn leaned(lean: Option<Lean>, stick: Option<HeldStick>, dt: f32) -> Option<Lean> {
    let towards = match HeldStick::reading(stick) {
        StickOnEdge::Away => LeanTowards::Drop,
        StickOnEdge::Towards => LeanTowards::PullUp,
        StickOnEdge::Neutral | StickOnEdge::Along => return None,
    };
    let held = match lean {
        Some(lean) if lean.towards == towards => lean.held + dt,
        _ => dt,
    };
    Some(Lean { towards, held })
}

/// How fast the hands shimmy towards `sensed.at.hands[1]`, in m/s (negative
/// towards the other hand): with the stick held along the edge, where the
/// edge carries on that way.
fn shimmy_speed(
    stick: Option<HeldStick>,
    move_dir: Vector3<f32>,
    sensed: &SensedEdge,
    config: &LedgeConfig,
) -> f32 {
    if HeldStick::reading(stick) != StickOnEdge::Along {
        return 0.0;
    }
    let way = move_dir.dot(&sensed.at.along());
    let room = if way > 0.0 {
        sensed.room[1]
    } else {
        sensed.room[0]
    };
    if room {
        way.signum() * config.shimmy_speed
    } else {
        0.0
    }
}
