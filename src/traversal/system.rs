use std::path::Path;

use nalgebra::{Point3, Vector3};
use specs::{Join, LendJoin, Read, ReadStorage, System, Write, WriteStorage};
use traversal_planner::plan::{Limb, Motion, Plan};
use traversal_planner::section::{SectionQuery, StripLayout, StripQuery};
use traversal_planner::{GaitParams, PathVec, PlannerSettings};
use winit::keyboard::KeyCode;

use crate::animation::{CharacterAnimator, FootSide, PlannedStep, PlannedSteps};
use crate::character::{CharacterIntent, CharacterState, Dragged, LocomotionConfig};
use crate::components::RigidBodyComponent;
use crate::debug::{DebugLog, DebugOverlays};
use crate::input::InputState;
use crate::platform::MovingPlatform;
use crate::rendering::Colour;
use crate::systems::{resolve_ground_speed, PhysicsResource};
use crate::terrain::TerrainWorld;
use crate::time::Time;

use super::carriers::{carriers, Riding, StandsOn};
use super::gait::player_gait;
use super::legs::{footfall_id, step_id, Legs};
use super::marker::PlansTraversal;
use super::plan_capture::{scene_of, write_capture};
use super::planning::{PlanFrame, PlanningInput, TraversalPlanning};
use super::role::PlanRole;
use super::tracking::{floor_grade, landing_reach, track, Pace};

/// Key that shows and hides the plan in the world.
const OVERLAY_KEY: KeyCode = KeyCode::F6;
/// Key that writes the current strip, body and plan to a scene file.
const CAPTURE_KEY: KeyCode = KeyCode::F7;
/// Key that turns the plan driving the body on and off.
const TRACK_KEY: KeyCode = KeyCode::F8;
/// Where captures are written, relative to the working directory.
const CAPTURE_DIR: &str = "scratch/captures";
/// Spacing along the path at which the body's planned path is drawn, in
/// metres.
const PATH_STEP: f32 = 0.1;
/// Radius footfalls are drawn at, in metres.
const FOOTFALL_RADIUS: f32 = 0.06;
const LEFT: Colour = Colour::new(0.19, 0.51, 0.81, 1.0);
const RIGHT: Colour = Colour::new(0.87, 0.42, 0.13, 1.0);
const PATH: Colour = Colour::new(0.1, 0.13, 0.16, 1.0);
const REFUSED: Colour = Colour::new(0.77, 0.19, 0.19, 1.0);
/// Opacity of what the plan has not committed to.
const TENTATIVE_ALPHA: f32 = 0.45;

/// The player's traversal planning, kept frame to frame. An ECS resource.
pub struct TraversalPlanState {
    planning: Option<TraversalPlanning>,
    /// This frame's plan, when the player is moving.
    pub last: Option<PlanFrame>,
    /// Whether the plan is drawn in the world.
    pub overlay: bool,
    /// Whether the plan drives the body: off, the plan is only drawn. On
    /// unless switched off ([`TRACK_KEY`]).
    pub tracking: bool,
    /// The foot this frame's plan already stands on that the legs have yet
    /// to land: they land it where the plan stands it, not on its next
    /// footfall.
    pub landing_late: Option<Limb>,
    /// Whether the player rides a carrier, which the plan stands aside for.
    pub riding: Riding,
    /// The planner's role last frame, from the character's locomotion state.
    pub role: PlanRole,
}

impl Default for TraversalPlanState {
    fn default() -> Self {
        Self {
            planning: None,
            last: None,
            overlay: false,
            tracking: true,
            landing_late: None,
            riding: Riding::default(),
            role: PlanRole::On,
        }
    }
}

impl TraversalPlanState {
    /// Drops the plan, the path it was laid along and the landing
    /// bookkeeping: the next plan starts afresh.
    pub fn forget(&mut self) {
        if let Some(planning) = self.planning.as_mut() {
            planning.forget();
        }
        self.last = None;
        self.landing_late = None;
    }

    /// Takes the planner from role `from` to `to`: the one place a change of
    /// role keeps or drops what it carried across frames.
    fn enter(&mut self, from: PlanRole, to: PlanRole) {
        match (from, to) {
            (PlanRole::On, PlanRole::Off) => self.forget(),
            (PlanRole::Off, PlanRole::On)
            | (PlanRole::On, PlanRole::On)
            | (PlanRole::Off, PlanRole::Off) => {}
        }
    }
}

/// Plans the way across the ground ahead of the character marked
/// [`PlansTraversal`] every frame and, on
/// [`OVERLAY_KEY`], draws it; on [`CAPTURE_KEY`], writes it to a scene file
/// the planner's tools load.
///
/// With tracking on, as it is unless [`TRACK_KEY`] switches it off, the plan drives the body: it runs between
/// the player's input and `CharacterControlSystem`, plans from the player's
/// intent, and rewrites that intent to follow the plan ([`track`]): at the
/// plan's speed, steered by the stick, and taking off where it hops. The
/// stick sets a refused plan's pace. A jump the player presses still jumps.
///
/// The character's locomotion state sets the planner's [`PlanRole`]: off, in
/// a jump, a fall or the water, it does nothing at all and the intent is the
/// stick's; and so while something drags them ([`Dragged`]). While the player
/// rides a carrier ([`Riding`]) there is no plan either: the planner's ground holds still, and the drive and the legs step
/// in the carrier's frame on their own.
pub struct TraversalPlanSystem;

impl<'a> System<'a> for TraversalPlanSystem {
    type SystemData = (
        ReadStorage<'a, PlansTraversal>,
        ReadStorage<'a, RigidBodyComponent>,
        ReadStorage<'a, MovingPlatform>,
        WriteStorage<'a, CharacterIntent>,
        ReadStorage<'a, CharacterState>,
        ReadStorage<'a, LocomotionConfig>,
        WriteStorage<'a, CharacterAnimator>,
        Read<'a, PhysicsResource>,
        Option<Read<'a, TerrainWorld>>,
        Read<'a, InputState>,
        Read<'a, Time>,
        Write<'a, TraversalPlanState>,
        Write<'a, DebugOverlays>,
        Write<'a, DebugLog>,
        ReadStorage<'a, Dragged>,
    );

    fn run(
        &mut self,
        (
            planned,
            bodies,
            platforms,
            mut intents,
            states,
            configs,
            mut animators,
            physics,
            terrain,
            input,
            time,
            mut state,
            mut overlays,
            mut log,
            dragged,
        ): Self::SystemData,
    ) {
        if input.is_key_just_pressed(OVERLAY_KEY) {
            state.overlay = !state.overlay;
        }
        if input.is_key_just_pressed(TRACK_KEY) {
            state.tracking = !state.tracking;
            log::info!(
                "traversal tracking {}",
                if state.tracking { "on" } else { "off" }
            );
        }
        let (overlay, tracking) = (state.overlay, state.tracking);
        let Some(terrain) = terrain else {
            return;
        };
        let Some((body, intent, character, config, animator, held)) = (
            &planned,
            &bodies,
            &mut intents,
            &states,
            &configs,
            &mut animators,
            (&dragged).maybe(),
        )
            .join()
            .next()
            .map(|(_, body, intent, character, config, animator, held)| {
                (body.0, intent, character, config, animator, held)
            })
        else {
            return;
        };
        let role = match held {
            Some(_) => PlanRole::Off,
            None => PlanRole::of(&character.locomotion),
        };
        let was = std::mem::replace(&mut state.role, role);
        state.enter(was, role);
        if role == PlanRole::Off {
            return;
        }
        let Some(rigid) = physics.world.body(body) else {
            return;
        };
        let carriers = carriers(&platforms, &bodies);
        if state
            .riding
            .update(StandsOn::of(&physics.world, body, &carriers))
        {
            state.forget();
            log.add("Traversal/Plan", "stands aside: riding a carrier");
            return;
        }

        let planning = state.planning.get_or_insert_with(|| {
            TraversalPlanning::new(
                player_gait(config, &animator.config),
                PlannerSettings::default(),
                StripLayout::default(),
            )
        });
        let spine = planning.params().body.spine();
        let up = rigid.rotation() * Vector3::y();
        let position = rigid.position() - up * (0.5 * spine);
        let velocity = rigid.linear_velocity();
        let push = Vector3::new(intent.direction.x, 0.0, intent.direction.z);
        let heading = push
            .try_normalize(1.0e-3)
            .or_else(|| Vector3::new(velocity.x, 0.0, velocity.z).try_normalize(0.1))
            .unwrap_or_else(Vector3::z);
        let target_speed = resolve_ground_speed(intent, config) * push.norm().min(1.0);
        let changes: Vec<(Point3<f32>, Point3<f32>)> = terrain
            .changed_regions()
            .iter()
            .map(|region| (region.min, region.max))
            .collect();
        let exclude = [body];
        let legs = Legs::of(animator.locomotion.placer(), time.delta_seconds());
        let frame = planning.update(&PlanningInput {
            world: &physics.world,
            scenery: &*terrain,
            exclude: &exclude,
            filter: physics.world.filter_of(body),
            carriers: &carriers,
            terrain_changes: &changes,
            position,
            velocity,
            heading,
            target_speed,
            dt: time.delta_seconds().max(1.0e-3),
            legs,
        });
        let landing_late = frame.as_ref().and_then(|frame| landing_late(frame, &legs));

        if let Some(frame) = &frame {
            let cost = frame.cost;
            log.add(
                "Traversal/Plan",
                format!(
                    "{} | strip {:.2} ms, {} casts{} | plan {:.2} ms",
                    if frame.outcome.is_ok() {
                        "crosses"
                    } else {
                        "refuses"
                    },
                    cost.section_seconds * 1.0e3,
                    cost.casts,
                    if cost.laid_afresh { ", path laid" } else { "" },
                    cost.plan_seconds * 1.0e3
                ),
            );
            if overlay {
                draw(frame, planning.params(), &mut overlays);
            }
            if tracking && frame.outcome.is_ok() {
                name_plant(frame, &legs, animator);
                animator
                    .locomotion
                    .follow(planned_steps(frame, landing_late));
            }
            if tracking && target_speed > 0.0 {
                // The drive keeps only `ground_speed` of what it is asked
                // for up or down a grade: ask for that much more.
                let body_dims = &planning.params().body;
                let grade = floor_grade(&frame.section.body_floor, frame.body.s);
                let gait_speed =
                    resolve_ground_speed(intent, config) * body_dims.ground_speed(1.0, grade);
                let tracked = track(
                    frame.plan(),
                    &frame.frame,
                    frame.body.climb,
                    time.delta_seconds().max(1.0e-3),
                    frame.outcome.is_err(),
                    landing_reach(planning.params()),
                );
                // The plan sets the pace; the stick steers, as the path is
                // relaid only after it turns some way.
                let share = match tracked.pace {
                    Pace::Asked => push.norm().min(1.0),
                    Pace::Planned(speed) => (speed / gait_speed).min(1.0),
                };
                intent.direction = heading * share;
                intent.takeoff = tracked.takeoff;
                intent.landing = tracked.landing;
            }
            if input.is_key_just_pressed(CAPTURE_KEY) {
                let scene = scene_of(frame, planning.params(), target_speed);
                let note = format!("Captured in game with {CAPTURE_KEY:?}.");
                match write_capture(&scene, Path::new(CAPTURE_DIR), &note) {
                    Ok(path) => log::info!("traversal capture written to {}", path.display()),
                    Err(error) => log::warn!("traversal capture failed: {error}"),
                }
            }
        }
        state.last = frame;
        state.landing_late = landing_late;
    }
}

/// The foot `frame`'s plan already stands on that the legs have yet to
/// land: the foot they land next swings onto the plan's stance footfall.
/// The plan lands a footfall on its clock, the legs on theirs.
fn landing_late(frame: &PlanFrame, legs: &Legs) -> Option<Limb> {
    let stance = frame.plan().stance_at(0.0)?;
    let aimed = legs.aim.map(|(id, _)| footfall_id(id));
    (aimed.is_some() && aimed == stance.footfall).then_some(stance.limb)
}

/// Name the legs' planted foot after the plan's stance footfall, where the
/// plan stands on it and the legs put it down where no plan had it: the
/// footshake's other half, so the next plan finds that foot by name.
fn name_plant(frame: &PlanFrame, legs: &Legs, animator: &mut CharacterAnimator) {
    let (Some(planted), Some(stance)) = (legs.planted, frame.plan().stance_at(0.0)) else {
        return;
    };
    if let (None, Some(id), true) = (
        planted.footfall,
        stance.footfall,
        planted.limb == stance.limb,
    ) {
        let side = match planted.limb {
            Limb::LeftFoot => FootSide::Left,
            Limb::RightFoot => FootSide::Right,
        };
        animator.locomotion.name_plant(side, step_id(id));
    }
}

/// Where `frame`'s plan lands each foot next, in the world, and when where
/// a flight comes before it: the legs time every other step themselves. The
/// foot `landing_late` lands where the plan already stands it: handing it
/// its footfall after would turn it in mid-swing.
fn planned_steps(frame: &PlanFrame, landing_late: Option<Limb>) -> PlannedSteps {
    let plan = frame.plan();
    let next = |limb: Limb| {
        let landing = plan
            .stance_at(0.0)
            .filter(|stance| landing_late == Some(stance.limb) && stance.limb == limb)
            .map(|stance| PlannedStep {
                id: stance.footfall.map(step_id),
                at: frame.frame.world_point(stance.at),
                landing: None,
            });
        landing.or_else(|| {
            plan.footfalls()
                .find(|(_, contact)| contact.limb == limb)
                .map(|(time, contact)| PlannedStep {
                    id: contact.footfall.map(step_id),
                    at: frame.frame.world_point(contact.at),
                    landing: follows_a_flight(plan, time).then_some(time),
                })
        })
    };
    PlannedSteps {
        left: next(Limb::LeftFoot),
        right: next(Limb::RightFoot),
    }
}

/// Whether one of `plan`'s flights, under way or still to come, starts
/// before `time` seconds in: a footfall at `time` is that flight's landing
/// or follows it.
fn follows_a_flight(plan: &Plan, time: f32) -> bool {
    plan.phases
        .iter()
        .any(|phase| matches!(phase.motion, Motion::Flight { .. }) && phase.start < time)
}

/// The plan in the world: the body's path (dashed in flight by its gaps) and
/// every footfall, faded where tentative, red for a refusal.
fn draw(frame: &PlanFrame, params: &GaitParams, overlays: &mut DebugOverlays) {
    let query = StripQuery::new(&frame.section, params);
    let plan = frame.plan();
    let base = if frame.outcome.is_ok() { PATH } else { REFUSED };
    let tentative_from = plan.phases.get(plan.committed).map(|phase| phase.start);
    let fade = |time: f32, colour: Colour| {
        if tentative_from.is_some_and(|from| time > from) {
            Colour::new(colour.r, colour.g, colour.b, TENTATIVE_ALPHA)
        } else {
            colour
        }
    };
    for phase in &plan.phases {
        let (from, to, flying) = match phase.motion {
            Motion::Grounded { from, to, .. } => (from, to, false),
            Motion::Flight { takeoff, .. } => (takeoff.s, phase.end_s(), true),
        };
        let steps = ((to - from) / PATH_STEP).ceil().max(1.0) as usize;
        let point = |step: usize| {
            let s = from + (to - from) * step as f32 / steps as f32;
            let z = phase
                .flight_height(s)
                .or_else(|| query.floor(s).map(|floor| floor.z))?;
            Some(frame.frame.world_point(PathVec::new(s, 0.0, z)))
        };
        let colour = fade(phase.start, base);
        for step in 0..steps {
            if flying && step % 2 == 1 {
                continue;
            }
            if let (Some(a), Some(b)) = (point(step), point(step + 1)) {
                overlays.add_line(a, b, colour);
            }
        }
    }
    for (time, contact) in plan.footfalls() {
        let colour = match contact.limb {
            Limb::LeftFoot => LEFT,
            Limb::RightFoot => RIGHT,
        };
        overlays.add_sphere(
            frame.frame.world_point(contact.at),
            FOOTFALL_RADIUS,
            fade(time, colour),
        );
    }
}
