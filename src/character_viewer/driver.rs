//! Runs a scenario in the real game and records what the character did.
//!
//! ```text
//!   Scenario ─▶ GameHarness::open(level)          (the game, headless)
//!                  │
//!                  ├─ take the level's player: drop its `InputDriven` marker,
//!                  │  so the keyboard no longer writes its intent, and stand
//!                  │  it at the scenario's start
//!                  │
//!   per frame:     ├─ Pilot ─CharacterIntent─▶ the character
//!                  ├─ CameraRig ─▶ place the camera on the character
//!                  ├─ step: run_frame (every system, the renderer included)
//!                  └─ record ─▶ FrameRecord, and a Tile when one is due
//! ```
//!
//! Nothing below the intent is stood in for. The character is the player the
//! level spawns, with its capsule, constraint, actuator and animator; physics,
//! buoyancy and the water are the game's own, and each tile is a frame the
//! game drew. What the tool contributes is the brain and the camera. A run
//! judged by the level's objective is played by the level's player; in any
//! other it is no `Player`, so that creatures leave it alone.

use std::path::Path;

use nalgebra::{Point3, UnitQuaternion, Vector3};
use specs::{Entity, Join, World, WorldExt};
use traversal_planner::plan::Limb;
use traversal_planner::section::SphereCaster;

use crate::animation::{CharacterAnimator, CharacterRigConfig, FootSide};
use crate::character::{
    CharacterIntent, CharacterState, Dragged, Grounding, Immersion, LocomotionConfig,
};
use crate::components::{Position, RigidBodyComponent, Rotation};
use crate::core::error::{EngineError, EngineResult};
use crate::harm::{Band, Harm};
use crate::level::load_level;
use crate::objective::LevelProgress;
use crate::physics::{PhysicsWorld, RigidBodyHandle};
use crate::player::{InputDriven, Player};
use crate::render_perf::GameHarness;
use crate::rendering::renderer::Renderer;
use crate::rendering::water::RiverMesh;
use crate::systems::{resolve_ground_speed, LevelRestart, PhysicsResource};
use crate::terrain::TerrainWorld;
use crate::traversal::{carriers, PathFrame, PhysicsCaster, TraversalPlanState};
use crate::water::WaterWorld;
use crate::water_audit::WaterAudit;

use super::boatman::Boatman;
use super::cues;
use super::objective::Standing;
use super::pilot::Pilot;
use super::record::{tilt_degrees, FootRecord, FrameRecord, MissedCue, Take, Tile};
use super::scenario::{Judged, Scenario};

/// How far above the bottom sphere the floor cast under it starts, in
/// metres: over any lip the body is still rounding.
const RIDE_CAST_ABOVE: f32 = 0.5;
/// How far below it the cast gives up, in metres.
const RIDE_CAST_BELOW: f32 = 3.0;
/// How far behind the body the second floor cast is, in metres: the
/// traversal planner's body station spacing.
pub const RIDE_SLOPE_RUN: f32 = 0.05;
/// Radius of the cast that finds the floor under a planted foot, in metres:
/// a sole's width, so a foot on a plank's edge finds the plank.
const FOOT_CAST_RADIUS: f32 = 0.03;
/// How soon a plan must land a foot for its footfall to be the one the foot
/// is stepping to, in seconds: about a swing. Later, it is a step further on.
pub const PLANNED_WITHIN: f32 = 0.2;

/// How a run is played and filmed.
#[derive(Clone, Copy, Debug)]
pub struct RunConfig {
    /// Frame rate, in Hz: the game's, about 60.
    pub frame_rate: f32,
    /// Render target size of each tile.
    pub width: u32,
    pub height: u32,
    /// How many tiles to film, evenly spaced across `from..to` of the run.
    /// Zero films nothing and skips the readback.
    pub tiles: usize,
    /// Fraction of the script where filming starts and stops.
    pub from: f32,
    pub to: f32,
    /// Whether the traversal plan is drawn in the frames filmed.
    pub plan: bool,
    /// Whether the traversal plan drives the character.
    pub track: bool,
    /// Whether the level's water is audited every frame.
    pub audit_water: bool,
}

impl Default for RunConfig {
    fn default() -> Self {
        Self {
            frame_rate: 60.0,
            width: 480,
            height: 320,
            tiles: 12,
            from: 0.0,
            to: 1.0,
            plan: false,
            track: false,
            audit_water: false,
        }
    }
}

/// Play `scenario` to the end of its script.
pub fn run(scenario: &Scenario, config: &RunConfig) -> EngineResult<Take> {
    let level = load_level(Path::new(scenario.level))
        .map_err(|e| EngineError::InvalidState(format!("{}: {e:?}", scenario.level)))?;
    let dt = 1.0 / config.frame_rate.max(1.0);
    let mut harness = GameHarness::open(&level, config.width, config.height, dt)?;

    let character = take_character(&mut harness, &scenario.judged)?;
    {
        let mut planning = harness.world_mut().write_resource::<TraversalPlanState>();
        planning.overlay = config.plan;
        planning.tracking = config.track;
    }
    place_character(&mut harness, character, scenario)?;
    cues::check(harness.world(), &scenario.script)?;
    let mut boatman = Boatman::wanted(harness.world(), &scenario.script)?;

    let duration = scenario.script.duration();
    let tile_times = tile_times(duration, config);
    let mut next_tile = 0;

    let mut pilot = Pilot::new(&scenario.script);
    let mut frames = Vec::new();
    let mut tiles = Vec::new();
    let mut time = 0.0;
    let mut body = body_position(&harness, character);
    let mut surface = None;
    let mut water = config.audit_water.then(WaterAudit::default);

    while let Some((mut intent, beat)) = pilot.intent(time, dt, |beat, cue| {
        cues::given(harness.world(), character, beat, cue)
    }) {
        if let (Some(boatman), Some(boating)) = (&mut boatman, beat.boating) {
            boatman.work(harness.world(), character, boating, dt, &mut intent);
        }
        let asked_speed = asked_speed(&harness, character, &intent);
        drive(&mut harness, character, intent);
        let (eye, look) = scenario.camera.frame(body, surface);
        harness.place_camera(eye, look);
        harness.step();
        if let Some(audit) = &mut water {
            with_water(harness.world(), |world, mesh, terrain| {
                audit.look(time, mesh, world, terrain)
            });
        }
        // A character that is no `Player` is taken out of the world if it
        // falls out of it (`OutOfWorldSystem`).
        if !harness.world().is_alive(character) {
            break;
        }

        let record = record(
            &harness,
            character,
            frames.len(),
            time,
            beat.label,
            asked_speed,
        )?;
        body = record.body;
        surface = record.level;

        let script_time = pilot.script_time(time) + 0.5 * dt;
        let due = tile_times.partition_point(|&tile| tile <= script_time);
        if next_tile < due {
            next_tile = due;
            tiles.push(Tile {
                caption: caption(&record),
                image: harness.snapshot()?,
            });
        }

        frames.push(record);
        time += dt;
        // The game begins the level again here.
        if harness.world().read_resource::<LevelRestart>().requested {
            break;
        }
    }

    if let Some(audit) = &mut water {
        with_water(harness.world(), |world, _, terrain| {
            audit.close(time, world, terrain)
        });
    }

    Ok(Take {
        water,
        scenario: scenario.name.to_string(),
        judged: scenario.judged,
        frames,
        tiles,
        missed: pilot
            .missed()
            .iter()
            .map(|beat| MissedCue {
                beat: beat.label,
                waited: beat.duration,
            })
            .collect(),
    })
}

/// Hands `look` the level's water, the mesh the renderer last drew of it, and
/// the terrain, if the level has any water.
fn with_water(world: &World, look: impl FnOnce(&WaterWorld, &RiverMesh, &TerrainWorld)) {
    let (Some(water), Some(terrain)) = (
        world.try_fetch::<WaterWorld>(),
        world.try_fetch::<TerrainWorld>(),
    ) else {
        return;
    };
    let renderer = world.read_resource::<Renderer>();
    look(&water, renderer.water_renderer.river_mesh(), &terrain);
}

/// Script times at which to film a tile; those a cue skips past make one.
fn tile_times(duration: f32, config: &RunConfig) -> Vec<f32> {
    if config.tiles == 0 {
        return Vec::new();
    }
    let (from, to) = (config.from * duration, config.to * duration);
    let span = (to - from).max(0.0);
    let steps = (config.tiles - 1).max(1) as f32;
    (0..config.tiles)
        .map(|i| from + span * i as f32 / steps)
        .collect()
}

/// The level's player, with the keyboard disconnected from it.
///
/// Dropping `InputDriven` leaves everything that makes it a character — intent,
/// state, actuator, animator — and removes only the one system that writes
/// its intent, which is what makes the pilot its brain. Unless the run is
/// `judged` by the objective, or is an encounter with the level's creatures, it
/// is no longer the `Player` either: a run about how the body moves is not to
/// be a fight with whatever lives there.
fn take_character(harness: &mut GameHarness, judged: &Judged) -> EngineResult<Entity> {
    let world = harness.world_mut();
    let entity = {
        let entities = world.entities();
        let players = world.read_storage::<Player>();
        (&entities, &players).join().map(|(e, _)| e).next()
    }
    .ok_or_else(|| EngineError::InvalidState("the level spawned no player".to_string()))?;
    world.write_storage::<InputDriven>().remove(entity);
    if !matches!(judged, Judged::Objective | Judged::Encounter) {
        world.write_storage::<Player>().remove(entity);
    }
    Ok(entity)
}

/// Stand the character at the scenario's start, facing its way: on the ground,
/// or floating at the surface if the start is water too deep to stand in.
fn place_character(
    harness: &mut GameHarness,
    character: Entity,
    scenario: &Scenario,
) -> EngineResult<()> {
    let (x, z) = scenario.start;
    let ground = harness
        .surface_at(x, z)
        .ok_or_else(|| EngineError::InvalidState(format!("no ground at ({x}, {z})")))?;
    let world = harness.world_mut();
    let half_height = world
        .read_storage::<LocomotionConfig>()
        .get(character)
        .map(|c| c.collider_half_height)
        .unwrap_or(0.5);
    let standing = ground.y + half_height;
    let surface = world
        .try_fetch::<WaterWorld>()
        .and_then(|water| water.query().level_at(Point3::new(x, standing, z)));
    let y = match surface {
        Some(level) if level > standing => level,
        _ => standing,
    };
    let position = Point3::new(x, y, z);
    let rotation = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), scenario.yaw);

    let handle = world
        .read_storage::<RigidBodyComponent>()
        .get(character)
        .map(|b| b.0)
        .ok_or_else(|| EngineError::InvalidState("the player has no body".to_string()))?;
    {
        let mut physics = world.write_resource::<PhysicsResource>();
        let body = physics
            .world
            .body_mut(handle)
            .ok_or_else(|| EngineError::InvalidState("the player's body is gone".to_string()))?;
        body.set_position(position);
        body.set_rotation(rotation);
        body.set_linear_velocity(Vector3::zeros());
        body.set_angular_velocity(Vector3::zeros());
    }
    if let Some(p) = world.write_storage::<Position>().get_mut(character) {
        p.0 = position.coords;
    }
    if let Some(r) = world.write_storage::<Rotation>().get_mut(character) {
        r.0 = scenario.yaw;
    }
    // An animator built where the level spawned the player would open the run
    // with both feet planted somewhere else and a stride to recover them.
    let animator = CharacterAnimator::new(
        CharacterRigConfig::default(),
        position,
        half_height,
        scenario.yaw,
    );
    world
        .write_storage::<CharacterAnimator>()
        .insert(character, animator)
        .map_err(|e| EngineError::InvalidState(format!("{e:?}")))?;
    Ok(())
}

fn drive(harness: &mut GameHarness, character: Entity, intent: CharacterIntent) {
    let world = harness.world_mut();
    if let Some(slot) = world.write_storage::<CharacterIntent>().get_mut(character) {
        *slot = intent;
    }
}

/// Planar speed `intent` asks of the character, in m/s: what the character
/// controller resolves its gait to, scaled by how hard the stick is pushed.
fn asked_speed(harness: &GameHarness, character: Entity, intent: &CharacterIntent) -> f32 {
    let push = intent.direction.magnitude().min(1.0);
    if push == 0.0 {
        return 0.0;
    }
    harness
        .world()
        .read_storage::<LocomotionConfig>()
        .get(character)
        .map_or(0.0, |config| push * resolve_ground_speed(intent, config))
}

fn body_position(harness: &GameHarness, character: Entity) -> Point3<f32> {
    harness
        .world()
        .read_storage::<Position>()
        .get(character)
        .map(|p| Point3::from(p.0))
        .unwrap_or_else(Point3::origin)
}

/// Read the frame the game just ran off the character.
fn record(
    harness: &GameHarness,
    character: Entity,
    index: usize,
    time: f32,
    beat: &'static str,
    asked_speed: f32,
) -> EngineResult<FrameRecord> {
    let world = harness.world();
    let missing = |what: &str| EngineError::InvalidState(format!("the character has no {what}"));

    let states = world.read_storage::<CharacterState>();
    let state = states.get(character).ok_or_else(|| missing("state"))?;
    let animators = world.read_storage::<CharacterAnimator>();
    let animator = animators
        .get(character)
        .ok_or_else(|| missing("animator"))?;
    let handle = world
        .read_storage::<RigidBodyComponent>()
        .get(character)
        .map(|b| b.0)
        .ok_or_else(|| missing("body"))?;
    let grounded = world
        .read_storage::<Grounding>()
        .get(character)
        .map_or(false, |g| g.is_grounded);

    let physics = world.read_resource::<PhysicsResource>();
    let body = physics
        .world
        .body(handle)
        .ok_or_else(|| missing("live body"))?;
    let position = body.position();
    let configs = world.read_storage::<LocomotionConfig>();
    let config = configs
        .get(character)
        .ok_or_else(|| missing("locomotion"))?;
    let bottom = body.position()
        - body.rotation() * Vector3::y() * (config.collider_half_height - config.collider_radius);
    let ride_floor = ride_floor_at(
        world,
        &physics.world,
        handle,
        bottom,
        config.collider_radius,
    );
    let travel = Vector3::new(body.linear_velocity().x, 0.0, body.linear_velocity().z)
        .try_normalize(1.0e-3)
        .unwrap_or_else(Vector3::zeros);
    let ride_floor_behind = ride_floor_at(
        world,
        &physics.world,
        handle,
        bottom - travel * RIDE_SLOPE_RUN,
        config.collider_radius,
    );

    let water = world
        .read_storage::<Immersion>()
        .get(character)
        .and_then(|i| i.water);
    let harm = harm_of(
        world.read_storage::<Harm>().get(character),
        world.read_resource::<LevelRestart>().requested,
    );

    Ok(FrameRecord {
        index,
        time,
        beat,
        locomotion: state.locomotion.tag().to_string(),
        pose: animator
            .state
            .down
            .map_or(animator.pose_state.tag(), |down| down.posture_tag()),
        upper: format!("{:?}", animator.upper_state.transition_key()).to_lowercase(),
        harm,
        held: world.read_storage::<Dragged>().contains(character),
        objective: Standing::of(&world.read_resource::<LevelProgress>()),
        body: position,
        velocity: body.linear_velocity(),
        body_pitch: tilt_degrees(&body.rotation()),
        pitch_asked: state.body_pitch.to_degrees(),
        grounded,
        surface: water.map(|w| w.surface),
        level: water.map(|w| w.level),
        floor: water.map(|w| w.floor),
        pelvis: animator.skeleton.pelvis,
        head: animator.skeleton.head,
        bottom: bottom.y,
        ride_floor,
        ride_floor_behind,
        asked_speed,
        plan_forward: planned_path(world).map(|(path, _)| path.forward()),
        plan_offset: planned_path(world).map(|(path, _)| path.path_point(position).d),
        path_laid: planned_path(world).is_some_and(|(_, laid)| laid),
        plan_diverged: plan_diverged(world),
        others: physics
            .world
            .bodies()
            .iter()
            .filter(|(index, other)| *index != handle.0 && other.is_dynamic())
            .fold((0.0f32, 0.0f32), |(v, w), (_, other)| {
                (
                    v.max(other.linear_velocity().norm()),
                    w.max(other.angular_velocity().norm()),
                )
            }),
        feet: [FootSide::Left, FootSide::Right]
            .map(|side| foot_record(world, &physics.world, handle, animator, side)),
        leg_length: animator.config.leg_length(),
        facing: animator.state.facing,
    })
}

/// Height the bottom sphere would rest at on the floor under `bottom`, cast
/// as the traversal planner's strip casts its body floor: from a little above
/// the sphere, past the character's own body.
fn ride_floor_at(
    world: &World,
    physics: &PhysicsWorld,
    character: RigidBodyHandle,
    bottom: Point3<f32>,
    radius: f32,
) -> Option<f32> {
    let terrain = world.try_fetch::<TerrainWorld>()?;
    let exclude = [character];
    let carriers = carriers(&world.read_storage(), &world.read_storage());
    let caster = PhysicsCaster {
        world: physics,
        scenery: &*terrain,
        frame: PathFrame::new(bottom, 0.0),
        exclude: &exclude,
        filter: physics.filter_of(character),
        carriers: &carriers,
        top: bottom.y + RIDE_CAST_ABOVE,
        bottom: bottom.y - RIDE_CAST_BELOW,
    };
    caster
        .cast_down(0.0, 0.0, radius, f32::INFINITY)
        .map(|hit| hit.z)
}

/// One foot as the placer holds it, the animation asked for it and the rig
/// drew it, the floor under its plant, and where the traversal plan lands it
/// next.
fn foot_record(
    world: &World,
    physics: &PhysicsWorld,
    character: RigidBodyHandle,
    animator: &CharacterAnimator,
    side: FootSide,
) -> FootRecord {
    let (skeleton, state) = (&animator.skeleton, &animator.state);
    let (drawn, asked, hip) = match side {
        FootSide::Left => (skeleton.left_foot, state.left.position, skeleton.left_hip),
        FootSide::Right => (
            skeleton.right_foot,
            state.right.position,
            skeleton.right_hip,
        ),
    };
    let foot = animator.locomotion.foot(side);
    // Off, the legs hold the feet where the pose draws them: on no ground.
    let planted = foot.is_planted() && !animator.locomotion.placer().is_suspended();
    let ground = planted.then(|| {
        ride_floor_at(
            world,
            physics,
            character,
            foot.planted_position,
            FOOT_CAST_RADIUS,
        )
        .map(|centre| centre - FOOT_CAST_RADIUS)
    });
    FootRecord {
        planted,
        anchor: foot.planted_position,
        position: drawn,
        asked,
        hip,
        ground: ground.flatten(),
        planned: planned_footfall(world, side),
    }
}

/// This frame's traversal plan's path, and whether it was laid afresh this
/// frame, if the character planned.
fn planned_path(world: &World) -> Option<(PathFrame, bool)> {
    let state = world.try_fetch::<TraversalPlanState>()?;
    let frame = state.last.as_ref()?;
    Some((frame.frame, frame.cost.laid_afresh))
}

/// Whether this frame's traversal plan dropped the last one's commitment.
fn plan_diverged(world: &World) -> bool {
    world
        .try_fetch::<TraversalPlanState>()
        .and_then(|state| {
            state.last.as_ref().map(|frame| match &frame.outcome {
                Ok(planned) => planned.diverged,
                Err(refusal) => refusal.diverged,
            })
        })
        .unwrap_or(false)
}

/// Where this frame's traversal plan lands `side` next, in the world, if it
/// crosses (a refusal's steps are not given to the legs) and lands it within
/// [`PLANNED_WITHIN`]: as the legs are handed it, the footfall the plan
/// already stands on while the legs are still landing that foot there.
fn planned_footfall(world: &World, side: FootSide) -> Option<Point3<f32>> {
    let limb = match side {
        FootSide::Left => Limb::LeftFoot,
        FootSide::Right => Limb::RightFoot,
    };
    let state = world.try_fetch::<TraversalPlanState>()?;
    let frame = state.last.as_ref().filter(|frame| frame.outcome.is_ok())?;
    let plan = frame.plan();
    let standing = plan
        .stance_at(0.0)
        .filter(|stance| stance.limb == limb && state.landing_late == Some(limb))
        .map(|stance| stance.at);
    let landing = standing.or_else(|| {
        plan.footfalls()
            .find(|(_, contact)| contact.limb == limb)
            .filter(|&(time, _)| time <= PLANNED_WITHIN)
            .map(|(_, contact)| contact.at)
    });
    landing.map(|at| frame.frame.world_point(at))
}

fn caption(record: &FrameRecord) -> String {
    format!(
        "{:.2}s {} | {} {} | {:.0}°",
        record.time, record.beat, record.locomotion, record.pose, record.body_pitch
    )
}

/// The harm column: the last blow's band and how sudden it was, or
/// `restart` once the room has been asked to begin again.
fn harm_of(harm: Option<&Harm>, restart: bool) -> String {
    if restart {
        return "restart".to_string();
    }
    match harm.and_then(|harm| harm.last_blow) {
        Some((sudden, band)) => {
            let band = match band {
                Band::Light => "light",
                Band::Heavy => "heavy",
                Band::Deadly => "deadly",
            };
            format!("{band} {sudden:.1}")
        }
        None => "-".to_string(),
    }
}
