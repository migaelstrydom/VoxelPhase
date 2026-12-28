//! Whether each object is at rest where it was authored.
//!
//! The game creates every body placed at rest asleep, so an object authored an
//! inch above its shelf, or half out of the water it should float in, stays
//! exactly there until something knocks it. Nothing about the placement point
//! says so — the footprint checks can see a void under a crate, not a crate
//! resting on another crate, nor a barrel's draft.
//!
//! So this asks the physics. Every object is spawned through its real
//! spawnable onto the real terrain and water, every body is woken, and the
//! world is stepped at the game's cadence until it has all come to rest.
//! Whatever moved on the way was not resting where it was authored.
//!
//! "At rest" is the sleep system's velocity test, not its verdict: a body with
//! an active constraint never sleeps (a fence post's anchor, a pendulum's
//! pivot), however still it is, and that is the engine's policy rather than
//! anything the level got wrong.
//!
//! ```text
//!   Level ──spawnables──▶ PhysicsWorld ◀── TerrainWorld (static geometry)
//!                              │       ◀── WaterWorld (buoyancy, still)
//!                   wake all, step until at rest
//!                              ▼
//!         per object: how far its bodies moved and turned ──▶ Report
//! ```
//!
//! Two kinds of body are judged differently, because the game holds them to
//! something other than their authored pose:
//!
//! - A driven body (an `Actuator`: platforms, creatures; a `Swimmer`) is left
//!   asleep and unmeasured. Its drive decides where it is, and there is no
//!   drive here.
//! - A body that ends up afloat is judged on how far it rose, sank and turned,
//!   not on how far it went: a current carries a floater off by design.
//!
//! Headless, but not ECS-free: spawnables build their bodies through a specs
//! `World`, so the trial keeps one. Materials are placeholders; nothing draws.

use std::ops::ControlFlow;

use nalgebra::{Point3, UnitQuaternion};
use specs::shred::Fetch;
use specs::{Join, World, WorldExt};

use crate::app::world_builder::WorldBuilder;
use crate::components::RigidBodyComponent;
use crate::creature::Swimmer;
use crate::debug::DebugLines;
use crate::drive::Actuator;
use crate::level::drop::DropOutcome;
use crate::level::{
    create_level_water, sculpt_looks, spawn_object, spawn_order, Level, ObjectPlacement,
};
use crate::physics::{
    BodyType, PhysicsWorld, RigidBodyHandle, SequentialStepper, Stepper, SubstepForceProvider,
};
use crate::rendering::material::MaterialId;
use crate::sculpture::SculptTally;
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::water::buoyancy::{BuoyancyForceProvider, WaterSurface};
use crate::water::WaterWorld;

use super::report::{Report, Section};

/// The game's frame and physics step: 60 Hz frames of 1/240 s substeps.
pub(super) const FRAME_DT: f32 = 1.0 / 60.0;
const FIXED_DT: f32 = 1.0 / 240.0;
const MAX_SUBSTEPS: u32 = 12;

/// How long the world may take to go back to sleep before whatever is still
/// moving is reported as never coming to rest.
///
/// A crate dropped a few metres lands and sleeps within two seconds. A body
/// still awake after this is rolling, swinging or sliding, not settling.
pub const TRIAL_SECONDS: f32 = 6.0;

/// How far a body may move while settling before its object is reported.
///
/// Contact settles by the solver's allowed penetration and a floater bobs to
/// its draft; both are millimetres to a couple of centimetres. Five is clear
/// of that and still far below anything a player would notice as hovering.
pub const DRIFT_LIMIT: f32 = 0.05;

/// How far a body may turn while settling before its object is reported.
pub const TURN_LIMIT_DEGREES: f32 = 5.0;

/// How far above the water's surface a body's centre may end and still count
/// as afloat.
///
/// A floater's centre rides at or below the surface; half a metre admits a
/// large, light one riding high without taking in a body resting on a bank.
pub(super) const AFLOAT_BAND: f32 = 0.5;

/// Frames every body must stay at rest before the trial calls the world
/// settled: the sleep system's own delay, so a ball at the top of a bounce is
/// not mistaken for one lying still.
const SETTLE_FRAMES: u32 = 30;

/// Kinds whose look is sculpted as each one spawns, not ahead: a rock's and
/// a menhir's weathering is read from where it stands, its height taken from
/// the terrain under it.
const SCULPTED_AS_SPAWNED: &[&str] = &["Rock", "Menhir"];

/// A level's objects spawned into a physics world of their own, ready to be
/// woken and watched.
pub struct RestTrial {
    /// Holds the physics, the terrain and the water the spawnables built into.
    world: World,
    /// Every object that spawned at least one body that is not driven, in
    /// level order.
    objects: Vec<TrialObject>,
    /// Every dropped object whose drop went wrong, as a finding.
    drop_problems: Vec<String>,
    /// Every object that sculpted a look as it spawned, which its
    /// `sculpt_looks` should have sculpted ahead, as a finding.
    sculpted_late: Vec<String>,
}

/// One authored object and the bodies it became, but any that is driven.
pub(super) struct TrialObject {
    /// How the object is named in findings.
    pub(super) label: String,
    /// Each body and the pose it was created in.
    pub(super) bodies: Vec<(RigidBodyHandle, Point3<f32>, UnitQuaternion<f32>)>,
    /// Authored out of rest on purpose, in an `unsettled` segment: simulated
    /// with everything else, never reported for moving.
    pub(super) unsettled: bool,
}

/// How far one object ended up from where it was authored.
#[derive(Debug, Clone)]
pub struct Drift {
    /// How the object is named in findings.
    pub label: String,
    /// Largest distance any of its bodies moved, in metres.
    pub distance: f32,
    /// Largest height any of its bodies lost, in metres; negative if it rose.
    pub drop: f32,
    /// Largest angle any of its bodies turned through, in degrees.
    pub turn_degrees: f32,
    /// Whether any of its bodies was still awake when the trial ended.
    pub still_moving: bool,
}

impl Drift {
    fn is_significant(&self) -> bool {
        self.still_moving || self.distance > DRIFT_LIMIT || self.turn_degrees > TURN_LIMIT_DEGREES
    }

    /// Whether it went nowhere and still never slept: it jitters in place.
    fn only_restless(&self) -> bool {
        self.distance <= DRIFT_LIMIT && self.turn_degrees <= TURN_LIMIT_DEGREES
    }

    fn describe(&self) -> String {
        let mut parts = Vec::new();
        if self.drop > DRIFT_LIMIT {
            parts.push(format!("fell {:.2} m", self.drop));
        } else if self.drop < -DRIFT_LIMIT {
            parts.push(format!("rose {:.2} m", -self.drop));
        }
        if self.distance > DRIFT_LIMIT && self.drop.abs() < self.distance * 0.9 {
            parts.push(format!("moved {:.2} m", self.distance));
        }
        if self.turn_degrees > TURN_LIMIT_DEGREES {
            parts.push(format!("turned {:.0}°", self.turn_degrees));
        }
        if self.still_moving && self.only_restless() {
            parts.push(format!(
                "stayed put but never came to rest in {TRIAL_SECONDS:.0} s: it jitters in \
                 place, and once woken costs a solve every frame"
            ));
        } else if self.still_moving {
            parts.push(format!("was still moving after {TRIAL_SECONDS:.0} s"));
        }
        parts.join(", ")
    }
}

/// What a trial found.
#[derive(Debug, Clone)]
pub struct RestOutcome {
    /// Dynamic bodies the level's objects spawned.
    pub bodies: usize,
    /// Simulated seconds until every body was at rest, if it ever was.
    pub settled_after: Option<f32>,
    /// Every object that did not stay where it was authored.
    pub drifts: Vec<Drift>,
    /// Objects in `unsettled` segments, simulated but not judged.
    pub unjudged: usize,
}

impl RestTrial {
    /// Spawn every object of `level` onto `terrain` and the level's water.
    ///
    /// Takes the terrain because terrain-anchored spawnables read it out of the
    /// world as they spawn; [`RestTrial::terrain`] lends it back.
    pub fn spawn(level: &Level, terrain: TerrainWorld) -> Self {
        let water = create_level_water(level, &terrain);
        let mut world = WorldBuilder::new()
            .with_default_resources()
            .build()
            .expect("a world with no device attached builds infallibly");
        world.insert(terrain);
        if let Some(water) = water {
            world.insert(water);
        }

        sculpt_looks(level);
        let mut objects = Vec::new();
        let mut drop_problems = Vec::new();
        let mut sculpted_late = Vec::new();
        for entry in spawn_order(level) {
            let materials = vec![MaterialId(0); entry.object.to_spawnable().material_count()];
            let sculpted_before = SculptTally::on_this_thread();
            let spawned = spawn_object(&mut world, entry.object, &materials);
            let late = SculptTally::on_this_thread() - sculpted_before;
            let kind = entry.object.describe().kind;
            if late > 0 && !SCULPTED_AS_SPAWNED.contains(&kind) {
                sculpted_late.push(format!(
                    "{} #{} in '{}' sculpted {late} look(s) as it spawned that its \
                     sculpt_looks did not sculpt ahead",
                    kind,
                    entry.ordinal + 1,
                    level.segments[entry.segment].name
                ));
            }

            let physics = &world.read_resource::<PhysicsResource>().world;
            let bodies: Vec<_> = spawned
                .bodies
                .iter()
                .filter_map(|&h| physics.body(h).map(|b| (h, b)))
                .filter(|(_, b)| !b.is_kinematic())
                .map(|(h, b)| (h, b.position(), b.rotation()))
                .collect();

            let name = |at: Point3<f32>| {
                format!(
                    "{} #{} in '{}' at ({:.1}, {:.1}, {:.1})",
                    entry.object.describe().kind,
                    entry.ordinal + 1,
                    level.segments[entry.segment].name,
                    at.x,
                    at.y,
                    at.z
                )
            };
            let first = bodies.first().map(|&(_, at, _)| at);
            if let Some(problem) = spawned.drop.as_ref().and_then(DropOutcome::problem) {
                let at = first.unwrap_or_else(|| match entry.object.describe().placement {
                    ObjectPlacement::Free(p) | ObjectPlacement::Dropped(p) => p,
                    ObjectPlacement::TerrainAnchored(spot) => {
                        Point3::new(spot.x, spot.y.unwrap_or(0.0), spot.z)
                    }
                });
                drop_problems.push(format!("{} {problem}", name(at)));
            }
            if let Some(first) = first {
                objects.push((
                    entry.ordinal,
                    TrialObject {
                        label: name(first),
                        bodies,
                        unsettled: level.segments[entry.segment].unsettled,
                    },
                ));
            }
        }
        objects.sort_by_key(|(ordinal, _)| *ordinal);
        let mut objects: Vec<_> = objects.into_iter().map(|(_, o)| o).collect();

        let driven = driven_bodies(&world);
        // Nothing drives them here, so they are held where they start, under
        // whatever rides on them.
        for &handle in &driven {
            world
                .write_resource::<PhysicsResource>()
                .world
                .set_body_type(handle, BodyType::Static);
        }
        for object in &mut objects {
            object.bodies.retain(|(h, _, _)| !driven.contains(h));
        }
        objects.retain(|object| !object.bodies.is_empty());

        Self {
            world,
            objects,
            drop_problems,
            sculpted_late,
        }
    }

    /// The terrain the trial was spawned on.
    pub fn terrain(&self) -> Fetch<'_, TerrainWorld> {
        self.world.read_resource::<TerrainWorld>()
    }

    /// Wake everything and step until it is all at rest again, or until
    /// [`TRIAL_SECONDS`] have passed.
    pub fn run(&mut self) -> RestOutcome {
        let handles = self.handles();
        {
            let mut physics = self.world.write_resource::<PhysicsResource>();
            for &handle in &handles {
                physics.world.wake_body(handle);
            }
        }

        let settled_after = self.settle(TRIAL_SECONDS);

        let water = self.world.try_fetch::<WaterWorld>();
        let query = water.as_deref().map(WaterWorld::query);
        let physics = self.world.read_resource::<PhysicsResource>();
        let drifts = self
            .objects
            .iter()
            .filter(|object| !object.unsettled)
            .map(|object| {
                object.drift(
                    &physics.world,
                    query.as_ref().map(|q| q as &dyn WaterSurface),
                )
            })
            .filter(Drift::is_significant)
            .collect();

        RestOutcome {
            bodies: handles.len(),
            settled_after,
            drifts,
            unjudged: self.objects.iter().filter(|o| o.unsettled).count(),
        }
    }

    /// Step until every body is at rest, or until `seconds` have passed,
    /// without waking anything. Returns when it came to rest, if it did.
    pub fn settle(&mut self, seconds: f32) -> Option<f32> {
        let handles = self.handles();
        let mut settled_after = None;
        let mut frames_at_rest = 0;
        self.simulate(seconds, |world, _, elapsed| {
            if handles.iter().all(|&h| is_at_rest(world, h)) {
                frames_at_rest += 1;
            } else {
                frames_at_rest = 0;
            }
            if frames_at_rest >= SETTLE_FRAMES {
                settled_after = Some(elapsed);
                return ControlFlow::Break(());
            }
            ControlFlow::Continue(())
        });
        settled_after
    }

    /// The objects being judged, with their bodies.
    pub(super) fn objects(&self) -> &[TrialObject] {
        &self.objects
    }

    /// Every body being judged, with its object's label.
    pub fn labelled_bodies(&self) -> impl Iterator<Item = (&str, RigidBodyHandle)> {
        self.objects.iter().flat_map(|object| {
            object
                .bodies
                .iter()
                .map(|(handle, _, _)| (object.label.as_str(), *handle))
        })
    }

    /// The world the objects spawned into, to read what each is made of.
    pub fn world(&self) -> &World {
        &self.world
    }

    /// The world, to play it on by hand. What breaks then becomes entities
    /// and bodies of its own, which the trial's objects do not list.
    pub fn world_mut(&mut self) -> &mut World {
        &mut self.world
    }

    /// Every body being judged.
    pub fn handles(&self) -> Vec<RigidBodyHandle> {
        self.objects
            .iter()
            .flat_map(|o| o.bodies.iter().map(|(h, _, _)| *h))
            .collect()
    }

    /// The trial's physics, to read where everything came to rest.
    pub fn physics(&self) -> Fetch<'_, PhysicsResource> {
        self.world.read_resource::<PhysicsResource>()
    }

    /// The trial's physics, to change bodies between runs.
    pub fn physics_mut(&self) -> specs::shred::FetchMut<'_, PhysicsResource> {
        self.world.write_resource::<PhysicsResource>()
    }

    /// Step the world at the game's cadence, on the level's terrain and with
    /// its water's buoyancy, for up to `seconds`. `frame` sees the world and
    /// the water after each frame, with the time elapsed, and may stop early.
    pub(super) fn simulate(
        &mut self,
        seconds: f32,
        mut frame: impl FnMut(&PhysicsWorld, Option<&dyn WaterSurface>, f32) -> ControlFlow<()>,
    ) {
        let handles = self.handles();
        let terrain = self.world.read_resource::<TerrainWorld>();
        let water = self.world.try_fetch::<WaterWorld>();
        let mut physics = self.world.write_resource::<PhysicsResource>();
        let world = &mut physics.world;

        let query = water.as_deref().map(WaterWorld::query);
        let buoyancy = query
            .as_ref()
            .map(|q| BuoyancyForceProvider::new(q, handles));
        let providers: Vec<&dyn SubstepForceProvider> = buoyancy
            .as_ref()
            .map(|p| vec![p as &dyn SubstepForceProvider])
            .unwrap_or_default();

        let mut stepper = SequentialStepper::new(FIXED_DT, MAX_SUBSTEPS);
        let mut debug_lines = DebugLines::default();
        let mut elapsed = 0.0;
        while elapsed < seconds {
            stepper.step(
                world,
                FRAME_DT,
                &*terrain,
                &[],
                &providers,
                &mut debug_lines,
            );
            debug_lines.clear();
            elapsed += FRAME_DT;
            let surface = query.as_ref().map(|q| q as &dyn WaterSurface);
            if frame(world, surface, elapsed).is_break() {
                break;
            }
        }
    }
}

impl TrialObject {
    fn drift(&self, world: &PhysicsWorld, water: Option<&dyn WaterSurface>) -> Drift {
        let mut drift = Drift {
            label: self.label.clone(),
            distance: 0.0,
            drop: 0.0,
            turn_degrees: 0.0,
            still_moving: false,
        };
        for &(handle, start, rotation) in &self.bodies {
            // A body the trial lost — removed by a fracture, say — has moved
            // by definition, but not in a way this can measure.
            let Some(body) = world.body(handle) else {
                continue;
            };
            let end = body.position();
            let drop = start.y - end.y;
            let afloat = water
                .and_then(|w| w.sample(end))
                .is_some_and(|s| end.y < s.surface_level + AFLOAT_BAND);
            let distance = if afloat {
                drop.abs()
            } else {
                (end - start).norm()
            };
            drift.distance = drift.distance.max(distance);
            if drop.abs() > drift.drop.abs() {
                drift.drop = drop;
            }
            drift.turn_degrees = drift
                .turn_degrees
                .max(rotation.angle_to(&body.rotation()).to_degrees());
            drift.still_moving |= !afloat && !is_at_rest(world, handle);
        }
        drift
    }
}

/// Whether a body is asleep, or slow enough that the sleep system would put it
/// to sleep were it free to.
pub fn is_at_rest(world: &PhysicsWorld, handle: RigidBodyHandle) -> bool {
    if world.is_sleeping(handle) {
        return true;
    }
    let Some(body) = world.body(handle) else {
        return true;
    };
    let sleep = &world.config().sleep;
    body.linear_velocity().norm() < sleep.linear_threshold
        && body.angular_velocity().norm() < sleep.angular_threshold
}

/// Every body a drive holds, rather than its authored pose: an `Actuator`'s,
/// and a swimmer's, which holds itself in the water by thrust.
fn driven_bodies(world: &World) -> Vec<RigidBodyHandle> {
    let bodies = world.read_storage::<RigidBodyComponent>();
    let actuators = world.read_storage::<Actuator>();
    let swimmers = world.read_storage::<Swimmer>();
    (&bodies, &actuators)
        .join()
        .map(|(b, _)| b.0)
        .chain((&bodies, &swimmers).join().map(|(b, _)| b.0))
        .collect()
}

/// Run a trial and report every object that did not stay where it was put.
///
/// Warnings, not errors: an object dropped from a height on purpose is
/// legitimate. It is still worth knowing about, because in the game it will
/// not drop — it starts asleep, and hangs there until something wakes it.
pub fn check_rest(trial: &mut RestTrial, report: &mut Report) -> Section {
    let outcome = trial.run();

    let mut section = Section::new("Rest");
    section
        .row("Dynamic bodies", outcome.bodies.to_string())
        .row(
            "At rest again after",
            match outcome.settled_after {
                Some(t) => format!("{t:.2} s"),
                None => format!("not within {TRIAL_SECONDS:.0} s"),
            },
        )
        .row("Objects not at rest", outcome.drifts.len().to_string())
        .row(
            "Not judged (unsettled segments)",
            outcome.unjudged.to_string(),
        )
        .note(
            "Every body starts asleep in the game, so an object reported here stays where \
             it was authored until something disturbs it.",
        );

    for problem in &trial.drop_problems {
        report.warn("drop", problem.clone());
    }
    for late in &trial.sculpted_late {
        report.error("sculpt", late.clone());
    }

    for drift in &outcome.drifts {
        report.warn(
            "rest",
            format!(
                "{} is not at rest where authored: {}",
                drift.label,
                drift.describe()
            ),
        );
    }

    section
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::ConvexShape;
    use crate::level::resolve_placements;
    use crate::level_check::build_terrain;

    /// Flat ground at y = 0, and one crate with its centre at `crate_y`.
    fn crate_level(crate_y: f32) -> Level {
        flat_level(&format!("Crate(pos: (4.0, {crate_y}, 4.0), size: 0.5)"))
    }

    /// Flat ground at y = 0 under the given objects.
    fn flat_level(objects: &str) -> Level {
        let ron = format!(
            r#"
            Level(
                name: "Rest",
                segments: [(
                    name: "main",
                    terrain: Terrain(
                        voxel_size: 1.0,
                        bounds: (min: (-32.0, -32.0, -32.0), max: (32.0, 32.0, 32.0)),
                        base_height: 0.0,
                        features: [],
                    ),
                    objects: [{objects}],
                )],
                placements: [Root(segment: "main")],
                player_spawn: (0.0, 2.0, 0.0),
            )
            "#
        );
        let mut level: Level = ron::from_str(&ron).expect("rest level should parse");
        level.frames = resolve_placements(&level).expect("rest placement should resolve");
        level
    }

    fn trial(level: &Level) -> RestOutcome {
        RestTrial::spawn(level, build_terrain(level)).run()
    }

    #[test]
    fn a_crate_hanging_in_the_air_is_reported_as_falling() {
        let outcome = trial(&crate_level(3.0));
        assert_eq!(outcome.drifts.len(), 1, "{:?}", outcome.drifts);
        let drift = &outcome.drifts[0];
        assert!(drift.drop > 2.0, "a 3 m hang fell only {:.2} m", drift.drop);
        assert!(drift.describe().starts_with("fell"), "{}", drift.describe());
    }

    /// Every body of the trial's objects, where it is now, in level order.
    fn object_heights(trial: &RestTrial) -> Vec<f32> {
        let physics = trial.physics_mut();
        trial
            .objects()
            .iter()
            .map(|o| physics.world.body(o.bodies[0].0).unwrap().position().y)
            .collect()
    }

    #[test]
    fn a_dropped_crate_lands_on_the_ground_and_rests() {
        let level = flat_level("Dropped(Crate(pos: (4.0, 3.0, 4.0), size: 0.5))");
        let mut trial = RestTrial::spawn(&level, build_terrain(&level));
        assert!(trial.drop_problems.is_empty(), "{:?}", trial.drop_problems);
        let y = object_heights(&trial)[0];
        assert!((y - 0.5).abs() < 0.02, "landed with its centre at {y:.3}");

        let outcome = trial.run();
        assert!(outcome.drifts.is_empty(), "{:?}", outcome.drifts);
    }

    /// The drop is listed first, yet lands on the crate after it: placed
    /// objects are spawned before any drop.
    #[test]
    fn a_dropped_crate_lands_on_a_crate_authored_after_it() {
        let level = flat_level(
            "Dropped(Crate(pos: (4.0, 5.0, 4.0), size: 0.5)), \
             Crate(pos: (4.0, 0.5, 4.0), size: 0.5)",
        );
        let mut trial = RestTrial::spawn(&level, build_terrain(&level));
        assert!(trial.drop_problems.is_empty(), "{:?}", trial.drop_problems);
        let heights = object_heights(&trial);
        assert!((heights[0] - 1.5).abs() < 0.02, "top at {:.3}", heights[0]);
        assert!((heights[1] - 0.5).abs() < 0.02, "base at {:.3}", heights[1]);

        let outcome = trial.run();
        assert!(outcome.drifts.is_empty(), "{:?}", outcome.drifts);
    }

    #[test]
    fn a_drop_that_starts_buried_is_reported_and_left_alone() {
        let level = flat_level("Dropped(Crate(pos: (4.0, 0.3, 4.0), size: 0.5))");
        let trial = RestTrial::spawn(&level, build_terrain(&level));
        assert_eq!(trial.drop_problems.len(), 1, "{:?}", trial.drop_problems);
        assert!(
            trial.drop_problems[0].contains("start it higher"),
            "{}",
            trial.drop_problems[0]
        );
        let y = object_heights(&trial)[0];
        assert!((y - 0.3).abs() < 1e-4, "moved to {y:.3}");
    }

    #[test]
    fn a_crate_riding_a_platform_is_silent() {
        let platform = "MovingPlatform(half_extents: (2.0, 0.25, 2.0), speed: 2.0, \
                        waypoints: [(4.0, 3.0, 4.0), (4.0, 3.0, 12.0)])";
        let crate_on_it = "Crate(pos: (4.0, 3.75, 4.0), size: 0.5)";
        let outcome = trial(&flat_level(&format!("{platform}, {crate_on_it}")));
        assert!(outcome.drifts.is_empty(), "{:?}", outcome.drifts);
    }

    #[test]
    fn a_crate_resting_on_the_ground_is_silent() {
        let outcome = trial(&crate_level(0.5));
        assert!(outcome.drifts.is_empty(), "{:?}", outcome.drifts);
        assert!(outcome.settled_after.is_some());
    }

    /// A fence post is flat-topped to physics as it is drawn: its collider
    /// reaches the drawn top across its whole width, not a domed cap.
    #[test]
    fn a_fence_post_is_flat_topped() {
        let level = flat_level("FencePost(pos: (4.0, 4.0))");
        let trial = RestTrial::spawn(&level, build_terrain(&level));
        let physics = trial.physics_mut();
        let (body, _, _) = trial.objects()[0].bodies[0];
        let body = physics.world.body(body).unwrap();
        let collider = physics.world.collider(body.colliders()[0]).unwrap();
        let crate::physics::ColliderShape::Convex(ConvexShape::Hull { hull }) = collider.shape()
        else {
            panic!("a fence post's collider is a {:?}", collider.shape());
        };
        let top = hull.vertices.iter().map(|v| v.y).fold(f32::MIN, f32::max);
        let at_top = hull
            .vertices
            .iter()
            .filter(|v| (v.y - top).abs() < 1e-5)
            .count();
        assert!(at_top >= 3, "the top is a point or an edge, not a face");
    }

    /// A body's origin is its centre of mass: every dynamic body a table, a
    /// plank bridge or a temple spawns is already centred on its colliders.
    #[test]
    fn compound_props_spawn_centred_on_their_mass() {
        let level = flat_level(
            "Table(pos: (-12.0, 1.0, -12.0)), \
             PlankBridge(pos: (0.0, 0.0, 12.0), length: 6.0), \
             Temple(pos: (8.0, 0.0, -8.0))",
        );
        let trial = RestTrial::spawn(&level, build_terrain(&level));
        let mut physics = trial.physics_mut();
        for object in trial.objects() {
            for &(body, _, _) in &object.bodies {
                let off = physics.world.recenter_on_colliders(body);
                assert!(
                    off.norm() < 1e-3,
                    "{}: body origin {:.3} m from its centre of mass",
                    object.label,
                    off.norm()
                );
            }
        }
    }

    #[cfg(feature = "level_scenarios")]
    mod shipped {
        use super::*;
        use crate::level::load_level;
        use crate::level::loader::shipped_levels;

        /// Objects known not to rest where authored, per shipped level: open
        /// placement findings, to be fixed as level work. A level not listed
        /// has none.
        ///
        /// The count may fall but not rise: a level with more drifts than
        /// this has a new one, and a level with fewer has had one fixed, and
        /// its count here is lowered to match.
        const KNOWN_DRIFTS: &[(&str, usize)] = &[
            // The cherry floating in the fall's pool: the fall lands out in
            // the pool, and the current it sets up turns the cherry.
            ("island_sea.level.ron", 1),
            // The greybox's trampoline and giant peach each settle a few
            // centimetres.
            ("intro.level.ron", 2),
            ("skyway.level.ron", 4),
            ("subsidence.level.ron", 4),
            ("test_arena.level.ron", 3),
            ("test_segments.level.ron", 5),
            ("water_park.level.ron", 3),
            ("wrecking_yard.level.ron", 4),
        ];

        /// Every shipped level's objects rest where they were authored, but
        /// for its known drifts.
        ///
        /// In the game each of them starts asleep, so one that is not at rest
        /// hangs, floats or sits embedded exactly as authored until something
        /// disturbs it.
        #[test]
        fn shipped_levels_are_at_rest_where_authored() {
            let paths = shipped_levels();

            let mut problems = Vec::new();
            for path in &paths {
                let name = path.file_name().unwrap().to_string_lossy();
                let level = load_level(path).expect("shipped level should load");
                let drifts = trial(&level).drifts;
                let known = KNOWN_DRIFTS
                    .iter()
                    .find(|(level, _)| *level == name)
                    .map_or(0, |(_, count)| *count);
                if drifts.len() < known {
                    problems.push(format!(
                        "{name}: {} drift(s), {known} known; lower KNOWN_DRIFTS to match",
                        drifts.len()
                    ));
                } else if drifts.len() > known {
                    let listed: Vec<_> = drifts
                        .iter()
                        .map(|drift| format!("  {} — {}", drift.label, drift.describe()))
                        .collect();
                    problems.push(format!(
                        "{name}: {} drift(s), {known} known:\n{}",
                        drifts.len(),
                        listed.join("\n")
                    ));
                }
            }
            assert!(problems.is_empty(), "{}", problems.join("\n"));
        }

        /// Spawning a shipped level's objects sculpts nothing: each one's
        /// `sculpt_looks` sculpted ahead, across threads, every look its
        /// spawn draws. A look another test made first is not caught here,
        /// as spawn finds it made; `level_check`, run fresh, catches it.
        #[test]
        fn shipped_levels_sculpt_every_look_ahead() {
            let late: Vec<String> = shipped_levels()
                .iter()
                .flat_map(|path| {
                    let level = load_level(path).expect("shipped level should load");
                    RestTrial::spawn(&level, build_terrain(&level)).sculpted_late
                })
                .collect();
            assert!(late.is_empty(), "{}", late.join("\n"));
        }
    }
}
