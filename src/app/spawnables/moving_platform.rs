//! A powered platform that patrols a route of world points under its own
//! motor.
//!
//! Nothing anchors it to the world. It is a heavy dynamic box with two pieces
//! of machinery bolted on:
//!
//! ```text
//!   MovingPlatformSystem ──► DriveIntent ──► Actuator ──► solver
//!    (thrust at the next     (intent)       (motor, capped
//!     waypoint, plus drag,                   acceleration)
//!     and back to its heading)
//!   DeckSuspension ──► KeepUpright ─────► solver
//!    (tilt, damping,     (attitude, soft or rigid)
//!     yaw)    └────────► body inertia
//! ```
//!
//! The motor commands speed and never position, but it commands it *toward* the
//! waypoint it is currently running to, recomputed from wherever the platform
//! actually is, so displacement is transient: shove it with a grenade and it
//! flies back at the same waypoint it was already heading for. Gravity stays
//! switched on, so a platform that loses its `Actuator` component — the same
//! trick `DeathSystem` uses on the player — stops being a platform and becomes
//! a falling box.
//!
//! [`PoweredBody`] is the part of that every platform shares, whatever it
//! looks like: the body, its suspension and its motor. The striped deck here
//! is one look on it; the ferry fish (`app::creatures`) is another.
//!
//! A platform may carry one of the level's solids (`MovingPlatformDef::carries`),
//! which hovers over its deck and goes with it until it is taken.

use nalgebra::{Point3, UnitQuaternion, UnitVector3, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, EntityBuilder, World, WorldExt};

use super::box_object::{box_model, box_sculpted, create_box_material_for_style};
use super::platonic_solid::PlatonicSolidDef;
use super::shared::finish::ColliderSurface;
use super::{MaterialCtx, Spawnable};
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::drive::{Actuator, BodyMotion, DriveIntent};
use crate::geometry::PlatonicSolid;
use crate::level::BoxStyle;
use crate::objective::Carried;
use crate::physics::constraint::ConstraintKind;
use crate::physics::{ColliderDesc, RigidBodyDesc};
use crate::platform::{DeckSuspension, Facing, MovingPlatform, RouteLoop, SeekMotion, Turning};
use crate::rendering::material::MaterialId;
use crate::rendering::physical_finish::PhysicalSurface;
use crate::sculpture::Sculpture;
use crate::systems::PhysicsResource;

/// The deck's material, and the home of the default density.
///
/// Light enough that the world can argue with it. Mass is the only thing that
/// decides how a platform meets an obstacle, and it decides both halves at
/// once: the motor can deliver `mass · MOTOR_MAX_ACCEL` of push, and a blast
/// moves the deck by `impulse / mass`. A heavy deck therefore bulldozes props
/// *and* shrugs off grenades, and there is no tuning of the motor that
/// separates the two — only the mass does.
const PLATFORM_SURFACE: PhysicalSurface = PhysicalSurface {
    restitution: 0.1,
    friction: 0.9,
    density: 30.0,
};

/// Every platform wears the same stripes.
///
/// The texture seed is a constant rather than something derived per platform
/// because a platform is equipment, not scenery: a player learns that a
/// yellow-and-black deck is a thing that carries them, and three decks with
/// three different looks teaches them nothing. The variety the seed buys is for
/// crates.
const PLATFORM_TEXTURE_SEED: u32 = 0;

/// Acceleration budget of the motor, in m/s². Must clear gravity with room to
/// spare or the platform sags on every upward leg; the lower this is, the more
/// a heavy load drags the patrol off its cruise speed.
const MOTOR_MAX_ACCEL: f32 = 40.0;

/// How hard the motor turns the deck, rad/s²: enough to get it square again
/// while the same motor presses one corner of it into a stop. The friction
/// there resists with up to `3 μ · MOTOR_MAX_ACCEL / R` for a square deck whose
/// corners are `R` out: 48 for the puzzle rooms' 3 m decks.
const MOTOR_TURN_ACCEL: f32 = 80.0;

/// How a knocked deck turns back to the heading it was built with: at a pace
/// that carries a passenger round rather than throwing them off.
const TURN_BACK_RATE: f32 = 0.5;
const TURN_BACK_STIFFNESS: f32 = 1.5;

/// How many materials the deck itself is drawn in.
const DECK_MATERIALS: usize = 1;

/// How high over the deck a solid it carries hovers, m: breast high, so that
/// whoever stands on the deck and walks up to it takes it.
const CARRIED_HEIGHT: f32 = 1.0;

#[derive(Deserialize)]
pub struct MovingPlatformDef {
    /// The patrol, in world space. The platform spawns on the first waypoint
    /// and heads for the second. Two waypoints is the shuttle it used to be;
    /// more than two corner at each one.
    pub waypoints: Vec<(f32, f32, f32)>,
    /// What happens at the end of the list: turn around, or wrap and go again.
    #[serde(default = "MovingPlatformDef::default_looping")]
    pub looping: RouteLoop,
    #[serde(default = "MovingPlatformDef::default_half_extents")]
    pub half_extents: (f32, f32, f32),
    /// Cruise speed, in m/s.
    #[serde(default = "MovingPlatformDef::default_speed")]
    pub speed: f32,
    /// Spin-up time in seconds, and with it how tightly the platform corners:
    /// a corner is rounded over about `speed · spin_up`, and a turnaround
    /// swings about a third of that past its waypoint. Author clearance for it.
    #[serde(default = "MovingPlatformDef::default_spin_up")]
    pub spin_up: f32,
    /// Deck density in kg/m³, which with `half_extents` is the platform's mass
    /// and so the whole of how it meets the world.
    ///
    /// At the default extents the deck is 3.2 m³, so 30 is about 96 kg: a
    /// prop-sized thing a grenade throws several metres per second. Raise it
    /// for a platform that ignores what it runs into — 300 is nearly a tonne,
    /// which pushes with 38 kN and answers a point-blank grenade with 3 cm/s.
    ///
    /// Above 3000 the derived finish starts reading as metal, which is
    /// `PhysicalSurface`'s deliberate doing rather than something to work
    /// around: a deck that dense really is a slab of steel.
    #[serde(default = "MovingPlatformDef::default_density")]
    pub density: f32,
    /// How far the deck tips under a player on its edge, and how fast the ring
    /// that follows dies. Omit for a deck that does not move at all.
    #[serde(default = "MovingPlatformDef::default_suspension")]
    pub suspension: DeckSuspension,
    /// The solid that rides over the middle of its deck.
    #[serde(default)]
    pub carries: Option<PlatonicSolid>,
}

impl MovingPlatformDef {
    pub fn default_half_extents() -> (f32, f32, f32) {
        (2.0, 0.2, 2.0)
    }
    /// Both motion defaults are `SeekMotion`'s own, deliberately rather than
    /// literals here. A second copy of a default is a trap: it looks
    /// authoritative, it is the one a reader reaches for first, and changing
    /// the other has no effect on anything the game spawns.
    pub fn default_speed() -> f32 {
        SeekMotion::default().speed
    }
    pub fn default_looping() -> RouteLoop {
        RouteLoop::Shuttle
    }
    pub fn default_spin_up() -> f32 {
        SeekMotion::default().tau
    }
    pub fn default_suspension() -> DeckSuspension {
        DeckSuspension::PLATFORM_DECK
    }
    pub fn default_density() -> f32 {
        PLATFORM_SURFACE.density
    }

    /// Where the platform starts: its first waypoint.
    fn start(&self) -> Point3<f32> {
        let (x, y, z) = self.waypoints.first().copied().unwrap_or_default();
        Point3::new(x, y, z)
    }

    /// How far over the platform's middle the solid it carries hovers, m.
    fn carried_height(&self) -> f32 {
        self.half_extents.1 + CARRIED_HEIGHT
    }

    /// The solid it carries, where the platform starts.
    fn carried(&self) -> Option<PlatonicSolidDef> {
        let start = self.start();
        self.carries.map(|kind| PlatonicSolidDef {
            pos: (start.x, start.y + self.carried_height(), start.z),
            kind,
        })
    }

    /// The deck's material with this platform's density substituted in.
    ///
    /// Used for the collider *and* the material, so a deck heavy enough to
    /// read as metal looks like what it collides as.
    fn surface(&self) -> PhysicalSurface {
        PhysicalSurface {
            density: self.density,
            ..PLATFORM_SURFACE
        }
    }
}

impl Spawnable for MovingPlatformDef {
    /// The deck's, then those of the solid it carries.
    fn material_count(&self) -> usize {
        DECK_MATERIALS + self.carried().material_count()
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let mut ids = vec![create_box_material_for_style(
            BoxStyle::Warning,
            self.surface(),
            PLATFORM_TEXTURE_SEED,
            ctx.textures,
            ctx.materials,
        )?];
        ids.extend(self.carried().create_materials(ctx)?);
        Ok(ids)
    }

    fn sculpt_looks(&self) {
        let (x, y, z) = self.half_extents;
        box_sculpted(Vector3::new(x, y, z));
        self.carried().sculpt_looks();
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let waypoints: Vec<Vector3<f32>> = self
            .waypoints
            .iter()
            .map(|&(x, y, z)| Vector3::new(x, y, z))
            .collect();
        let (deck, solids) = materials.split_at(DECK_MATERIALS);
        let half_extents = Vector3::new(
            self.half_extents.0,
            self.half_extents.1,
            self.half_extents.2,
        );
        let model = box_model(half_extents, deck[0]);
        let facing = UnitQuaternion::identity();
        let body = PoweredBody {
            at: self.start(),
            facing,
            suspension: self.suspension,
            reach: half_extents,
        };
        let platform = MovingPlatform::new(
            waypoints,
            self.looping,
            SeekMotion {
                speed: self.speed,
                tau: self.spin_up,
            },
        );
        let collider = ColliderDesc::box_shape(half_extents).with_physical_surface(self.surface());

        let platform = body
            .spawn(
                world,
                vec![collider],
                platform,
                Actuator::medium(MOTOR_MAX_ACCEL, MOTOR_TURN_ACCEL),
            )
            .with(Turning {
                turn_rate: TURN_BACK_RATE,
                stiffness: TURN_BACK_STIFFNESS,
                toward: Facing::heading_of(&facing),
            })
            .with(ModelInstance::new(model))
            .with(Renderable)
            .build();
        let mut entities = vec![platform];
        for entity in self.carried().spawn(world, solids) {
            let carried = Carried {
                by: platform,
                height: self.carried_height(),
            };
            let _ = world.write_storage::<Carried>().insert(entity, carried);
            entities.push(entity);
        }
        entities
    }
}

/// What every powered platform is, whatever it looks like: a dynamic body
/// with nothing anchoring it, held upright by its suspension, under a motor
/// that patrols a route. Gravity stays on, so one that loses its motor
/// falls.
pub struct PoweredBody {
    /// Where it starts: its centre of mass, which is its origin.
    pub at: Point3<f32>,
    /// Which way it is turned to start with, about the world's up.
    pub facing: UnitQuaternion<f32>,
    /// How its deck answers a load, and how hard it is to slew.
    pub suspension: DeckSuspension,
    /// Half the box its deck fills, across, through and along: the lever a
    /// load on its edge stands at.
    pub reach: Vector3<f32>,
}

impl PoweredBody {
    /// The platform's entity: its body, built of `colliders` about its
    /// origin, patrolling as `platform` says under `motor`. Its look is the
    /// caller's to add.
    pub fn spawn<'w>(
        &self,
        world: &'w mut World,
        colliders: Vec<ColliderDesc>,
        platform: MovingPlatform,
        motor: Actuator,
    ) -> EntityBuilder<'w> {
        let tuning = self.suspension.tune(&self.reach);
        let body_handle = {
            let mut physics = world.write_resource::<PhysicsResource>();

            // Linear damping is left at zero: the motor already sets the
            // speed, and damping would only fight it. Angular damping is the
            // suspension's, and damps only the wobble. Gravity stays on so an
            // unpowered platform falls.
            let body_desc = RigidBodyDesc::dynamic()
                .position(self.at)
                .rotation(self.facing)
                .gravity_scale(1.0)
                .linear_damping(0.0)
                .angular_damping(tuning.angular_damping);

            let body_handle = physics.world.create_body(body_desc);
            for collider in colliders {
                physics.world.attach_collider(body_handle, collider);
            }

            // Yaw is the axis `KeepUpright` leaves free: what opposes a slew
            // is the motor and the deck's own inertia. Scaling that here rather
            // than constraining it keeps the platform shovable: it still turns,
            // just by as much less as the suspension asks.
            if let Some(body) = physics.world.body_mut(body_handle) {
                body.scale_local_inertia(Vector3::new(1.0, tuning.yaw_inertia_scale, 1.0));
            }

            // Attitude with unlimited authority, soft by as much as the
            // suspension asks for. The deck always ends up level; the
            // compliance is how long it argues about it first.
            let _ = physics
                .world
                .create_constraint(ConstraintKind::KeepUpright {
                    body: body_handle,
                    target_up: UnitVector3::new_normalize(Vector3::y()),
                    compliance: tuning.compliance,
                    max_impulse: f32::INFINITY,
                });

            body_handle
        };

        world
            .create_entity()
            .with(Position(self.at.coords))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation(self.facing))
            .with(RigidBodyComponent(body_handle))
            .with(motor)
            .with(DriveIntent::default())
            .with(BodyMotion::default())
            .with(platform)
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`). None of its own: its boxes
/// are `box_object`'s plain box.
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    Vec::new()
}

#[cfg(test)]
mod tests {
    use specs::{Join, RunNow};

    use super::*;
    use crate::app::world_builder::WorldBuilder;
    use crate::components::MaterialModulation;
    use crate::creature::Collectable;
    use crate::level::loader::parse_level;
    use crate::level_check::build_terrain;
    use crate::lighting::PointLight;
    use crate::objective::{CarriedSystem, Hover, LevelProgress};
    use crate::particles::ParticleEmitter;
    use crate::physics::RigidBodyHandle;
    use crate::platform::MovingPlatformSystem;
    use crate::systems::{LevelRestart, PhysicsSyncSystem};
    use crate::terrain::TerrainWorld;
    use crate::time::Time;

    /// A world a platform and a solid can be spawned into.
    fn world() -> World {
        let mut world = World::new();
        world.register::<Position>();
        world.register::<Velocity>();
        world.register::<Orientation>();
        world.register::<RigidBodyComponent>();
        world.register::<Actuator>();
        world.register::<DriveIntent>();
        world.register::<BodyMotion>();
        world.register::<MovingPlatform>();
        world.register::<Turning>();
        world.register::<ModelInstance>();
        world.register::<Renderable>();
        world.register::<MaterialModulation>();
        world.register::<Collectable>();
        world.register::<PointLight>();
        world.register::<ParticleEmitter>();
        world.register::<Hover>();
        world.register::<Carried>();
        world.insert(PhysicsResource::default());
        world.insert(LevelProgress::default());
        world.insert(LevelRestart::default());
        world
    }

    /// The solid counts as one of the level's, and hovers over the deck from
    /// the start: the first frame that carries it does not move it.
    #[test]
    fn a_platform_spawns_with_the_solid_it_carries_over_its_deck() {
        let def: MovingPlatformDef = ron::from_str(
            "(waypoints: [(3.0, 9.85, 1.0), (3.0, 9.85, 9.0)], \
              half_extents: (1.5, 0.15, 1.5), carries: Some(Cube))",
        )
        .expect("the platform should parse");
        let mut world = world();
        let ids: Vec<MaterialId> = (0..def.material_count() as u32).map(MaterialId).collect();
        let entities = def.spawn(&mut world, &ids);

        assert_eq!(entities.len(), 2);
        assert_eq!(
            world.read_resource::<LevelProgress>().solids_outstanding(),
            1
        );
        let over_the_deck = Vector3::new(3.0, 10.0 + CARRIED_HEIGHT, 1.0);
        for _ in 0..2 {
            let anchors: Vec<Vector3<f32>> = world
                .read_storage::<Hover>()
                .join()
                .map(|hover| hover.anchor)
                .collect();
            assert_eq!(anchors.len(), 1);
            assert!((anchors[0] - over_the_deck).norm() < 1e-4, "{anchors:?}");
            CarriedSystem.run_now(&world);
        }
    }

    const DT: f32 = 1.0 / 60.0;

    /// A deck like the puzzle rooms', patrolling through open air, and what
    /// drives it in play.
    struct Patrol {
        world: World,
        physics: PhysicsSyncSystem,
        deck: RigidBodyHandle,
    }

    /// Physics steps only over some terrain; this is out of the deck's way.
    fn ground_far_below() -> TerrainWorld {
        let level = parse_level(
            r#"Level(
                name: "far below",
                segments: [(
                    name: "main",
                    terrain: Terrain(
                        voxel_size: 1.0,
                        bounds: (min: (-8.0, -8.0, -8.0), max: (8.0, 8.0, 8.0)),
                        base_height: -4.0,
                        features: [],
                    ),
                )],
                placements: [Root(segment: "main")],
                player_spawn: (0.0, 0.0, 0.0),
            )"#,
        )
        .expect("the level parses");
        build_terrain(&level)
    }

    impl Patrol {
        /// Bound for +Z at 3 m/s, for a stop 40 m on.
        fn new() -> Self {
            let def: MovingPlatformDef = ron::from_str(
                "(waypoints: [(0.0, 10.0, 0.0), (0.0, 10.0, 40.0)], \
                  half_extents: (1.5, 0.15, 1.5), speed: 3.0, density: 300.0)",
            )
            .expect("the platform should parse");
            let mut world = WorldBuilder::new()
                .with_default_resources()
                .build()
                .expect("a world with no device attached builds infallibly");
            world.insert(Time::fixed(DT));
            world.insert(ground_far_below());
            let entity = def.spawn(&mut world, &[MaterialId(0)])[0];
            let deck = world
                .read_storage::<RigidBodyComponent>()
                .get(entity)
                .unwrap()
                .0;
            Self {
                world,
                physics: PhysicsSyncSystem::default(),
                deck,
            }
        }

        /// A wall across its way, its face `z` along.
        fn wall(self, z: f32) -> Self {
            {
                let mut physics = self.world.write_resource::<PhysicsResource>();
                let wall =
                    physics
                        .world
                        .create_body(RigidBodyDesc::static_body().position(Point3::new(
                            0.0,
                            10.0,
                            z + 1.0,
                        )));
                physics.world.attach_collider(
                    wall,
                    ColliderDesc::box_shape(Vector3::new(6.0, 3.0, 1.0)).friction(0.8),
                );
            }
            self
        }

        fn run(&mut self, seconds: f32) {
            for _ in 0..(seconds / DT).round() as usize {
                MovingPlatformSystem.run_now(&self.world);
                self.physics.run_now(&self.world);
            }
        }

        /// Turn it where it is, as a blast leaves it.
        fn knock_round(&mut self, degrees: f32) {
            let mut physics = self.world.write_resource::<PhysicsResource>();
            let deck = physics.world.body_mut(self.deck).unwrap();
            deck.set_rotation(UnitQuaternion::from_axis_angle(
                &Vector3::y_axis(),
                degrees.to_radians(),
            ));
        }

        /// How far it is turned from the heading it was built with, degrees.
        fn off_heading(&self) -> f32 {
            let physics = self.world.read_resource::<PhysicsResource>();
            let nose = physics.world.body(self.deck).unwrap().rotation() * Vector3::z();
            nose.x.atan2(nose.z).to_degrees()
        }

        fn z(&self) -> f32 {
            let physics = self.world.read_resource::<PhysicsResource>();
            physics.world.body(self.deck).unwrap().position().z
        }
    }

    #[test]
    fn a_deck_knocked_round_turns_back_to_its_heading_as_it_goes() {
        for knock in [45.0, -80.0, 170.0] {
            let mut patrol = Patrol::new();
            patrol.run(1.0);
            patrol.knock_round(knock);
            patrol.run(0.5);
            let soon = patrol.off_heading();
            assert!(
                soon.abs() > 0.6 * knock.abs(),
                "{knock}: it snaps back, {soon} by 0.5 s"
            );
            patrol.run(8.5);
            let off = patrol.off_heading();
            assert!(off.abs() < 1.0, "{knock}: still {off} off");
        }
    }

    /// Held against a stop by its motor, a corner of it digs in: it must come
    /// square all the same, and stay there.
    #[test]
    fn a_deck_knocked_round_against_a_stop_comes_to_rest_square_to_it() {
        for knock in [10.0, 30.0, 45.0, -45.0, 60.0] {
            let mut patrol = Patrol::new().wall(8.0);
            patrol.run(4.0);
            patrol.knock_round(knock);
            patrol.run(6.0);
            let (off, z) = (patrol.off_heading(), patrol.z());
            eprintln!("{knock}: {off:.2} degrees off at z {z:.2}");
            assert!(off.abs() < 1.0, "{knock}: still {off} off, at {z}");
            assert!((z - 6.5).abs() < 0.1, "{knock}: it rests at {z}");
        }
    }
}
