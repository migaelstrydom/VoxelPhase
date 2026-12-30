//! Blows on the player's own body in a stepped world: landings and blasts.

use nalgebra::{Point3, Vector3};
use specs::{Builder, RunNow, World, WorldExt};

use super::{worst_blow, Band, Blow, Death, Harm, HarmConfig, HarmSystem};
use crate::app::spawners::create_player_body;
use crate::character::{CharacterState, LocomotionConfig};
use crate::components::RigidBodyComponent;
use crate::damage::Dead;
use crate::debug::{DebugLines, DebugLog};
use crate::explosion::Explosion;
use crate::physics::bench_harness::geometry::FlatQuadGeometry;
use crate::physics::drive::{Allowance, DriveCommand};
use crate::physics::{
    Atmosphere, ColliderDesc, PhysicsConfig, PhysicsImpulse, PhysicsWorld, RigidBodyDesc,
    RigidBodyHandle, SequentialStepper, Shove, Stepper,
};
use crate::projectile::{create_grenade_body, Grenade, GrenadeConfig};
use crate::systems::{LevelRestart, PhysicsResource};
use crate::time::Time;

const FRAME_DT: f32 = 1.0 / 60.0;

/// Flat ground in vacuum, the player's body on it, stepped as the game steps.
struct Yard {
    world: PhysicsWorld,
    stepper: SequentialStepper,
    ground: FlatQuadGeometry,
    debug: DebugLines,
    body: RigidBodyHandle,
    config: HarmConfig,
}

impl Yard {
    /// The player's body standing with its feet `height` m off the ground,
    /// clear of the ground quad's diagonal (x = z).
    fn new(height: f32) -> Self {
        let mut config = PhysicsConfig::default();
        config.atmosphere = Atmosphere::VACUUM;
        let mut world = PhysicsWorld::new(config);
        let locomotion = LocomotionConfig::player();
        let centre = Point3::new(3.0, locomotion.collider_half_height + height, 1.0);
        let (body, _) = create_player_body(&mut world, centre, &locomotion);
        world.wake_body(body);
        Self {
            world,
            stepper: SequentialStepper::new(1.0 / 240.0, 12),
            ground: FlatQuadGeometry::new(50.0),
            debug: DebugLines::default(),
            body,
            config: HarmConfig::default(),
        }
    }

    fn step(&mut self, impulses: &[PhysicsImpulse]) {
        self.stepper.step(
            &mut self.world,
            FRAME_DT,
            &self.ground,
            impulses,
            &[],
            &mut self.debug,
        );
    }

    /// Step until the body is struck, at most `seconds`: the worst blow of
    /// that step, read as it would be `in_control` or not.
    fn first_blow(&mut self, seconds: f32, in_control: bool) -> Option<Blow> {
        for _ in 0..(seconds / FRAME_DT) as usize {
            self.step(&[]);
            let blow = worst_blow(&self.world, self.body, in_control, &[], &self.config);
            if blow.is_some() {
                return blow;
            }
        }
        None
    }
}

/// The drop from which a body lands at `speed`, m.
fn drop_for(speed: f32) -> f32 {
    speed * speed / (2.0 * 9.81)
}

/// Upright, the body lands on its feet and is braced: a full jump's
/// landing is light, a drop past what the legs take knocks it down.
#[test]
fn the_player_lands_a_jump_on_its_feet_and_a_long_drop_knocks_it_down() {
    let mut jump = Yard::new(drop_for(7.0));
    let blow = jump.first_blow(2.0, true).expect("the landing");
    assert!(blow.braced);
    assert!(
        (blow.delta_v - 7.0).abs() < 0.2,
        "landed at {}",
        blow.delta_v
    );
    assert_eq!(blow.band(&jump.config), Band::Light);

    let mut drop = Yard::new(drop_for(12.0));
    let blow = drop.first_blow(3.0, true).expect("the landing");
    assert_eq!(blow.band(&drop.config), Band::Heavy, "{blow:?}");
}

/// The same jump's landing, limp, knocks the body down.
#[test]
fn a_limp_body_is_knocked_down_by_a_jumps_landing() {
    let mut yard = Yard::new(drop_for(7.0));
    let blow = yard.first_blow(2.0, false).expect("the landing");
    assert!(!blow.braced);
    assert_eq!(blow.band(&yard.config), Band::Heavy);
}

/// Jumping up against a roof is a bump, on land and out of the water, however
/// near over the head it is: the body meets it at a jump's speed, though it
/// stood still the frame before.
#[test]
fn a_body_is_not_knocked_down_by_its_own_jump() {
    let player = LocomotionConfig::player();
    for jump in [player.jump_speed, player.swim.jump_speed] {
        for gap in [0.0, 0.02, 0.05, 0.3, 1.0] {
            let mut yard = Yard::new(0.0);
            let roof = Point3::new(3.0, 2.0 * player.collider_half_height + gap + 0.5, 1.0);
            let roof = RigidBodyDesc::static_body().position(roof);
            let roof = yard.world.create_body(roof);
            let slab = ColliderDesc::box_shape(Vector3::new(2.0, 0.5, 2.0));
            yard.world.attach_collider(roof, slab);
            let mut command = DriveCommand::support(Vector3::zeros(), Vector3::zeros(), 1.0, 1.0);
            command.allowance.budget = Some(Allowance::character(1.0, 1.0, jump));
            command.allowance.verbs.jump_speed = Some(jump);
            yard.step(&[]);
            assert!(yard.world.set_body_drive(yard.body, &command));
            let blow = yard.first_blow(1.0, true).expect("the bump");
            assert_eq!(blow.band(&yard.config), Band::Light, "{gap} m: {blow:?}");
            assert!(blow.braced);
        }
    }
}

/// A grenade's blast knocks the body down close in (to 2.75 m), however
/// close, and only shoves it out to the edge of its reach (5 m). Within
/// about 1.4 m its shove is as sudden as a deadly hit: it kills only by
/// what it throws the body into.
#[test]
fn a_blast_knocks_down_close_and_shoves_at_its_edge() {
    for (distance, band) in [(1.0, Band::Heavy), (2.5, Band::Heavy), (4.0, Band::Light)] {
        let mut yard = Yard::new(0.0);
        yard.step(&[]);
        let centre = yard.world.body(yard.body).unwrap().position();
        let blast = Explosion::new(centre - Vector3::x() * distance).physics_impulse();
        yard.step(&[blast]);
        let blow =
            worst_blow(&yard.world, yard.body, true, &[], &yard.config).expect("the blast's shove");
        if distance < 1.4 {
            assert!(
                blow.sudden(&yard.config) >= yard.config.deadly,
                "{distance} m: {:.1} m/s",
                blow.delta_v
            );
        }
        assert_eq!(
            blow.band(&yard.config),
            band,
            "{distance} m: {:.1} m/s",
            blow.delta_v
        );
    }
}

/// Thrown by a blast into a wall behind it, the body is killed, whether it
/// stood against the wall or a little off it: knocked down by the blast, it
/// braces for the wall no more in the blast's own frame than in the next.
#[test]
fn a_blast_kills_against_a_wall_however_near_the_wall_is() {
    let radius = LocomotionConfig::player().collider_radius;
    for distance in [1.0, 1.5] {
        for gap in [0.0, 0.02, 0.05, 0.1, 0.15, 0.3] {
            let mut yard = Yard::new(0.0);
            let centre = yard.world.body(yard.body).unwrap().position();
            let wall = centre + Vector3::x() * (radius + gap + 0.5);
            let wall = RigidBodyDesc::static_body().position(wall);
            let wall = yard.world.create_body(wall);
            let slab = ColliderDesc::box_shape(Vector3::new(0.5, 3.0, 3.0));
            yard.world.attach_collider(wall, slab);
            yard.step(&[]);
            let blast = [Explosion::new(centre - Vector3::x() * distance).physics_impulse()];
            let mut in_control = true;
            let mut worst = Band::Light;
            for frame in 0..30 {
                yard.step(&blast[..usize::from(frame == 0)]);
                let blow = worst_blow(&yard.world, yard.body, in_control, &[], &yard.config);
                let band = blow.map_or(Band::Light, |blow| blow.band(&yard.config));
                in_control &= !band.knocks_down();
                worst = worst.max(band);
            }
            assert_eq!(
                worst,
                Band::Deadly,
                "a blast {distance} m off, the wall {gap} m behind"
            );
        }
    }
}

/// What a body whose harm ends in `death` comes to, `seconds` after it is
/// dropped from where it lands at `speed`, judged by `HarmSystem` as it is
/// in the game: whether the room restarted, and how long its corpse
/// lingers if it died. It is no character, so it cannot brace.
fn dropped_and_judged(death: Death, speed: f32, seconds: f32) -> (bool, Option<Option<f32>>) {
    let Yard {
        world: physics,
        mut stepper,
        ground,
        mut debug,
        body,
        ..
    } = Yard::new(drop_for(speed));
    let mut world = World::new();
    world.register::<Harm>();
    world.register::<Dead>();
    world.register::<Grenade>();
    world.register::<RigidBodyComponent>();
    world.register::<CharacterState>();
    world.insert(Time::fixed(FRAME_DT));
    world.insert(LevelRestart::default());
    world.insert(DebugLog::default());
    world.insert(PhysicsResource::new(
        physics,
        Box::new(SequentialStepper::new(1.0 / 240.0, 12)),
    ));
    let entity = world
        .create_entity()
        .with(Harm {
            death,
            ..Harm::default()
        })
        .with(RigidBodyComponent(body))
        .build();

    for _ in 0..(seconds / FRAME_DT) as usize {
        let mut physics = world.write_resource::<PhysicsResource>();
        stepper.step(&mut physics.world, FRAME_DT, &ground, &[], &[], &mut debug);
        drop(physics);
        HarmSystem.run_now(&world);
    }
    let restarted = world.read_resource::<LevelRestart>().requested;
    let lingers = world
        .read_storage::<Dead>()
        .get(entity)
        .map(|dead| dead.lingers);
    (restarted, lingers)
}

/// A deadly landing restarts the room for the player, a beat later; a
/// creature's body instead dies where it lies, to be cleared away later.
#[test]
fn a_deadly_blow_restarts_the_player_s_room_and_kills_a_creature() {
    let deadly = 2.0 * HarmConfig::default().deadly;
    assert_eq!(
        dropped_and_judged(Death::RestartsRoom, deadly, 3.0),
        (true, None)
    );
    let creature = Death::Dies { lingers: 6.0 };
    assert_eq!(
        dropped_and_judged(creature, deadly, 3.0),
        (false, Some(Some(6.0)))
    );
}

/// A heavy landing kills nothing: the creature is knocked down, and lives.
#[test]
fn a_heavy_blow_kills_no_creature() {
    let heavy = 0.5 * (HarmConfig::default().heavy + HarmConfig::default().deadly);
    let creature = Death::Dies { lingers: 6.0 };
    assert_eq!(dropped_and_judged(creature, heavy, 3.0), (false, None));
}

/// A blast is judged by how near it goes off, not by how it moves the body:
/// a heavy one that hardly stirs is killed by a grenade against it, knocked
/// down by one a little off, and left standing by one further away. One that
/// says nothing of blasts, the player's, is never killed by one.
#[test]
fn a_blast_kills_a_heavy_body_by_how_near_it_goes_off() {
    let band = |away: f32, config: HarmConfig| {
        let mut yard = Yard::new(0.02);
        let at = yard.world.body(yard.body).unwrap().position() + Vector3::x() * 20.0;
        let radius = 0.5;
        let heavy = yard
            .world
            .create_body(RigidBodyDesc::dynamic().position(at));
        yard.world
            .attach_collider(heavy, ColliderDesc::sphere(radius).density(2000.0));
        let blast = Explosion::new(at + Vector3::x() * (radius + away));
        yard.step(&[blast.physics_impulse()]);
        let blow = worst_blow(&yard.world, heavy, true, &[], &config).unwrap();
        assert!(blow.sudden(&config) < config.heavy, "{blow:?}");
        blow.band(&config)
    };
    let creature = HarmConfig::default().blasted_within(0.5, 2.0);
    assert_eq!(band(0.1, creature), Band::Deadly);
    assert_eq!(band(1.0, creature), Band::Heavy);
    assert_eq!(band(2.5, creature), Band::Light);
    assert_eq!(band(0.1, HarmConfig::default()), Band::Light);
}

/// A light body is not hurt by what it throws itself at: the same stop, had
/// it struck nothing, would kill it.
#[test]
fn a_striker_is_not_harmed_by_its_own_blow() {
    let blow = |strikes: bool| {
        let mut yard = Yard::new(0.02);
        let from = yard.world.body(yard.body).unwrap().position() + Vector3::x() * 0.8;
        let striker = yard.world.create_body(
            RigidBodyDesc::dynamic()
                .position(from)
                .linear_velocity(Vector3::x() * -14.0),
        );
        yard.world
            .attach_collider(striker, ColliderDesc::sphere(0.25).density(250.0));
        for _ in 0..20 {
            yard.step(&[]);
            if !yard
                .world
                .hits_on(yard.body)
                .any(|hit| hit.involves(striker))
            {
                continue;
            }
            if strikes {
                yard.world.strike(Shove {
                    body: yard.body,
                    impulse: Vector3::zeros(),
                    point: from,
                    completes: 0.0,
                    by: Some(striker),
                    judged_at_most: 6.0,
                    pressure: 0.0,
                });
            }
            return worst_blow(&yard.world, striker, false, &[], &yard.config)
                .map(|blow| blow.band(&yard.config));
        }
        panic!("the striker never arrived");
    };
    assert_eq!(blow(false), Some(Band::Deadly));
    assert_eq!(blow(true), None);
}

/// A grenade thrown into a body as heavy as itself knocks it down and does
/// not kill it, where the same blow from anything else does.
#[test]
fn a_grenade_does_not_kill_by_landing_on_a_body() {
    let band = |is_grenade: bool| {
        let mut yard = Yard::new(0.02);
        let from = yard.world.body(yard.body).unwrap().position() + Vector3::x() * 0.8;
        let velocity = Vector3::x() * -20.0;
        let grenade =
            create_grenade_body(&mut yard.world, &GrenadeConfig::default(), from, velocity);
        let thrown = [grenade];
        for _ in 0..20 {
            yard.step(&[]);
            if yard
                .world
                .hits_on(yard.body)
                .any(|hit| hit.involves(grenade))
            {
                let blow = worst_blow(
                    &yard.world,
                    yard.body,
                    true,
                    if is_grenade { &thrown } else { &[] },
                    &yard.config,
                );
                return blow.unwrap().band(&yard.config);
            }
        }
        panic!("the grenade never arrived");
    };
    assert_eq!(band(false), Band::Deadly);
    assert_eq!(band(true), Band::Heavy);
}

/// Running headlong into a striker's lunge is part of its strike, and is
/// judged as what that is meant to be; the same collision with a body that
/// struck nothing kills.
#[test]
fn a_collision_that_is_part_of_a_strike_is_judged_as_the_strike() {
    let band = |strikes: bool| {
        let mut yard = Yard::new(0.02);
        let centre = yard.world.body(yard.body).unwrap().position();
        let ram = yard.world.create_body(
            RigidBodyDesc::dynamic()
                .position(centre + Vector3::x() * 0.7)
                .linear_velocity(Vector3::x() * -14.0),
        );
        yard.world
            .attach_collider(ram, ColliderDesc::sphere(0.3).density(4000.0));
        for _ in 0..20 {
            yard.step(&[]);
            if !yard.world.hits_on(yard.body).any(|hit| hit.involves(ram)) {
                continue;
            }
            if strikes {
                yard.world.strike(Shove {
                    body: yard.body,
                    impulse: Vector3::zeros(),
                    point: centre,
                    completes: 10.0,
                    by: Some(ram),
                    judged_at_most: 6.0,
                    pressure: 0.0,
                });
            }
            let blow = worst_blow(&yard.world, yard.body, true, &[], &yard.config);
            return blow.unwrap().band(&yard.config);
        }
        panic!("the ram never arrived");
    };
    assert_eq!(band(false), Band::Deadly);
    assert_eq!(band(true), Band::Heavy);
}
