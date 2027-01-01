//! Projectile-related ECS systems.

use std::sync::Arc;

use nalgebra::{Point3, Vector3};
use specs::{
    Entities, Entity, Join, LazyUpdate, Read, ReadExpect, ReadStorage, System, Write, WriteStorage,
};

use super::belt::GrenadeBelt;
use super::components::{Grenade, Lifetime, Projectile};
use super::config::GrenadeConfig;
use super::detonation::detonating_hit;
use super::held::HeldGrenade;
use super::medium::Medium;
use super::payload::{Outcome, Spot};
use super::spawn::spawn_grenade;
use super::throw::{grenade_launch, look_along};
use crate::camera::FollowTarget;
use crate::character::{CharacterIntent, Throws};
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Rotation,
};
use crate::model::Model;
use crate::systems::PhysicsResource;
use crate::time::Time;
use crate::water::WaterWorld;

/// System that updates entity lifetimes and removes expired entities, with
/// the physics body any of them had.
pub struct LifetimeSystem;

impl<'a> System<'a> for LifetimeSystem {
    type SystemData = (
        Entities<'a>,
        ReadExpect<'a, Time>,
        WriteStorage<'a, Lifetime>,
        ReadStorage<'a, RigidBodyComponent>,
        Write<'a, PhysicsResource>,
    );

    fn run(&mut self, (entities, time, mut lifetimes, bodies, mut physics): Self::SystemData) {
        let delta = time.delta_seconds();

        // Collect entities to delete (can't delete while iterating)
        let mut to_delete = Vec::new();

        for (entity, lifetime) in (&entities, &mut lifetimes).join() {
            lifetime.remaining -= delta;
            if lifetime.remaining <= 0.0 {
                to_delete.push(entity);
            }
        }

        // Delete expired entities. A body left behind would go on being
        // simulated, unseen, for the rest of the level.
        for entity in to_delete {
            if let Some(body) = bodies.get(entity) {
                let _ = physics.world.remove_body(body.0);
            }
            let _ = entities.delete(entity);
        }
    }
}

/// Resource to store the grenade models for spawning.
#[derive(Default)]
pub struct GrenadeModelResource {
    /// A grenade at the size it flies.
    pub model: Option<Arc<Model>>,
    /// A belt: a part for each place's grenade, then the strap.
    pub belt: Option<Arc<Model>>,
}

/// System that throws grenades for any character with `Throws` asking to, out
/// of those on its `GrenadeBelt`, which it also refills.
///
/// The click commits to a throw and takes a grenade from the belt into the
/// hand; with none left it does nothing. The grenade flies once the arm has
/// wound up (`GrenadeConfig::release_delay`), from where the thrower is then,
/// along where it is then aiming: the intent's aim if it has one, where the
/// camera looks if the camera follows it, its own facing if not.
pub struct GrenadeSpawnSystem;

impl<'a> System<'a> for GrenadeSpawnSystem {
    #[allow(clippy::type_complexity)]
    type SystemData = (
        Entities<'a>,
        ReadExpect<'a, GrenadeConfig>,
        ReadExpect<'a, Time>,
        Write<'a, PhysicsResource>,
        Read<'a, GrenadeModelResource>,
        ReadStorage<'a, CharacterIntent>,
        ReadStorage<'a, Rotation>,
        ReadStorage<'a, FollowTarget>,
        WriteStorage<'a, Throws>,
        WriteStorage<'a, GrenadeBelt>,
        WriteStorage<'a, Position>,
        WriteStorage<'a, Orientation>,
        WriteStorage<'a, ModelInstance>,
        WriteStorage<'a, Renderable>,
        WriteStorage<'a, HeldGrenade>,
        Read<'a, LazyUpdate>,
    );

    fn run(&mut self, data: Self::SystemData) {
        let (
            entities,
            config,
            time,
            mut physics,
            grenade_model,
            intents,
            rotations,
            follow_targets,
            mut throws,
            mut belts,
            mut positions,
            mut orientations,
            mut models,
            mut renderables,
            mut held,
            lazy,
        ) = data;

        let Some(model) = grenade_model.model.clone() else {
            return;
        };
        let world_gravity = physics.world.config().gravity;
        // Yaw and pitch a thrower aims along. orbit_angle is where the camera
        // sits, so the look direction is opposite it.
        let aim_of = |thrower: Entity, intent: &CharacterIntent, yaw: f32| {
            if let Some(aim) = intent.aim {
                return look_along(aim);
            }
            follow_targets
                .join()
                .find(|follow| follow.target == thrower)
                .map_or((yaw, 0.0), |follow| {
                    (follow.orbit_angle + std::f32::consts::PI, follow.pitch)
                })
        };

        let mut new_props = Vec::new();
        let mut releases = Vec::new();
        for (thrower, intent, position, rotation, throws, belt) in (
            &entities,
            &intents,
            &positions,
            &rotations,
            &mut throws,
            &mut belts,
        )
            .join()
        {
            belt.refill(time.delta_seconds(), &config);
            let (look_angle, camera_pitch) = aim_of(thrower, intent, rotation.0);
            // throw_grenade is resolved by PlayerControlSystem — only true
            // when the throw action was not consumed by a grab-throw.
            let commit = intent.throw_grenade && belt.take(&config);
            let aim = commit.then(|| Vector3::new(look_angle.sin(), 0.0, look_angle.cos()));
            let released = throws.advance(time.delta_seconds(), aim, config.release_delay);

            if commit {
                if let Some(stroke) = throws.strokes().last().filter(|s| s.elapsed == 0.0) {
                    new_props.push((thrower, stroke.id, stroke.hand, position.0));
                }
            }
            for stroke in released {
                releases.push((thrower, stroke.id, position.0, look_angle, camera_pitch));
            }
        }

        for (thrower, stroke, hand, at) in new_props {
            let prop = entities.create();
            let _ = positions.insert(prop, Position(at));
            let _ = orientations.insert(prop, Orientation::default());
            let _ = models.insert(prop, ModelInstance::new(model.clone()));
            let _ = renderables.insert(prop, Renderable);
            let _ = held.insert(
                prop,
                HeldGrenade {
                    thrower,
                    stroke,
                    hand,
                },
            );
        }

        for (thrower, stroke, at, look_angle, camera_pitch) in releases {
            for (prop, held) in (&entities, &held).join() {
                if held.thrower == thrower && held.stroke == stroke {
                    let _ = entities.delete(prop);
                }
            }
            // The one statement of what a grenade throw is, shared with the
            // aiming cursor so the two cannot drift apart.
            let launch = grenade_launch(
                &config,
                Point3::from(at),
                look_angle,
                camera_pitch,
                world_gravity,
            );
            spawn_grenade(
                lazy.create_entity(&entities),
                &mut physics.world,
                &config,
                model.clone(),
                launch.origin,
                launch.velocity,
            );
        }
    }
}

/// System that burns grenade fuses, finds the grenades that are spent, and
/// begins what comes of each: what its payload answers to what it is in.
///
/// A grenade is spent in one of two ways. The fuse always fires, so a grenade
/// that comes to rest still goes off. Impact detonation fires early, once
/// armed, on a hit that changes the grenade's speed by
/// `detonation_impact_speed` ([`detonating_hit`]), which is what makes a direct
/// throw explode on contact while a glancing bounce off a menhir merely
/// bounces.
///
/// A spent grenade is no longer one, and has no body, but is there to be seen
/// until the next frame shows what came of it.
pub struct ProjectileDetonationSystem;

/// A grenade that has gone off.
struct Spent {
    /// The grenade.
    entity: Entity,
    /// Where it goes off.
    spot: Spot,
    /// What comes of it.
    outcome: Outcome,
}

impl<'a> System<'a> for ProjectileDetonationSystem {
    type SystemData = (
        Entities<'a>,
        Write<'a, PhysicsResource>,
        ReadExpect<'a, Time>,
        Option<Read<'a, WaterWorld>>,
        ReadStorage<'a, Projectile>,
        WriteStorage<'a, Grenade>,
        ReadStorage<'a, RigidBodyComponent>,
        Read<'a, LazyUpdate>,
    );

    fn run(&mut self, data: Self::SystemData) {
        let (entities, mut physics, time, water, projectiles, mut grenades, bodies, lazy) = data;
        let delta = time.delta_seconds();

        let mut spent = Vec::new();

        for (entity, _, grenade, body) in (&entities, &projectiles, &mut grenades, &bodies).join() {
            grenade.tick(delta);

            let Some(rigid_body) = physics.world.body(body.0) else {
                continue;
            };
            let middle = rigid_body.position();

            let struck = if grenade.fuse_expired() {
                Some(middle)
            } else if grenade.is_armed() {
                detonating_hit(&physics.world, body.0, grenade.detonation_impact_speed)
                    .map(|hit| hit.point)
            } else {
                None
            };
            if let Some(struck) = struck {
                let medium = Medium::at(middle, water.as_ref().map(|water| water.query()));
                spent.push(Spent {
                    entity,
                    spot: Spot { middle, struck },
                    outcome: grenade.payload.outcome(medium),
                });
            }
        }

        for Spent {
            entity,
            spot,
            outcome,
        } in spent
        {
            outcome.begin(lazy.create_entity(&entities), spot);

            if let Some(body) = bodies.get(entity) {
                let _ = physics.world.remove_body(body.0);
            }

            // What comes of it is first seen next frame, when its own system
            // meets it, so the grenade is drawn for one frame more: taken away
            // now, neither would be. `LifetimeSystem` takes it then.
            lazy.remove::<Grenade>(entity);
            lazy.remove::<RigidBodyComponent>(entity);
            lazy.insert(entity, Lifetime::new(0.0));
        }
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Point3;
    use specs::{Builder, RunNow, World, WorldExt};

    use super::*;
    use crate::components::Velocity;
    use crate::physics::{ColliderDesc, RigidBodyDesc};

    /// Frames a second the throwing tests run at.
    const FRAME_RATE: f32 = 60.0;

    /// A belt of four grenades, one back every 5 s.
    fn config() -> GrenadeConfig {
        GrenadeConfig {
            belt_size: 4,
            refill_seconds: 5.0,
            ..GrenadeConfig::default()
        }
    }

    /// A world with a character in it who asks to throw every frame.
    fn world_with_a_thrower() -> (World, Entity) {
        let mut world = World::new();
        System::setup(&mut GrenadeSpawnSystem, &mut world);
        world.register::<Grenade>();
        world.register::<Projectile>();
        world.register::<Lifetime>();
        world.register::<RigidBodyComponent>();
        world.register::<Velocity>();
        world.insert(Time::fixed(1.0 / FRAME_RATE));
        world.insert(config());
        world.insert(GrenadeModelResource {
            model: Some(Arc::new(Model::single_level(Vec::new()))),
            belt: None,
        });
        let thrower = world
            .create_entity()
            .with(CharacterIntent {
                throw_grenade: true,
                ..Default::default()
            })
            .with(Position(Vector3::zeros()))
            .with(Rotation(0.0))
            .with(Throws::default())
            .with(GrenadeBelt::default())
            .build();
        (world, thrower)
    }

    /// Run the throwing for `seconds`, and count the grenades thrown since
    /// the world began.
    fn thrown_after(world: &mut World, seconds: f32) -> usize {
        for _ in 0..(seconds * FRAME_RATE).round() as usize {
            GrenadeSpawnSystem.run_now(world);
            world.maintain();
        }
        world.read_storage::<Grenade>().join().count()
    }

    /// However fast the clicks come, the belt's grenades are thrown and then
    /// only those that come back.
    #[test]
    fn throwing_without_pause_empties_the_belt_and_then_throws_what_comes_back() {
        let (mut world, _) = world_with_a_thrower();
        assert_eq!(thrown_after(&mut world, 1.0), 4);
        assert_eq!(thrown_after(&mut world, 3.5), 4);
        assert_eq!(thrown_after(&mut world, 1.0), 5);
        assert_eq!(thrown_after(&mut world, 4.0), 5);
        assert_eq!(thrown_after(&mut world, 1.0), 6);
    }

    /// A click with nothing on the belt puts nothing in the hand and swings
    /// no arm.
    #[test]
    fn a_click_with_an_empty_belt_does_nothing() {
        let (mut world, thrower) = world_with_a_thrower();
        thrown_after(&mut world, 1.0);
        GrenadeSpawnSystem.run_now(&world);
        world.maintain();
        assert_eq!(world.read_storage::<HeldGrenade>().join().count(), 0);
        let throws = world.read_storage::<Throws>();
        assert_eq!(throws.get(thrower).unwrap().this_frame().count(), 0);
    }

    /// An entity that outlives its lifetime takes its physics body with it.
    #[test]
    fn an_expired_entity_takes_its_body_with_it() {
        let mut world = World::new();
        world.register::<Lifetime>();
        world.register::<RigidBodyComponent>();
        world.insert(Time::fixed(0.1));
        world.insert(PhysicsResource::default());
        let body = {
            let mut physics = world.write_resource::<PhysicsResource>();
            let body = physics
                .world
                .create_body(RigidBodyDesc::dynamic().position(Point3::origin()));
            physics
                .world
                .attach_collider(body, ColliderDesc::sphere(0.1).density(1000.0));
            body
        };
        world
            .create_entity()
            .with(Lifetime::new(0.05))
            .with(RigidBodyComponent(body))
            .build();

        LifetimeSystem.run_now(&world);
        world.maintain();

        assert!(world
            .read_resource::<PhysicsResource>()
            .world
            .body(body)
            .is_none());
    }
}
