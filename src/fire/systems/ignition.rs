//! What a blast sets alight.

use nalgebra::Point3;
use specs::{Entities, Join, LendJoin, Read, ReadStorage, System, WriteStorage};

use crate::components::{Position, RigidBodyComponent};
use crate::explosion::Explosion;
use crate::fire::components::{Flammable, OnFire};
use crate::systems::PhysicsResource;

/// Ignites what is flammable with any part of it within an explosion's blast
/// radius: a long bridge catches at the end the blast is by.
///
/// Runs after `ExplosionSystem`, which marks explosions as processed; they
/// are deleted at the frame's end, and are still here to read.
pub struct FireIgnitionSystem;

impl<'a> System<'a> for FireIgnitionSystem {
    type SystemData = (
        Entities<'a>,
        ReadStorage<'a, Explosion>,
        ReadStorage<'a, Flammable>,
        ReadStorage<'a, Position>,
        Option<Read<'a, PhysicsResource>>,
        ReadStorage<'a, RigidBodyComponent>,
        WriteStorage<'a, OnFire>,
    );

    fn run(
        &mut self,
        (entities, explosions, flammables, positions, physics, bodies, mut on_fires): Self::SystemData,
    ) {
        // What has no body, as a rooted shrub has none, is as near as its middle.
        let off = |at: &Position, body: Option<&RigidBodyComponent>, from: &Point3<f32>| {
            let of_body = physics
                .as_ref()
                .zip(body)
                .and_then(|(physics, body)| physics.world.nearest_collider(body.0, from));
            of_body.map_or_else(|| (at.0 - from.coords).norm(), |(_, off)| off)
        };
        for blast in (&explosions).join() {
            let unlit = (
                &entities,
                &flammables,
                &positions,
                (&bodies).maybe(),
                !&on_fires,
            );
            let caught: Vec<_> = unlit
                .join()
                .filter(|(_, _, at, body, _)| off(at, *body, &blast.center) < blast.blast_radius)
                .map(|(entity, ..)| entity)
                .collect();
            for entity in caught {
                let _ = on_fires.insert(entity, OnFire::Caught { from: blast.center });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector3;
    use specs::{Builder, RunNow, World, WorldExt};

    use super::*;
    use crate::physics::{ColliderDesc, RigidBodyDesc};

    #[test]
    fn a_blast_lights_only_what_is_flammable_and_near() {
        let mut world = World::new();
        world.register::<Explosion>();
        world.register::<Flammable>();
        world.register::<Position>();
        world.register::<OnFire>();
        world.register::<RigidBodyComponent>();
        world
            .create_entity()
            .with(Explosion::new(Point3::origin()))
            .build();
        let mut stand = |x: f32, flammable: bool| {
            let mut entity = world
                .create_entity()
                .with(Position(Vector3::new(x, 0.0, 0.0)));
            if flammable {
                entity = entity.with(Flammable);
            }
            entity.build()
        };
        let (near, stone, far) = (stand(2.0, true), stand(2.0, false), stand(50.0, true));
        FireIgnitionSystem.run_now(&world);
        let alight = world.read_storage::<OnFire>();
        assert!(alight.contains(near));
        assert!(!alight.contains(stone));
        assert!(!alight.contains(far));
    }

    /// Its middle is 9 m from the blast, and its near end 1 m.
    #[test]
    fn a_blast_lights_a_long_thing_at_its_end() {
        let mut world = World::new();
        world.register::<Explosion>();
        world.register::<Flammable>();
        world.register::<Position>();
        world.register::<OnFire>();
        world.register::<RigidBodyComponent>();
        let mut physics = PhysicsResource::default();
        let middle = Point3::new(9.0, 0.0, 0.0);
        let body = physics
            .world
            .create_body(RigidBodyDesc::dynamic().position(middle));
        let beam = ColliderDesc::box_shape(Vector3::new(8.0, 0.2, 0.2));
        physics.world.attach_collider(body, beam);
        world.insert(physics);
        world
            .create_entity()
            .with(Explosion::new(Point3::origin()))
            .build();
        let beam = world
            .create_entity()
            .with(Position(middle.coords))
            .with(RigidBodyComponent(body))
            .with(Flammable)
            .build();
        FireIgnitionSystem.run_now(&world);
        assert!(world.read_storage::<OnFire>().contains(beam));
    }
}
