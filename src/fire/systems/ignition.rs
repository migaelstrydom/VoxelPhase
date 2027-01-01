//! What a blast sets alight.

use specs::{Entities, Join, ReadStorage, System, WriteStorage};

use crate::components::Position;
use crate::explosion::Explosion;
use crate::fire::components::{Flammable, OnFire};

/// Ignites what is flammable within an explosion's blast radius.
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
        WriteStorage<'a, OnFire>,
    );

    fn run(
        &mut self,
        (entities, explosions, flammables, positions, mut on_fires): Self::SystemData,
    ) {
        for blast in (&explosions).join() {
            let caught: Vec<_> = (&entities, &flammables, &positions, !&on_fires)
                .join()
                .filter(|(_, _, at, _)| (at.0 - blast.center.coords).norm() < blast.blast_radius)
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
    use nalgebra::{Point3, Vector3};
    use specs::{Builder, RunNow, World, WorldExt};

    use super::*;

    #[test]
    fn a_blast_lights_only_what_is_flammable_and_near() {
        let mut world = World::new();
        world.register::<Explosion>();
        world.register::<Flammable>();
        world.register::<Position>();
        world.register::<OnFire>();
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
}
