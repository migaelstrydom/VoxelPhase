//! A solid carried in the open on a body, as over a moving platform's deck:
//! it goes where the body goes, and is taken off it by touch like any other.
//!
//! ```text
//!   the body there ──▶ the solid's Hover anchor follows it, so far over it
//!   the body gone ───▶ LevelRestart: only a fall out of the world takes one
//!                      away, and nobody can reach the solid there
//! ```

use nalgebra::Vector3;
use specs::{
    Component, DenseVecStorage, Entities, Entity, Join, ReadStorage, System, Write, WriteStorage,
};

use crate::components::Position;
use crate::systems::LevelRestart;

use super::hover::Hover;

/// Worn by a collectable that rides on a body.
#[derive(Component, Clone, Copy, Debug)]
#[storage(DenseVecStorage)]
pub struct Carried {
    /// What it rides on.
    pub by: Entity,
    /// How far over that body's middle it hovers, m.
    pub height: f32,
}

/// Carries every such collectable along with its body. Runs once the bodies
/// have moved and those out of the world are gone, and before the hovers are
/// posed.
pub struct CarriedSystem;

impl<'a> System<'a> for CarriedSystem {
    type SystemData = (
        Entities<'a>,
        ReadStorage<'a, Position>,
        ReadStorage<'a, Carried>,
        WriteStorage<'a, Hover>,
        Write<'a, LevelRestart>,
    );

    fn run(&mut self, (entities, positions, carried, mut hovers, mut restart): Self::SystemData) {
        for (carried, hover) in (&carried, &mut hovers).join() {
            let carrier = positions
                .get(carried.by)
                .filter(|_| entities.is_alive(carried.by));
            match carrier {
                Some(position) => hover.anchor = position.0 + Vector3::y() * carried.height,
                None => restart.requested = true,
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::UnitQuaternion;
    use specs::{Builder, RunNow, World, WorldExt};

    use super::*;

    /// A solid carried 1.5 m over the middle of a body, and the body.
    fn scene() -> (World, Entity, Entity) {
        let mut world = World::new();
        world.register::<Position>();
        world.register::<Carried>();
        world.register::<Hover>();
        world.insert(LevelRestart::default());
        let body = world
            .create_entity()
            .with(Position(Vector3::zeros()))
            .build();
        let solid = world
            .create_entity()
            .with(Hover::new(
                Vector3::zeros(),
                UnitQuaternion::identity(),
                0.0,
            ))
            .with(Carried {
                by: body,
                height: 1.5,
            })
            .build();
        (world, body, solid)
    }

    #[test]
    fn it_hovers_over_the_body_wherever_that_goes() {
        let (world, body, solid) = scene();
        for there in [Vector3::zeros(), Vector3::new(4.0, 2.0, -7.0)] {
            world.write_storage::<Position>().get_mut(body).unwrap().0 = there;
            CarriedSystem.run_now(&world);
            let anchor = world.read_storage::<Hover>().get(solid).unwrap().anchor;
            assert_eq!(anchor, there + Vector3::new(0.0, 1.5, 0.0));
        }
        assert!(!world.read_resource::<LevelRestart>().requested);
    }

    #[test]
    fn a_body_lost_with_its_solid_takes_the_level_with_it() {
        let (mut world, body, solid) = scene();
        world.delete_entity(body).unwrap();
        CarriedSystem.run_now(&world);
        assert!(world.read_resource::<LevelRestart>().requested);

        world.write_resource::<LevelRestart>().requested = false;
        world.delete_entity(solid).unwrap();
        CarriedSystem.run_now(&world);
        assert!(!world.read_resource::<LevelRestart>().requested, "taken");
    }
}
