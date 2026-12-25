//! Keeps hung bodies on their hooks.

use specs::{Entities, Join, ReadStorage, System, Write, WriteStorage};

use super::component::Hanging;
use crate::components::RigidBodyComponent;
use crate::systems::PhysicsResource;

/// Moves each hung body's joint with its hook, and lets the body go once the
/// hook has given way.
///
/// Runs after the fracture system, which may take the hook off its body.
pub struct HangSystem;

impl<'a> System<'a> for HangSystem {
    type SystemData = (
        Entities<'a>,
        Write<'a, PhysicsResource>,
        ReadStorage<'a, RigidBodyComponent>,
        WriteStorage<'a, Hanging>,
    );

    fn run(&mut self, (entities, mut physics, bodies, mut hanging): Self::SystemData) {
        let mut fallen = Vec::new();
        for (entity, body, hung) in (&entities, &bodies, &hanging).join() {
            if !hung.follow(&mut physics.world) {
                hung.let_go(&mut physics.world, body.0);
                fallen.push(entity);
            }
        }
        for entity in fallen {
            hanging.remove(entity);
        }
    }
}
