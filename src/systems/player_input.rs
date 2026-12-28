use crate::character::CharacterIntent;
use crate::components::{CameraComponent, Position};
use crate::input::GameplayActions;
use crate::player::InputDriven;
use nalgebra::Vector3;
use specs::{Join, ReadExpect, ReadStorage, System, WriteStorage};

/// Processes player input and calculates desired movement target.
/// Runs early in the frame to convert raw input into movement intent.
/// Movement is relative to camera direction (forward = toward where camera looks).
pub struct PlayerInputSystem;

impl<'a> System<'a> for PlayerInputSystem {
    type SystemData = (
        ReadExpect<'a, GameplayActions>,
        ReadStorage<'a, InputDriven>,
        ReadStorage<'a, Position>,
        ReadStorage<'a, CameraComponent>,
        WriteStorage<'a, CharacterIntent>,
    );

    fn run(&mut self, data: Self::SystemData) {
        let (actions, driven, positions, cameras, mut player_targets) = data;

        // Get camera position for calculating movement direction
        let camera = cameras.join().next();
        let camera_pos = camera
            .map(|c| c.0.position)
            .unwrap_or_else(|| nalgebra::Point3::new(0.0, 0.0, 5.0));

        for (_, pos, target) in (&driven, &positions, &mut player_targets).join() {
            // Calculate forward direction from player toward camera (XZ plane only)
            let to_camera = Vector3::new(
                camera_pos.x - pos.0.x,
                0.0, // Ignore Y for horizontal movement
                camera_pos.z - pos.0.z,
            );

            // Normalize, or use a default if camera is directly above player
            let forward = if to_camera.magnitude() > 0.001 {
                -to_camera.normalize()
            } else {
                Vector3::new(0.0, 0.0, 1.0)
            };

            // Right vector is perpendicular to forward (rotate 90 degrees in XZ plane)
            let right = Vector3::new(-forward.z, 0.0, forward.x);

            // Write target state for later systems to use
            target.direction = forward * actions.movement.y + right * actions.movement.x;
            target.jump = actions.jump;
            target.jump_held = actions.jump_held;
            target.jump_released = actions.jump_released;
            target.crouch = actions.crouch_held;
            target.crouch_just_pressed = actions.crouch_just_pressed;
            target.sprint = actions.sprint_held;
            target.grab_held = actions.grab_held;
            target.grab_just_pressed = actions.grab_just_pressed;
            target.grab_just_released = actions.grab_just_released;
            target.throw = actions.throw;
            target.throw_grenade = false;
        }
    }
}

#[cfg(test)]
mod tests {
    use specs::{Builder, EntityBuilder, RunNow, World, WorldExt};

    use super::*;
    use crate::player::Player;

    /// A player played by a script keeps the intent the script gave it.
    #[test]
    fn it_writes_the_intent_only_of_whom_the_input_drives() {
        let mut world = World::new();
        world.register::<Player>();
        world.register::<InputDriven>();
        world.register::<Position>();
        world.register::<CameraComponent>();
        world.register::<CharacterIntent>();
        world.insert(GameplayActions {
            jump: true,
            ..Default::default()
        });
        fn player(world: &mut World) -> EntityBuilder<'_> {
            world
                .create_entity()
                .with(Player)
                .with(Position(Vector3::zeros()))
                .with(CharacterIntent::default())
        }
        let driven = player(&mut world).with(InputDriven).build();
        let scripted = player(&mut world).build();

        PlayerInputSystem.run_now(&world);

        let intents = world.read_storage::<CharacterIntent>();
        assert!(intents.get(driven).unwrap().jump);
        assert!(!intents.get(scripted).unwrap().jump);
    }
}
