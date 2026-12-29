use specs::{Builder, Entity, World, WorldExt};

use crate::camera::{CameraConfig, FollowTarget, OpeningView};
use crate::components::CameraComponent;
use crate::rendering::camera::Camera;

/// Spawns the camera entity that follows the player, looking where
/// `opening` says.
pub fn spawn_camera(
    world: &mut World,
    follow_target: Entity,
    opening: OpeningView,
    window_width: u32,
    window_height: u32,
) -> Entity {
    let (follow, distance) = {
        let config = world.read_resource::<CameraConfig>();
        let follow = FollowTarget::new(follow_target, &config, opening);
        (follow, config.default_distance)
    };

    let initial_aspect_ratio = window_width as f32 / window_height as f32;

    let camera = Camera::new(
        nalgebra::Point3::new(0.0, 10.0, distance),
        nalgebra::Point3::new(0.0, 0.0, 0.0),
        nalgebra::Vector3::y(),
        std::f32::consts::FRAC_PI_4,
        initial_aspect_ratio,
        0.1,
        500.0,
    );

    world
        .create_entity()
        .with(CameraComponent(camera))
        .with(follow)
        .build()
}
