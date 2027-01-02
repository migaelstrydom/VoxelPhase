use crate::camera::{CameraConfig, FollowTarget, Scenery};
use crate::components::{CameraComponent, Position};
use crate::debug::DebugLog;
use crate::input::GameplayActions;
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::time::Time;
use crate::water::WaterWorld;
use nalgebra::{Point3, Vector3};
use specs::{Entities, Join, Read, ReadExpect, ReadStorage, System, Write, WriteStorage};

/// Updates cameras that have a FollowTarget component.
/// Handles smooth following, mouse orbit, zoom controls, and keeping clear
/// of the scenery between the camera and its target.
pub struct CameraControlSystem;

impl<'a> System<'a> for CameraControlSystem {
    type SystemData = (
        Entities<'a>,
        ReadExpect<'a, Time>,
        ReadExpect<'a, GameplayActions>,
        ReadExpect<'a, CameraConfig>,
        ReadExpect<'a, PhysicsResource>,
        Option<Read<'a, TerrainWorld>>,
        ReadStorage<'a, Position>,
        Option<Read<'a, WaterWorld>>,
        WriteStorage<'a, FollowTarget>,
        WriteStorage<'a, CameraComponent>,
        Write<'a, DebugLog>,
    );

    fn run(&mut self, data: Self::SystemData) {
        let (
            entities,
            time,
            actions,
            config,
            physics,
            terrain,
            positions,
            water,
            mut follow_targets,
            mut cameras,
            mut debug_log,
        ) = data;

        let dt = time.delta_seconds();

        for (_entity, follow, camera) in (&entities, &mut follow_targets, &mut cameras).join() {
            // Get target position
            let target_pos = match positions.get(follow.target) {
                Some(pos) => {
                    let over = pos.0 + Vector3::new(0.0, 1.0, 0.0);
                    // One who goes under is watched from over the water.
                    let surface = water
                        .as_ref()
                        .and_then(|water| water.query().surface_over(Point3::from(pos.0)))
                        .unwrap_or(f32::MIN);
                    Vector3::new(over.x, over.y.max(surface), over.z)
                }
                None => {
                    log::warn!("CameraControlSystem: Follow target entity has no Position");
                    continue;
                }
            };

            // Orbit and pitch; the mouse gives no motion while it is not captured
            let (look_dx, look_dy) = actions.camera_delta;
            follow.orbit_angle -= look_dx * config.orbit_sensitivity;
            follow.pitch += look_dy * config.height_sensitivity;

            // Clamp pitch to valid range
            follow.pitch = follow.pitch.clamp(config.min_pitch, config.max_pitch);

            // Handle keyboard zoom
            if actions.zoom_in {
                follow.distance -= config.zoom_speed * dt;
            }
            if actions.zoom_out {
                follow.distance += config.zoom_speed * dt;
            }

            // Clamp distance
            follow.distance = follow
                .distance
                .clamp(config.min_distance, config.max_distance);

            // Calculate desired camera position based on orbit angle, pitch, and distance
            // Using spherical coordinates: orbit_angle is azimuth, pitch is elevation
            let horizontal_dist = follow.distance * follow.pitch.cos();
            let vertical_dist = follow.distance * follow.pitch.sin();

            let desired_pos = Point3::new(
                target_pos.x + horizontal_dist * follow.orbit_angle.sin(),
                target_pos.y + vertical_dist + config.height_gradient * follow.distance,
                target_pos.z + horizontal_dist * follow.orbit_angle.cos(),
            );

            // Smooth interpolation toward desired position
            // Using exponential decay: pos = lerp(pos, desired, 1 - e^(-speed * dt))
            let t = 1.0 - (-config.follow_speed * dt).exp();

            let cam = &mut camera.0;
            let from = cam.position;
            cam.position.x += (desired_pos.x - cam.position.x) * t;
            cam.position.y += (desired_pos.y - cam.position.y) * t;
            cam.position.z += (desired_pos.z - cam.position.z) * t;

            // Target smoothly follows the actual target position
            cam.target.x += (target_pos.x - cam.target.x) * t;
            cam.target.y += (target_pos.y - cam.target.y) * t;
            cam.target.z += (target_pos.z - cam.target.z) * t;

            if let Some(terrain) = terrain.as_deref() {
                let scenery = Scenery {
                    physics: &physics.world,
                    geometry: terrain,
                };
                cam.position = config.clearance.resolve(
                    &mut follow.clearance,
                    &scenery,
                    cam.target,
                    from,
                    cam.position,
                    dt,
                );
            }

            // In the form `level_viewer --eye X,Y,Z --look X,Y,Z` takes, so a
            // snapshot's view can be rendered again offline.
            debug_log.add("Camera/Eye", format_point(&cam.position));
            debug_log.add("Camera/Look", format_point(&cam.target));
        }
    }
}

fn format_point(p: &Point3<f32>) -> String {
    format!("{:.2},{:.2},{:.2}", p.x, p.y, p.z)
}
