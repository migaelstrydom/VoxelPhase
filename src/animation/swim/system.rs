//! Shapes every swim rig near the camera on a frame, and draws the rest
//! still.

use nalgebra::{Isometry3, Translation3};
use specs::{Entities, Join, Read, ReadStorage, System, WriteStorage};

use super::rig::SwimRig;
use crate::components::{
    CameraComponent, ModelInstance, Orientation, Position, ProceduralMesh, Velocity,
};
use crate::creature::Swimmer;
use crate::time::Time;

/// Nearer the camera than this a swimmer is drawn swimming, m.
const ANIMATED_WITHIN: f32 = 30.0;

/// Farther than this it is drawn still again, m: past where it began
/// swimming, so one at the edge does not flicker between the two.
const STILL_BEYOND: f32 = 34.0;

/// Whether a swimmer `distance` metres from the camera is drawn swimming,
/// given whether it was.
fn animated(was: bool, distance: f32) -> bool {
    if was {
        distance <= STILL_BEYOND
    } else {
        distance < ANIMATED_WITHIN
    }
}

/// Reshapes each [`SwimRig`] near the camera to its swimmer's beat and how
/// hard it is swimming, its streamers carried on behind it, a
/// [`ProceduralMesh`]; farther off, it is its
/// still look, a [`ModelInstance`] drawn at its distance's detail. It
/// moves each across as it crosses. With no camera, all swim. It only
/// draws.
pub struct SwimRigSystem;

impl<'a> System<'a> for SwimRigSystem {
    type SystemData = (
        Entities<'a>,
        Read<'a, Time>,
        WriteStorage<'a, SwimRig>,
        ReadStorage<'a, Swimmer>,
        ReadStorage<'a, Velocity>,
        ReadStorage<'a, Position>,
        ReadStorage<'a, Orientation>,
        ReadStorage<'a, CameraComponent>,
        WriteStorage<'a, ProceduralMesh>,
        WriteStorage<'a, ModelInstance>,
    );

    fn run(
        &mut self,
        (
            entities,
            time,
            mut rigs,
            swimmers,
            velocities,
            positions,
            orientations,
            cameras,
            mut meshes,
            mut stills,
        ): Self::SystemData,
    ) {
        let camera = cameras.join().next().map(|camera| camera.0.position.coords);
        let dt = time.delta_seconds();
        for (entity, rig, swimmer, velocity, position, orientation) in (
            &entities,
            &mut rigs,
            &swimmers,
            &velocities,
            &positions,
            &orientations,
        )
            .join()
        {
            let was = meshes.contains(entity);
            let distance = camera.map_or(0.0, |camera| (position.0 - camera).norm());
            if !animated(was, distance) {
                if was {
                    meshes.remove(entity);
                    let _ = stills.insert(entity, ModelInstance::new(rig.model().clone()));
                }
                continue;
            }
            if !was {
                stills.remove(entity);
                let _ = meshes.insert(entity, ProceduralMesh::default());
            }
            let Some(mesh) = meshes.get_mut(entity) else {
                continue;
            };
            let flat = velocity.0.x.hypot(velocity.0.z);
            let effort = (flat / swimmer.sprint_speed.max(1e-3)).min(1.0);
            let body = Isometry3::from_parts(Translation3::from(position.0), orientation.0);
            rig.follow(&body, dt);
            rig.shape(swimmer.beat_phase, effort, &body, &mut mesh.primitives);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_swimmer_starts_swimming_near_and_stops_only_well_past_it() {
        assert!(animated(false, ANIMATED_WITHIN - 1.0));
        assert!(!animated(false, ANIMATED_WITHIN + 1.0));
        // Between the two it keeps doing what it was doing.
        let between = 0.5 * (ANIMATED_WITHIN + STILL_BEYOND);
        assert!(animated(true, between));
        assert!(!animated(false, between));
        assert!(!animated(true, STILL_BEYOND + 1.0));
    }
}
