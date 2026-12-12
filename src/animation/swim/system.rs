//! Shapes every swim rig on a frame.

use specs::{Join, ReadStorage, System, WriteStorage};

use super::rig::SwimRig;
use crate::components::{ProceduralMesh, Velocity};
use crate::creature::Swimmer;

/// Reshapes each [`SwimRig`] to its swimmer's beat and how hard it is
/// swimming. It only draws.
pub struct SwimRigSystem;

impl<'a> System<'a> for SwimRigSystem {
    type SystemData = (
        ReadStorage<'a, SwimRig>,
        ReadStorage<'a, Swimmer>,
        ReadStorage<'a, Velocity>,
        WriteStorage<'a, ProceduralMesh>,
    );

    fn run(&mut self, (rigs, swimmers, velocities, mut meshes): Self::SystemData) {
        for (rig, swimmer, velocity, mesh) in (&rigs, &swimmers, &velocities, &mut meshes).join() {
            let flat = velocity.0.x.hypot(velocity.0.z);
            let effort = (flat / swimmer.sprint_speed.max(1e-3)).min(1.0);
            rig.shape(swimmer.beat_phase, effort, &mut mesh.primitives);
        }
    }
}
