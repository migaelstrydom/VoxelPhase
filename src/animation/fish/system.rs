//! Carries every fish rig on a frame and draws it.

use rayon::iter::{IntoParallelIterator, ParallelIterator};
use specs::{Join, ReadExpect, ReadStorage, System, WriteStorage};

use super::rig::FishRig;
use crate::components::{Orientation, PosedModel, Position, ProceduralMesh, Velocity};
use crate::player::Player;
use crate::time::Time;

/// Carries each [`FishRig`] on by its body's speed, watching the player,
/// and writes its posed parts and its rippled fins.
///
/// Turning every vertex of a big fish's fins takes a few tenths of a
/// millisecond, so the rigs share the cores, and a fish the last frame did
/// not show ([`ProceduralMesh::seen`]) keeps the shape it had: its clock
/// runs on, and it is a frame behind where it comes into sight.
///
/// It only draws: nothing it does reaches the body or what it collides as.
pub struct FishRigSystem;

impl<'a> System<'a> for FishRigSystem {
    type SystemData = (
        WriteStorage<'a, FishRig>,
        WriteStorage<'a, PosedModel>,
        WriteStorage<'a, ProceduralMesh>,
        ReadStorage<'a, Position>,
        ReadStorage<'a, Orientation>,
        ReadStorage<'a, Velocity>,
        ReadStorage<'a, Player>,
        ReadExpect<'a, Time>,
    );

    fn run(
        &mut self,
        (mut rigs, mut posed, mut meshes, positions, orientations, velocities, players, time): Self::SystemData,
    ) {
        let dt = time.delta_seconds();
        let player = (&players, &positions).join().next().map(|(_, at)| at.0);
        // Gathered first: a parallel join shares out blocks of entities, and
        // a level's few fish are apt to fall in one.
        let fish: Vec<_> = (
            &mut rigs,
            &mut posed,
            &mut meshes,
            &positions,
            &orientations,
            &velocities,
        )
            .join()
            .collect();
        fish.into_par_iter()
            .for_each(|(rig, posed, mesh, position, orientation, velocity)| {
                let watched = player.map(|at| orientation.0.inverse() * (at - position.0));
                rig.advance(dt, velocity.0.norm(), watched);
                rig.pose(&mut posed.poses);
                if mesh.seen {
                    rig.shape(&mut mesh.primitives);
                }
            });
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use nalgebra::{UnitQuaternion, Vector3};
    use specs::{Builder, RunNow, World, WorldExt};

    use super::*;
    use crate::animation::fish::rig::tests::{fin, WAVE};
    use crate::components::PoseFrame;
    use crate::model::Model;

    #[test]
    fn a_fish_nobody_sees_keeps_its_shape_until_it_is_seen() {
        let mut world = World::new();
        System::setup(&mut FishRigSystem, &mut world);
        world.insert(Time::default());
        let mut rig = FishRig::new(vec![fin()], WAVE, None, Vec::new(), 3.0, 20.0);
        rig.advance(1.0 / 6.0, 3.0, None);
        let fish = world
            .create_entity()
            .with(ProceduralMesh {
                primitives: rig.rest_meshes(),
                seen: false,
            })
            .with(rig)
            .with(PosedModel::at_rest(
                Arc::new(Model::single_level(Vec::new())),
                PoseFrame::Entity,
            ))
            .with(Position(Vector3::zeros()))
            .with(Orientation(UnitQuaternion::identity()))
            .with(Velocity(Vector3::zeros()))
            .build();
        let bent = |world: &World| {
            world
                .read_storage::<ProceduralMesh>()
                .get(fish)
                .unwrap()
                .primitives[0]
                .vertices
                .iter()
                .any(|vertex| vertex.pos.y.abs() > 1e-3)
        };

        FishRigSystem.run_now(&world);
        assert!(!bent(&world), "unseen, it was reshaped");
        world
            .write_storage::<ProceduralMesh>()
            .get_mut(fish)
            .unwrap()
            .seen = true;
        FishRigSystem.run_now(&world);
        assert!(bent(&world), "seen, it was not");
    }
}
