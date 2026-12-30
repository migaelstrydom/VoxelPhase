//! Carries every thistle on a frame: gathers what it feels, and poses it.

use nalgebra::{Point3, UnitQuaternion, Vector3};
use specs::{Join, Read, ReadExpect, ReadStorage, System, WriteStorage};

use super::petals::PetalRoom;
use super::rig::{Blow, Feeler, Felt, ThistleRig};
use crate::components::{Orientation, PosedModel, Position, RigidBodyComponent, Velocity};
use crate::physics::{PhysicsWorld, RigidBodyHandle};
use crate::player::Player;
use crate::sensing::{BodiesExcept, ProbeSet, ProbeTarget};
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::time::Time;

/// Carries each [`ThistleRig`] on by how its body moves, what struck it, what
/// stands in the way of its petals and tendrils (the ground, and every body but
/// its own and the player's) and whether the player treads on them.
///
/// It only draws: nothing it does reaches the body.
pub struct ThistleRigSystem;

impl<'a> System<'a> for ThistleRigSystem {
    #[allow(clippy::type_complexity)]
    type SystemData = (
        WriteStorage<'a, ThistleRig>,
        WriteStorage<'a, PosedModel>,
        ReadStorage<'a, Position>,
        ReadStorage<'a, Orientation>,
        ReadStorage<'a, Velocity>,
        ReadStorage<'a, RigidBodyComponent>,
        ReadStorage<'a, Player>,
        Read<'a, PhysicsResource>,
        Option<Read<'a, TerrainWorld>>,
        ReadExpect<'a, Time>,
    );

    fn run(
        &mut self,
        (
            mut rigs,
            mut posed,
            positions,
            orientations,
            velocities,
            bodies,
            players,
            physics,
            terrain,
            time,
        ): Self::SystemData,
    ) {
        let dt = time.delta_seconds();
        let player = (&players, &positions, &bodies).join().next();
        let player = player.map(|(_, at, body)| (at.0, body.0));
        for (rig, posed, position, orientation, velocity, body) in (
            &mut rigs,
            &mut posed,
            &positions,
            &orientations,
            &velocities,
            &bodies,
        )
            .join()
        {
            let frame = Frame {
                at: position.0,
                turn: orientation.0,
            };
            // Whoever treads on the petals parts them.
            let own: Vec<_> = [Some(body.0), player.map(|(_, body)| body)]
                .into_iter()
                .flatten()
                .collect();
            let others = BodiesExcept::new(&physics.world, &own);
            let around = ProbeSet::new([
                terrain.as_deref().map(|t| t as &dyn ProbeTarget),
                Some(&others as &dyn ProbeTarget),
            ]);
            let gap = |feeler: Feeler| {
                let from = Point3::from(frame.at + frame.turn * feeler.from);
                let met = around.raycast(from, frame.turn * feeler.way, feeler.length);
                met.map(|hit| hit.t * feeler.length)
            };
            let felt = Felt {
                velocity: frame.within(velocity.0),
                trodden_at: player.map(|(at, _)| frame.within(at - frame.at)),
                room: rig
                    .petals()
                    .feelers()
                    .map(|[ahead, beside, above]| PetalRoom {
                        ahead: gap(ahead),
                        beside: gap(beside),
                        above: gap(above),
                    })
                    .collect(),
                astern: rig
                    .tendrils()
                    .iter()
                    .map(|tendril| gap(tendril.feeler()))
                    .collect(),
                blows: blows(&physics.world, body.0, &frame),
            };
            rig.advance(dt, &felt);
            rig.pose(&posed.model, &mut posed.poses);
        }
    }
}

/// Where an entity's frame is in the world.
struct Frame {
    at: Vector3<f32>,
    turn: UnitQuaternion<f32>,
}

impl Frame {
    /// `way`, in the world, as it is in the frame.
    fn within(&self, way: Vector3<f32>) -> Vector3<f32> {
        self.turn.inverse() * way
    }
}

/// What struck `body` this frame, in its `frame`: what ran into it or landed
/// on it, and what blasts gave it.
fn blows(physics: &PhysicsWorld, body: RigidBodyHandle, frame: &Frame) -> Vec<Blow> {
    let blow = |at: Point3<f32>, speed: f32| Blow {
        at: frame.within(at.coords - frame.at),
        speed,
    };
    let mass = physics.body(body).map_or(f32::INFINITY, |body| body.mass());
    let struck = physics
        .hits_on(body)
        .filter(|hit| !hit.continues)
        .map(|hit| blow(hit.point, hit.approach));
    let shoved = physics
        .shoves_on(body)
        .map(|shove| blow(shove.point, shove.impulse.norm() / mass));
    struck.chain(shoved).collect()
}

#[cfg(test)]
mod tests {
    use std::f32::consts::{FRAC_PI_2, TAU};
    use std::sync::Arc;

    use specs::{Builder, RunNow, World, WorldExt};

    use super::*;
    use crate::animation::thistle::{Petal, PetalRow};
    use crate::components::PoseFrame;
    use crate::model::{Model, ModelPart, Transform};
    use crate::physics::{ColliderDesc, RigidBodyDesc};

    /// Petals round it: ahead, and on to its left, astern and its right.
    const PETALS: usize = 4;

    fn row() -> PetalRow {
        let petal = |part: usize| {
            let bearing = part as f32 / PETALS as f32 * TAU;
            Petal {
                part,
                hinge: Vector3::new(bearing.sin(), 0.0, bearing.cos()) * 1.4,
                bearing,
                length: 0.5,
                rise: 0.4,
            }
        };
        PetalRow::new((0..PETALS).map(petal).collect())
    }

    /// How the petals of a thistle turned by `turn` stand after a second of
    /// flying ahead, with a wall ahead of it where it is or without.
    fn flown(turn: UnitQuaternion<f32>, walled: bool) -> Vec<Transform> {
        let mut world = World::new();
        System::setup(&mut ThistleRigSystem, &mut world);
        world.insert(Time::fixed(1.0 / 60.0));
        let at = Vector3::new(3.0, 5.0, -2.0);
        let mut physics = PhysicsResource::default();
        let body = physics
            .world
            .create_body(RigidBodyDesc::dynamic().position(at.into()).rotation(turn));
        if walled {
            let wall = at + turn * Vector3::new(0.0, 0.0, 2.0);
            let wall = RigidBodyDesc::static_body()
                .position(wall.into())
                .rotation(turn);
            let wall = physics.world.create_body(wall);
            let sides = Vector3::new(0.5, 2.0, 0.4);
            physics
                .world
                .attach_collider(wall, ColliderDesc::box_shape(sides));
        }
        world.insert(physics);
        let parts = (0..PETALS).map(|_| ModelPart::new(Vec::new())).collect();
        let thistle = world
            .create_entity()
            .with(ThistleRig::new(row(), Vec::new(), 3.0))
            .with(PosedModel::at_rest(
                Arc::new(Model::single_level(parts)),
                PoseFrame::Entity,
            ))
            .with(Position(at))
            .with(Orientation(turn))
            .with(Velocity(turn * Vector3::z() * 3.0))
            .with(RigidBodyComponent(body))
            .build();
        for _ in 0..60 {
            ThistleRigSystem.run_now(&world);
        }
        let posed = world.read_storage::<PosedModel>();
        posed.get(thistle).unwrap().poses.clone()
    }

    /// Whichever way it is turned in the world, the petals answer what is
    /// round it as it is to them.
    #[test]
    fn a_turned_thistle_feels_the_wind_and_a_wall_in_its_own_frame() {
        let quarter = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), FRAC_PI_2);
        let straight = flown(UnitQuaternion::identity(), true);
        let turned = flown(quarter, true);
        let open = flown(quarter, false);
        let apart = |a: &[Transform], b: &[Transform], nth: usize| {
            a[nth].rotation.angle_to(&b[nth].rotation)
        };
        for nth in 0..PETALS {
            let off = apart(&straight, &turned, nth);
            assert!(off < 1e-2, "petal {nth} is {off} off for being turned");
        }
        assert!(apart(&open, &turned, 0) > 0.2, "the one ahead folds");
        assert!(apart(&open, &turned, 2) < 1e-3, "the one astern need not");
    }
}
