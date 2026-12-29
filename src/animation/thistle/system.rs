//! Carries every thistle on a frame: gathers what it feels, and poses it.

use nalgebra::{Point3, UnitQuaternion, Vector3};
use specs::{Join, Read, ReadExpect, ReadStorage, System, WriteStorage};

use super::petals::PetalRoom;
use super::rig::{Blow, Feeler, Felt, ThistleRig};
use crate::components::{Orientation, PosedModel, Position, RigidBodyComponent, Velocity};
use crate::physics::{PhysicsWorld, RigidBodyHandle};
use crate::player::Player;
use crate::sensing::ProbeTarget;
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::time::Time;

/// Carries each [`ThistleRig`] on by how its body moves, what struck it, what
/// stands in the way of its petals and tendrils and whether the player treads on them.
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
            let reach = Reach {
                physics: &physics.world,
                terrain: terrain.as_deref(),
                own: [Some(body.0), player.map(|(_, body)| body)]
                    .into_iter()
                    .flatten()
                    .collect(),
            };
            let gap = |feeler: Feeler| {
                reach.gap(
                    Point3::from(frame.at + frame.turn * feeler.from),
                    frame.turn * feeler.way,
                    feeler.length,
                )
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

/// What a petal or a tendril can meet: the ground, and every body but its own and the
/// player's, who parts the petals.
struct Reach<'a> {
    physics: &'a PhysicsWorld,
    terrain: Option<&'a TerrainWorld>,
    own: Vec<RigidBodyHandle>,
}

impl Reach<'_> {
    /// How far it is from `from` along `way` to the first thing met, if that
    /// is within `length`, m.
    fn gap(&self, from: Point3<f32>, way: Vector3<f32>, length: f32) -> Option<f32> {
        let ground = self.terrain.and_then(|t| t.raycast(from, way, length));
        let body = self.physics.raycast_excluding(from, way, length, &self.own);
        ground
            .into_iter()
            .chain(body)
            .map(|hit| hit.t * length)
            .min_by(f32::total_cmp)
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
