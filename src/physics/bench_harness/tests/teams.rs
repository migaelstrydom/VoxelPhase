//! A pile solved by a team of threads moves exactly as it does solved by one.

use nalgebra::{Point3, Vector3};

use crate::debug::DebugLines;
use crate::physics::bench_harness::geometry::FlatQuadGeometry;
use crate::physics::constraint::ConstraintKind;
use crate::physics::{
    BodyType, ColliderDesc, PgsNgsConfig, PgsNgsSolver, PhysicsConfig, PhysicsWorld, RigidBodyDesc,
    SequentialStepper, Stepper, TeamConfig,
};

const FRAME_DT: f32 = 1.0 / 60.0;

/// Where every body is, and how it is turned and moving, bit for bit.
type State = Vec<[u32; 10]>;

/// A heap of cubes, some jointed in pairs, dropped on the ground and on a
/// kinematic slab that shoves through them, after `seconds` on up to `threads`
/// threads.
fn heap_after(seconds: f32, threads: usize) -> State {
    let solver = PgsNgsSolver::new(PgsNgsConfig {
        team: TeamConfig {
            threads,
            ..TeamConfig::default()
        },
        ..PgsNgsConfig::default()
    });
    let mut world = PhysicsWorld::with_solver(PhysicsConfig::default(), Box::new(solver));

    let ram = world.create_body(RigidBodyDesc {
        body_type: BodyType::Kinematic,
        ..RigidBodyDesc::dynamic()
            .position(Point3::new(-5.0, 0.3, 0.0))
            .linear_velocity(Vector3::new(1.5, 0.0, 0.0))
    });
    let slab = ColliderDesc::box_shape(Vector3::new(1.5, 0.3, 3.0));
    world.attach_collider(ram, slab.friction(0.6));

    let mut cubes = Vec::new();
    for k in 0..240 {
        let (x, y, z) = (k % 8, k / 40, k / 8 % 5);
        // Out of line, so the heap tumbles instead of standing in columns.
        let skew = 0.13 * y as f32;
        let at = Point3::new(
            x as f32 * 1.02 - 3.5 + skew,
            0.52 + 1.02 * y as f32,
            z as f32 * 1.02 - 2.0 + skew,
        );
        let cube = world.create_body(RigidBodyDesc::dynamic().position(at));
        let shape = ColliderDesc::box_shape(Vector3::repeat(0.5));
        world.attach_collider(cube, shape.density(500.0).friction(0.5));
        world.wake_body(cube);
        cubes.push(cube);
    }
    for k in (0..240).step_by(24) {
        world.create_constraint(ConstraintKind::BallJoint {
            body_a: Some(cubes[k]),
            body_b: cubes[k + 1],
            local_anchor_a: Vector3::new(0.51, 0.0, 0.0),
            local_anchor_b: Vector3::new(-0.51, 0.0, 0.0),
            anchor_velocity: Vector3::zeros(),
            compliance: 0.0,
            max_impulse: f32::INFINITY,
        });
    }

    let ground = FlatQuadGeometry::new(40.0);
    let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
    let mut debug = DebugLines::default();
    for _ in 0..(seconds / FRAME_DT).round() as usize {
        stepper.step(&mut world, FRAME_DT, &ground, &[], &[], &mut debug);
    }
    let bodies = cubes.iter().map(|cube| world.body(*cube).unwrap());
    bodies
        .map(|body| {
            let (at, turn, v) = (body.position(), body.rotation(), body.linear_velocity());
            [
                at.x, at.y, at.z, turn.i, turn.j, turn.k, turn.w, v.x, v.y, v.z,
            ]
            .map(f32::to_bits)
        })
        .collect()
}

#[test]
fn a_team_solves_a_pile_exactly_as_one_thread_does() {
    let alone = heap_after(1.5, 1);
    for threads in [2, 6] {
        assert!(
            heap_after(1.5, threads) == alone,
            "{threads} threads moved the pile differently"
        );
    }
}
