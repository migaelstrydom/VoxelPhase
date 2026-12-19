//! A body changing type between dynamic and static
//! (`PhysicsWorld::set_body_type`): made static it stops and holds up what
//! lands on it, made dynamic again it falls and wakes what rests on it, a
//! weld to the world on it is harmless while it is static, and pieces split
//! off it are dynamic.

use nalgebra::{Point3, UnitQuaternion, Vector3};

use crate::debug::DebugLines;
use crate::physics::bench_harness::geometry::{EmptyGeometry, FlatQuadGeometry};
use crate::physics::{
    BodyTraits, BodyType, ColliderDesc, CollisionFilter, ConstraintKind, PhysicsConfig,
    PhysicsWorld, RigidBodyDesc, RigidBodyHandle, SequentialStepper, StaticGeometry, Stepper,
};

const FRAME_DT: f32 = 1.0 / 60.0;

/// Half the side of the platform the tests stand things on, m.
const PLATFORM_HALF: f32 = 0.5;

/// Radius of the ball set on the platform, m.
const BALL_RADIUS: f32 = 0.2;

/// How far the engine may leave a body resting off what holds it up, m.
const ENGINE_FLOOR: f32 = 0.02;

fn steps(world: &mut PhysicsWorld, ground: &dyn StaticGeometry, frames: usize) {
    let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
    for _ in 0..frames {
        stepper.step(
            world,
            FRAME_DT,
            ground,
            &[],
            &[],
            &mut DebugLines::default(),
        );
    }
}

fn position(world: &PhysicsWorld, body: RigidBodyHandle) -> Point3<f32> {
    world.body(body).unwrap().position()
}

/// A cube platform of `PLATFORM_HALF` at `at`, of the type `desc` gives.
fn platform(world: &mut PhysicsWorld, desc: RigidBodyDesc, at: Point3<f32>) -> RigidBodyHandle {
    let body = world.create_body(desc.position(at));
    world.attach_collider(
        body,
        ColliderDesc::box_shape(Vector3::repeat(PLATFORM_HALF)).density(1000.0),
    );
    body
}

/// A ball dropped from `height` above the top of the platform at `under`.
fn ball_over(world: &mut PhysicsWorld, under: Point3<f32>, height: f32) -> RigidBodyHandle {
    let at = under + Vector3::new(0.0, PLATFORM_HALF + BALL_RADIUS + height, 0.0);
    let ball = world.create_body(
        RigidBodyDesc::dynamic()
            .position(at)
            .linear_velocity(Vector3::new(0.0, -0.1, 0.0)),
    );
    world.attach_collider(ball, ColliderDesc::sphere(BALL_RADIUS).density(500.0));
    ball
}

#[test]
fn a_falling_body_made_static_stops_and_holds_up_what_lands_on_it() {
    let mut world = PhysicsWorld::new(PhysicsConfig::default());
    let start = Point3::new(0.0, 5.0, 0.0);
    let body = platform(
        &mut world,
        RigidBodyDesc::dynamic().linear_velocity(Vector3::new(0.0, -0.1, 0.0)),
        start,
    );
    steps(&mut world, &EmptyGeometry, 20);
    let falling = world.body(body).unwrap().linear_velocity();
    assert!(falling.y < -2.0, "the body falls first: {falling:?}");

    let moved = world.set_body_type(body, BodyType::Static);
    assert_eq!(moved, Some(Vector3::zeros()));
    let rigid = world.body(body).unwrap();
    assert!(rigid.is_static());
    assert_eq!(rigid.linear_velocity(), Vector3::zeros());
    assert_eq!(rigid.inv_mass(), 0.0);
    assert!(rigid.mass() > 0.0, "it keeps its mass");
    let held_at = position(&world, body);

    let ball = ball_over(&mut world, held_at, 0.5);
    steps(&mut world, &EmptyGeometry, 180);

    assert_eq!(
        position(&world, body),
        held_at,
        "a static body does not move"
    );
    let rest = held_at.y + PLATFORM_HALF + BALL_RADIUS;
    let ball_y = position(&world, ball).y;
    assert!(
        (ball_y - rest).abs() < ENGINE_FLOOR,
        "the ball rests on it at {rest}: {ball_y}"
    );
}

#[test]
fn a_static_body_made_dynamic_falls_and_wakes_what_rests_on_it() {
    let mut world = PhysicsWorld::new(PhysicsConfig::default());
    let ground = FlatQuadGeometry::new(20.0);
    let start = Point3::new(0.0, 3.0, 0.0);
    let body = platform(&mut world, RigidBodyDesc::static_body(), start);
    let ball = ball_over(&mut world, start, 0.1);
    steps(&mut world, &ground, 240);
    assert!(world.is_sleeping(ball), "the ball falls asleep on it");

    let moved = world.set_body_type(body, BodyType::Dynamic);
    assert_eq!(moved, Some(Vector3::zeros()), "it was centred already");
    let rigid = world.body(body).unwrap();
    assert!(rigid.is_dynamic());
    assert!((rigid.inv_mass() - 1.0 / rigid.mass()).abs() < 1e-9);
    steps(&mut world, &ground, 2);
    assert!(
        !world.is_sleeping(ball),
        "what rests on it wakes as it goes"
    );

    steps(&mut world, &ground, 180);
    let body_y = position(&world, body).y;
    assert!(
        (body_y - PLATFORM_HALF).abs() < ENGINE_FLOOR,
        "it falls to the ground: {body_y}"
    );
    let ball_y = position(&world, ball).y;
    assert!(ball_y < start.y, "the ball comes down with it: {ball_y}");
}

#[test]
fn a_welded_body_made_static_and_back_stays_held() {
    let mut world = PhysicsWorld::new(PhysicsConfig::default());
    let start = Point3::new(0.0, 4.0, 0.0);
    let body = platform(&mut world, RigidBodyDesc::dynamic(), start);
    let weld = world.create_constraint(ConstraintKind::world_fixed(
        body,
        start,
        Vector3::zeros(),
        &UnitQuaternion::identity(),
        0.0,
        f32::MAX,
    ));
    assert!(world.is_held_by_world(body));
    steps(&mut world, &EmptyGeometry, 30);

    world.set_body_type(body, BodyType::Static);
    let held_at = position(&world, body);
    let ball = ball_over(&mut world, held_at, 0.5);
    steps(&mut world, &EmptyGeometry, 120);
    assert_eq!(
        position(&world, body),
        held_at,
        "the static body does not move"
    );
    assert!(
        world.constraint(weld).unwrap().active,
        "its weld stays, holding nothing"
    );
    assert!(world.is_held_by_world(body));
    let ball_y = position(&world, ball).y;
    assert!(
        ball_y.is_finite() && ball_y > held_at.y,
        "the ball rests on it: {ball_y}"
    );

    world.set_body_type(body, BodyType::Dynamic);
    steps(&mut world, &EmptyGeometry, 120);
    let drift = (position(&world, body) - start).norm();
    assert!(
        drift < 1e-3,
        "made dynamic, the weld holds it: {drift} m off"
    );
    let rest = start.y + PLATFORM_HALF + BALL_RADIUS;
    let ball_y = position(&world, ball).y;
    assert!(
        (ball_y - rest).abs() < ENGINE_FLOOR,
        "and the ball still rests on it at {rest}: {ball_y}"
    );

    world.remove_constraint(weld);
    world.wake_body(body);
    steps(&mut world, &EmptyGeometry, 30);
    assert!(position(&world, body).y < start.y - 0.5, "let go, it falls");
}

#[test]
fn pieces_split_off_a_static_body_are_dynamic_and_fall() {
    let mut world = PhysicsWorld::new(PhysicsConfig::default());
    let start = Point3::new(0.0, 4.0, 0.0);
    let body = world.create_body(RigidBodyDesc::static_body().position(start));
    let kept = world
        .attach_collider(
            body,
            ColliderDesc::box_shape(Vector3::repeat(0.5))
                .offset_translation(Vector3::new(-0.6, 0.0, 0.0))
                .density(1000.0),
        )
        .unwrap();
    let freed = world
        .attach_collider(
            body,
            ColliderDesc::box_shape(Vector3::new(0.3, 0.5, 0.5))
                .offset_translation(Vector3::new(0.4, 0.0, 0.0))
                .density(1000.0),
        )
        .unwrap();
    let traits = BodyTraits {
        body_type: BodyType::Dynamic,
        linear_damping: 0.0,
        angular_damping: 0.05,
        gravity_scale: 1.0,
        filter: CollisionFilter::DEFAULT,
        ignores_static: false,
    };

    let split = world.split_off(body, &[freed], &[], traits).unwrap();
    assert!(world.body(split.body).unwrap().is_dynamic());
    assert!(world.body(body).unwrap().is_static());
    assert_eq!(
        split.kept_moved,
        Vector3::zeros(),
        "a static body is not re-centred"
    );
    let piece_start = position(&world, split.body);

    steps(&mut world, &EmptyGeometry, 30);
    assert!(
        position(&world, split.body).y < piece_start.y - 0.5,
        "the piece falls"
    );
    assert_eq!(position(&world, body), start, "what is left stays");

    let kept_offset = world.collider(kept).unwrap().offset().translation.vector;
    let moved = world.set_body_type(body, BodyType::Dynamic).unwrap();
    assert!(
        (moved - kept_offset).norm() < 1e-4,
        "made dynamic, it is centred on what it kept: moved {moved:?}"
    );
    assert!(
        (position(&world, body) - (start + kept_offset)).norm() < 1e-4,
        "and its collider stays where it was"
    );
}

#[test]
fn kinematic_is_neither_given_nor_taken() {
    let mut world = PhysicsWorld::new(PhysicsConfig::default());
    let body = platform(&mut world, RigidBodyDesc::dynamic(), Point3::origin());
    assert_eq!(world.set_body_type(body, BodyType::Kinematic), None);
    assert!(world.body(body).unwrap().is_dynamic());
}
