//! Bodies bedded in the ground on purpose: welded to the world partly inside
//! static geometry, and passing through it, as a menhir or a fence post is.
//! They rest without fighting the ground, sleep, wake when something lands on
//! them, and when released stay where they stand, held by the ground they
//! are in, free to come out of it.

use nalgebra::{Point3, UnitQuaternion, Vector3};

use super::super::geometry::FlatQuadGeometry;
use crate::debug::DebugLines;
use crate::physics::constraint::ConstraintKind;
use crate::physics::world::PhysicsConfig;
use crate::physics::{
    BodyTraits, BodyType, ColliderDesc, CollisionFilter, ConstraintHandle, PhysicsWorld,
    RigidBodyDesc, RigidBodyHandle, SequentialStepper, Stepper,
};

const FIXED_DT: f32 = 1.0 / 240.0;
const FRAME_DT: f32 = 1.0 / 60.0;

/// Half-extents of the bedded block: a 0.6 m cube.
const HALF: f32 = 0.3;
/// How deep the block's foot is under the ground: a third of it buried.
const BURIED: f32 = 0.2;

/// A 0.6 m block welded with a third of it under a flat floor, as a level
/// beds a stone, and the world it is in, sleep enabled.
struct BeddedBlock {
    world: PhysicsWorld,
    ground: FlatQuadGeometry,
    stepper: SequentialStepper,
    block: RigidBodyHandle,
    weld: ConstraintHandle,
    start: Point3<f32>,
}

impl BeddedBlock {
    fn new() -> Self {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let start = Point3::new(0.0, HALF - BURIED, 0.0);
        let block = world.create_body(
            RigidBodyDesc::dynamic()
                .position(start)
                .ignores_static(true),
        );
        let _ = world.attach_collider(
            block,
            ColliderDesc::box_shape(Vector3::repeat(HALF)).density(2600.0),
        );
        let weld = world.create_constraint(ConstraintKind::world_fixed(
            block,
            start,
            Vector3::zeros(),
            &UnitQuaternion::identity(),
            0.0,
            f32::MAX,
        ));
        // Born asleep, as in the game; woken, as by the first thing to come by.
        world.wake_body(block);
        Self {
            world,
            ground: FlatQuadGeometry::new(10.0),
            stepper: SequentialStepper::new(FIXED_DT, 12),
            block,
            weld,
            start,
        }
    }

    /// Takes its weld away, and has it meet the ground again.
    fn release(&mut self) {
        self.world.remove_constraint(self.weld);
        self.world.set_ignores_static(self.block, false);
    }

    fn step(&mut self) {
        let mut debug_lines = DebugLines::default();
        self.stepper.step(
            &mut self.world,
            FRAME_DT,
            &self.ground,
            &[],
            &[],
            &mut debug_lines,
        );
    }

    /// Step `frames` frames. Returns the fastest the block went, by how far
    /// it moved in a frame rather than its velocity: position correction
    /// moves a body without giving it any.
    fn run(&mut self, frames: u32) -> f32 {
        (0..frames)
            .map(|_| {
                let before = self.position();
                self.step();
                (self.position() - before).norm() / FRAME_DT
            })
            .fold(0.0, f32::max)
    }

    fn position(&self) -> Point3<f32> {
        self.world.body(self.block).unwrap().position()
    }

    fn drift(&self) -> f32 {
        (self.position() - self.start).norm()
    }
}

/// A block welded partly into the ground, passing through it, has nothing to
/// fight: it stays exactly where it was set and goes to sleep.
///
/// Without `ignores_static` the ground pushes it out and the weld holds it
/// in, forever: it rises, keeps a speed it never uses, and never sleeps.
#[test]
fn a_block_welded_into_the_ground_rests_and_sleeps() {
    let mut bedded = BeddedBlock::new();
    let fastest = bedded.run(120);
    let drift = bedded.drift();
    eprintln!("bedded block: fastest {fastest:.4} m/s, drift {drift:.5} m");

    assert!(fastest < 0.01, "the block moved at up to {fastest:.3} m/s");
    assert!(
        drift < 0.001,
        "the block drifted {drift:.4} m from where it was set"
    );
    assert!(
        bedded.world.is_sleeping(bedded.block),
        "the block was still awake after 2 s"
    );
}

/// A sleeping bedded block wakes when a ball lands on it, and holds the ball
/// up: the ground under the ball is the block, not the floor it is sunk in.
#[test]
fn a_sleeping_bedded_block_wakes_and_holds_up_what_lands_on_it() {
    let mut bedded = BeddedBlock::new();
    bedded.run(120);
    assert!(
        bedded.world.is_sleeping(bedded.block),
        "the block never slept"
    );

    let top = bedded.start.y + HALF;
    let radius = 0.2;
    let ball = bedded
        .world
        .create_body(RigidBodyDesc::dynamic().position(Point3::new(0.0, top + 1.0, 0.0)));
    let _ = bedded
        .world
        .attach_collider(ball, ColliderDesc::sphere(radius).density(500.0));
    bedded.world.wake_body(ball);

    let mut woke = false;
    for _ in 0..120 {
        bedded.step();
        woke |= !bedded.world.is_sleeping(bedded.block);
    }
    let ball_y = bedded.world.body(ball).unwrap().position().y;
    let drift = bedded.drift();
    eprintln!("ball on bedded block: woke {woke}, ball at {ball_y:.3}, block drift {drift:.5} m");

    assert!(woke, "the ball landed without waking the block");
    assert!(
        (ball_y - (top + radius)).abs() < 0.02,
        "the ball came to {ball_y:.3}, not onto the block's top at {:.3}",
        top + radius
    );
    assert!(
        drift < 0.001,
        "the ball knocked the block {drift:.4} m out of place"
    );
}

/// Released from its weld and from passing through the ground, a bedded
/// block stays where it stands: the ground it was set in holds it there, as
/// deep as it is, and does not push it out. It sleeps.
#[test]
fn a_released_bedded_block_stays_where_it_stands() {
    let mut bedded = BeddedBlock::new();
    bedded.run(30);
    bedded.release();
    let mut blows = 0;
    for _ in 0..120 {
        bedded.step();
        blows += bedded.world.hits().len();
    }
    let drift = bedded.drift();
    eprintln!("released block: drift {drift:.4} m");

    assert!(drift < 0.01, "the released block moved {drift:.3} m");
    assert_eq!(blows, 0, "its release read as a blow");
    assert!(bedded.world.is_sleeping(bedded.block), "it never slept");

    // Woken, it is still bedded.
    bedded.world.wake_body(bedded.block);
    bedded.run(30);
    let drift = bedded.drift();
    assert!(drift < 0.01, "woken, the block moved {drift:.3} m");
}

/// A load on a released block does not press it into the ground.
#[test]
fn a_released_bedded_block_goes_no_deeper_under_a_load() {
    let mut bedded = BeddedBlock::new();
    bedded.release();
    let top = bedded.start.y + HALF;
    let load = bedded
        .world
        .create_body(RigidBodyDesc::dynamic().position(Point3::new(0.0, top + 0.5, 0.0)));
    let _ = bedded.world.attach_collider(
        load,
        ColliderDesc::box_shape(Vector3::repeat(HALF)).density(5200.0),
    );
    bedded.world.wake_body(load);
    bedded.run(120);
    let sunk = bedded.start.y - bedded.position().y;
    assert!(sunk.abs() < 0.02, "the block sank {sunk:.3} m");
}

/// Struck from the side, a released block moves in its socket and is not
/// thrown out of it.
#[test]
fn a_released_bedded_block_struck_is_not_thrown_out_of_the_ground() {
    let mut bedded = BeddedBlock::new();
    bedded.release();
    let mass = bedded.world.body(bedded.block).unwrap().mass();
    bedded
        .world
        .apply_impulse(bedded.block, Vector3::new(2.0 * mass, 0.0, 0.0));
    let mut highest = f32::MIN;
    for _ in 0..120 {
        bedded.step();
        highest = highest.max(bedded.position().y);
    }
    let moved = bedded.position().x - bedded.start.x;
    let rose = highest - bedded.start.y;
    eprintln!("struck block: moved {moved:.3} m, rose {rose:.3} m");
    assert!(moved > 0.05, "it did not move");
    assert!(rose < 0.05, "it rose {rose:.3} m");
}

/// Lifted out and set down again, a released block rests on the ground like
/// any other.
#[test]
fn a_released_block_once_out_of_the_ground_rests_on_it() {
    let mut bedded = BeddedBlock::new();
    bedded.release();
    bedded.run(5);
    bedded
        .world
        .apply_impulse(bedded.block, Vector3::new(0.0, 2000.0, 0.0));
    bedded.run(180);
    let resting_y = bedded.position().y;
    assert!(
        (resting_y - HALF).abs() < 0.02,
        "it came to rest at {resting_y:.3}, not on the ground at {HALF:.3}"
    );
}

/// Cut into another collider while it stands in the ground, a released block
/// stays where it is: the piece is bedded as what it was cut from.
#[test]
fn a_piece_cut_from_a_bedded_block_is_bedded_as_it_was() {
    let mut bedded = BeddedBlock::new();
    bedded.release();
    bedded.run(10);
    let whole = bedded.world.body(bedded.block).unwrap().colliders()[0];
    let cut = bedded.world.detach_collider(bedded.block, whole).unwrap();
    let piece = ColliderDesc::box_shape(Vector3::new(HALF, HALF, 0.8 * HALF)).density(2600.0);
    let piece = bedded.world.attach_collider(bedded.block, piece).unwrap();
    bedded.world.bed_as(piece, &cut);
    bedded.world.wake_body(bedded.block);
    bedded.run(60);
    let drift = bedded.drift();
    assert!(drift < 0.01, "the piece moved {drift:.3} m");
}

/// A block let go of wholly under the ground and lifted till its top comes
/// out goes no higher than it was lifted.
#[test]
fn a_buried_block_lifted_into_the_open_is_not_thrown_out_of_the_ground() {
    let mut bedded = BeddedBlock::new();
    let under = Point3::new(0.0, -HALF - 0.05, 0.0);
    bedded
        .world
        .body_mut(bedded.block)
        .unwrap()
        .set_position(under);
    bedded.release();
    let lift: f32 = 1.5;
    let mass = bedded.world.body(bedded.block).unwrap().mass();
    bedded
        .world
        .apply_impulse(bedded.block, Vector3::new(0.0, lift * mass, 0.0));
    let mut highest = f32::MIN;
    for _ in 0..30 {
        bedded.step();
        highest = highest.max(bedded.position().y);
    }
    let rose = highest - under.y;
    assert!(rose > 0.08, "its top never came out: it rose {rose:.3} m");
    let lifted = lift * lift / (2.0 * 9.81);
    assert!(
        rose < lifted + 0.02,
        "lifted {lifted:.3} m, it rose {rose:.3}"
    );
}

/// A block that was never let go of in the ground, but begun in it, is
/// pushed out.
#[test]
fn a_block_begun_in_the_ground_is_pushed_out_of_it() {
    let mut bedded = BeddedBlock::new();
    bedded.world.remove_body(bedded.block);
    let block = bedded
        .world
        .create_body(RigidBodyDesc::dynamic().position(bedded.start));
    let _ = bedded.world.attach_collider(
        block,
        ColliderDesc::box_shape(Vector3::repeat(HALF)).density(2600.0),
    );
    bedded.world.wake_body(block);
    bedded.block = block;
    bedded.run(120);
    let resting_y = bedded.position().y;
    assert!(
        (resting_y - HALF).abs() < 0.02,
        "it came to rest at {resting_y:.3}, not on the ground at {HALF:.3}"
    );
}

/// Two blocks side by side in the ground, on one held body: one split off it
/// and let go stays where it stands, as it does let go with the whole.
#[test]
fn a_piece_split_off_in_the_ground_stays_where_it_stands() {
    for body_type in [BodyType::Static, BodyType::Dynamic] {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let held = world.create_body(RigidBodyDesc {
            body_type,
            ..RigidBodyDesc::dynamic()
                .position(Point3::new(0.0, HALF - BURIED, 0.0))
                .ignores_static(true)
        });
        let blocks = [-0.5f32, 0.5].map(|x| {
            let block = ColliderDesc::box_shape(Vector3::repeat(HALF))
                .density(2600.0)
                .offset_translation(Vector3::new(x, 0.0, 0.0));
            world.attach_collider(held, block).unwrap()
        });
        let traits = BodyTraits {
            body_type: BodyType::Dynamic,
            linear_damping: 0.0,
            angular_damping: 0.0,
            gravity_scale: 1.0,
            filter: CollisionFilter::default(),
            ignores_static: false,
        };
        let split = world.split_off(held, &blocks[..1], &[], traits).unwrap();
        world.set_ignores_static(held, false);
        world.set_body_type(held, BodyType::Dynamic);
        let before = [split.body, held].map(|body| world.body(body).unwrap().position());
        let ground = FlatQuadGeometry::new(10.0);
        let mut stepper = SequentialStepper::new(FIXED_DT, 12);
        for _ in 0..60 {
            let lines = &mut DebugLines::default();
            stepper.step(&mut world, FRAME_DT, &ground, &[], &[], lines);
        }
        for (body, at) in [split.body, held].into_iter().zip(before) {
            let moved = (world.body(body).unwrap().position() - at).norm();
            assert!(
                moved < 0.01,
                "off a {body_type:?} body it moved {moved:.3} m"
            );
        }
    }
}
