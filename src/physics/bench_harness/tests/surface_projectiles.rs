//! Small fast bodies thrown at triangles: none may go through.

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, UnitQuaternion, Vector3};

use super::super::triangle_twin::{placed, Mesh};
use super::surface_scene::{Scene, Served, FRAME_DT};
use crate::collision::convex_hull::cube_hull;
use crate::physics::{ColliderDesc, Hit, PhysicsConfig, RigidBodyDesc, RigidBodyHandle};

/// Half the side of the sheet bodies are thrown at, m.
const SHEET: f32 = 3.0;

/// How a thrown body met the sheet, while it was over it.
struct Flight {
    /// The lowest its middle went, m above the sheet.
    lowest: f32,
    /// Where its middle was at the end, m above the sheet.
    last: f32,
    /// Every hit it made, in order.
    hits: Vec<Hit>,
}

/// `collider` thrown down at a sheet, the `k`th of a family that starts
/// where a frame's end falls elsewhere on its path, turned another way.
fn throw(
    served: Served,
    collider: &ColliderDesc,
    speed: f32,
    k: usize,
) -> (Scene, RigidBodyHandle) {
    let pose = placed();
    let mut scene = Scene::new(&Mesh::sheet(SHEET, 12), pose, served, None, |_| {});
    let body = scene.world.create_body(
        RigidBodyDesc::dynamic()
            .position(pose * Point3::new(0.1, 1.0 + 0.037 * k as f32, 0.07))
            .rotation(UnitQuaternion::from_euler_angles(
                0.4 * (k % 5) as f32,
                0.3,
                0.2 * (k % 3) as f32,
            ))
            .linear_velocity(Vector3::new(0.2, -1.0, 0.1) * speed),
    );
    scene.world.attach_collider(body, collider.clone());
    scene.world.wake_body(body);
    (scene, body)
}

fn fly(served: Served, collider: &ColliderDesc, speed: f32, k: usize) -> Flight {
    let (mut scene, body) = throw(served, collider, speed, k);
    let mut flight = Flight {
        lowest: f32::MAX,
        last: f32::MAX,
        hits: Vec::new(),
    };
    for _ in 0..(0.5 / FRAME_DT) as usize {
        scene.step();
        let at = placed().inverse() * scene.world.body(body).expect("the body").position();
        if at.x.abs().max(at.z.abs()) > SHEET - 0.2 {
            break;
        }
        flight.last = at.y;
        flight.lowest = flight.lowest.min(at.y);
        flight.hits.extend(scene.world.hits_on(body));
    }
    flight
}

/// Half a plate's sides, m.
const PLATE: Vector3<f32> = Vector3::new(0.15, 0.01, 0.1);

/// The plate, 2 cm thick, as a box and as a hull.
fn thin_plates() -> [(&'static str, ColliderDesc); 2] {
    [
        ("box", ColliderDesc::box_shape(PLATE)),
        (
            "shard",
            ColliderDesc::convex_hull(Arc::new(cube_hull(PLATE))),
        ),
    ]
}

/// Asserts that no plate of the family goes through the sheet at any speed.
/// One that tumbles on one end may carry its middle past the sheet for a
/// moment, never further than the plate reaches, and comes back out.
fn thin_plates_are_stopped(served: Served) {
    for (name, collider) in thin_plates() {
        for speed in [20.0, 40.0, 80.0] {
            for k in 0..24 {
                let flight = fly(served, &collider, speed, k);
                assert!(
                    flight.lowest > -PLATE.norm() && flight.last > 0.0,
                    "{name} {k} at {speed} m/s went to {} m and ended at {} m",
                    flight.lowest,
                    flight.last
                );
            }
        }
    }
}

#[test]
fn a_thin_plate_does_not_go_through_terrain() {
    thin_plates_are_stopped(Served::Terrain);
}

#[test]
fn a_thin_plate_does_not_go_through_a_surface() {
    thin_plates_are_stopped(Served::Body);
}

/// A 5 cm ball thrown at a surface at any speed is turned back, and strikes
/// it once: one hit, on the surface's body, as fast as it came.
#[test]
fn a_fast_ball_strikes_a_surface_once_and_does_not_go_through() {
    let ball = ColliderDesc::sphere(0.05);
    for speed in [10.0, 20.0, 40.0, 80.0] {
        for k in 0..24 {
            let flight = fly(Served::Body, &ball, speed, k);
            assert!(
                flight.lowest > 0.0,
                "ball {k} at {speed} m/s went to {} m",
                flight.lowest
            );
            let [hit] = flight.hits[..] else {
                panic!("ball {k} at {speed} m/s: hits {:?}", flight.hits);
            };
            assert!(
                hit.body_a.is_some(),
                "the hit names the surface's body: {hit:?}"
            );
            // It fell from its start to the sheet besides.
            let fall = 1.0 + 0.037 * k as f32;
            let arrival = (speed * speed + 2.0 * 9.81 * fall).sqrt();
            assert!(
                (hit.approach - arrival).abs() < 0.03 * arrival,
                "ball {k} at {speed} m/s closed at {}, not {arrival}",
                hit.approach
            );
        }
    }
}

/// Where a thrown body goes is the same whether the triangles are a body's
/// surface or terrain, whatever its shape.
#[test]
fn a_thrown_body_flies_off_a_surface_as_off_the_same_triangles_as_terrain() {
    let mut shapes = vec![
        ("ball", ColliderDesc::sphere(0.05)),
        ("rod", ColliderDesc::capsule(0.15, 0.04)),
    ];
    shapes.extend(thin_plates());
    for (name, collider) in shapes {
        // Terrain with no material of its own leaves a collider its own; a
        // body's is combined with it. These combine to the same.
        let collider = collider.friction(0.6);
        for speed in [20.0, 40.0, 80.0] {
            for k in 0..6 {
                let mut scenes = [Served::Body, Served::Terrain]
                    .map(|served| throw(served, &collider, speed, k));
                let frames = first_struck(&mut scenes[0]);
                assert_eq!(frames, first_struck(&mut scenes[1]), "{name} {k} {speed}");
                let [on_body, on_terrain] = scenes.map(|(scene, body)| {
                    let body = scene.world.body(body).expect("the body");
                    (body.position(), body.linear_velocity())
                });
                let apart = (on_body.0 - on_terrain.0).norm();
                let faster = (on_body.1 - on_terrain.1).norm();
                assert!(
                    apart < 0.005 && faster < 0.02 * speed,
                    "{name} {k} at {speed} m/s: {on_body:?} off the surface, \
                     {on_terrain:?} off terrain"
                );
            }
        }
    }
}

/// Steps until the thrown body first strikes something; how many frames.
fn first_struck((scene, body): &mut (Scene, RigidBodyHandle)) -> usize {
    (1..60)
        .find(|_| {
            scene.step();
            scene.world.hits_on(*body).next().is_some()
        })
        .expect("it strikes the sheet")
}

/// A ball skimming fast over a sheet of 48 × 48 cells goes as it goes over a
/// sheet of one: the edges between triangles neither stop it, throw it up nor
/// hold it back where a step began.
#[test]
fn a_ball_skims_over_seams_unchecked() {
    let start = Point3::new(-5.0, 0.05, -0.3);
    let skim = |cells| {
        let sheet = Mesh::sheet(6.0, cells);
        let mut scene = Scene::new(&sheet, placed(), Served::Body, None, |_| {});
        let body = scene.world.create_body(
            RigidBodyDesc::dynamic()
                .position(placed() * start)
                .linear_velocity(placed() * Vector3::new(20.0, -0.5, 1.0)),
        );
        let ball = ColliderDesc::sphere(0.05).friction(0.0).restitution(0.0);
        scene.world.attach_collider(body, ball);
        scene.world.wake_body(body);
        (0..27)
            .map(|_| {
                scene.step();
                placed().inverse() * scene.world.body(body).expect("the ball").position()
            })
            .collect::<Vec<_>>()
    };
    let (seamed, whole) = (skim(48), skim(1));
    for (frame, (seamed, whole)) in seamed.iter().zip(&whole).enumerate() {
        assert!(
            (seamed - whole).norm() < 0.01,
            "frame {frame}: at {seamed:?} over seams, {whole:?} over none"
        );
        assert!(seamed.y > 0.02, "frame {frame}: sank to {seamed:?}");
    }
    let gone = seamed[26].x - start.x;
    assert!(gone > 8.0, "it went only {gone} m");
}

/// A rod turned on its body flies, and strikes, as one turned with its body,
/// wherever on its path a frame ends.
#[test]
fn a_collider_turned_on_its_body_is_swept_as_it_is_turned() {
    let upright = UnitQuaternion::identity();
    let turn = UnitQuaternion::from_euler_angles(0.0, 0.0, 1.2);
    let rod = || ColliderDesc::capsule(0.5, 0.05).restitution(0.0);
    for served in [Served::Body, Served::Terrain] {
        for k in 0..12 {
            let heights = [(turn, rod()), (upright, rod().offset_rotation(turn))].map(
                |(rotation, collider)| {
                    let start = placed() * Point3::new(0.1, 2.0 + 0.11 * k as f32, 0.07);
                    let mut scene =
                        Scene::new(&Mesh::sheet(3.0, 12), placed(), served, None, |_| {});
                    let body = scene.world.create_body(
                        RigidBodyDesc::dynamic()
                            .position(start)
                            .rotation(rotation)
                            .linear_velocity(Vector3::new(0.0, -120.0, 0.0)),
                    );
                    scene.world.attach_collider(body, collider);
                    scene.world.wake_body(body);
                    let mut thrown = (scene, body);
                    first_struck(&mut thrown);
                    thrown.0.world.body(body).expect("the rod").position().y
                },
            );
            assert!(
                (heights[0] - heights[1]).abs() < 0.01,
                "{served:?} {k}: struck at {} m turned with its body, {} m turned on it",
                heights[0],
                heights[1]
            );
        }
    }
}

/// How far a body slides along `sheet` in 0.4 s, and how high its middle gets
/// above the sheet's plane, let go `height` above it 9.5 m from the middle.
fn slide(
    sheet: &Mesh,
    pose: Isometry3<f32>,
    served: Served,
    (collider, height): (&ColliderDesc, f32),
    speed: f32,
    configure: impl FnOnce(&mut PhysicsConfig),
) -> (f32, f32) {
    let mut scene = Scene::new(sheet, pose, served, None, configure);
    let start = Point3::new(-9.5, height, -0.63);
    let body = scene.world.create_body(
        RigidBodyDesc::dynamic()
            .position(pose * start)
            .rotation(pose.rotation)
            .linear_velocity(pose * Vector3::new(speed, 0.0, 0.0)),
    );
    let collider = collider.clone().friction(0.0).restitution(0.0);
    scene.world.attach_collider(body, collider);
    scene.world.wake_body(body);
    let mut at = start;
    let mut highest = height;
    for _ in 0..24 {
        scene.step();
        at = pose.inverse() * scene.world.body(body).expect("the body").position();
        highest = highest.max(at.y);
    }
    (at.x - start.x, highest)
}

/// Bodies 20 cm across, and how high the middle of each rests.
fn sliders() -> [(&'static str, ColliderDesc, f32); 3] {
    let half = Vector3::repeat(0.1);
    [
        ("cube", ColliderDesc::box_shape(half), 0.1),
        (
            "hull",
            ColliderDesc::convex_hull(Arc::new(cube_hull(half))),
            0.1,
        ),
        ("capsule", ColliderDesc::capsule(0.2, 0.1), 0.2),
    ]
}

/// A fast body slides over a flat sheet's triangles as far as its speed takes
/// it, less what the air and its own weight along the slope take, and stays
/// down, however the sheet is turned and tilted.
#[test]
fn a_fast_body_slides_along_triangles_unchecked() {
    let sheet = Mesh::sheet(9.9, 40);
    let tilted = |roll, pitch| {
        let turn = UnitQuaternion::from_euler_angles(roll, 0.7, pitch);
        Isometry3::from_parts(placed().translation, turn)
    };
    for pose in [placed(), tilted(0.0, 0.35), tilted(0.35, 0.0)] {
        for served in [Served::Terrain, Served::Body] {
            for (name, collider, rests) in &sliders() {
                for speed in [20.0, 30.0, 40.0] {
                    let (gone, highest) =
                        slide(&sheet, pose, served, (collider, *rests), speed, |_| {});
                    assert!(
                        gone > 0.93 * speed * 0.4 && highest < rests + 0.02,
                        "{name} at {speed} m/s, {served:?}, {:?}: {gone} m along, {highest} m up",
                        pose.rotation.euler_angles()
                    );
                }
            }
        }
    }
}

/// Over ground that rolls, each face tilted a little from the next, a fast
/// body goes as it goes with nothing swept: it is never off the ground's
/// contacts for long enough to need it, and the rise ahead does not throw it.
#[test]
fn a_fast_body_slides_over_rolling_ground() {
    let mut rolling = Mesh::sheet(9.9, 40);
    for v in &mut rolling.vertices {
        v.y = 0.2 * (0.6 * (v.x + 9.5)).sin() * (0.5 * v.z).cos();
    }
    let unswept = |config: &mut PhysicsConfig| {
        config.ccd_threshold = f32::MAX;
        config.ccd_frame_coverage = f32::MAX;
    };
    for served in [Served::Terrain, Served::Body] {
        for (name, collider, rests) in &sliders() {
            let from = (collider, rests + 0.02);
            let (gone, highest) = slide(&rolling, placed(), served, from, 20.0, |_| {});
            let (free, peak) = slide(&rolling, placed(), served, from, 20.0, unswept);
            assert!(
                gone > 0.95 * free && highest < peak + 0.1,
                "{name}, {served:?}: {gone} m along and {highest} m up, \
                 {free} m and {peak} m unswept"
            );
        }
    }
}

/// A thin rod that strikes with one end is stopped with the rest of it still
/// to come down, and slower than what is swept for its speed. It is swept on,
/// so its middle does not follow its end through.
#[test]
fn a_body_stopped_by_an_impact_is_swept_for_the_rest_of_that_frame() {
    let rod = ColliderDesc::capsule(0.15, 0.02);
    for served in [Served::Terrain, Served::Body] {
        for speed in [40.0, 80.0] {
            for k in 0..80 {
                let lowest = fly(served, &rod, speed, k).lowest;
                assert!(
                    lowest > -0.15,
                    "{served:?} {k} at {speed} m/s went to {lowest} m"
                );
            }
        }
    }
}
