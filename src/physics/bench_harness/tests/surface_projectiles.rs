//! Small fast bodies thrown at triangles: none may go through.

use std::sync::Arc;

use nalgebra::{Point3, UnitQuaternion, Vector3};

use super::super::triangle_twin::{placed, Mesh};
use super::surface_scene::{Scene, Served, FRAME_DT};
use crate::collision::convex_hull::cube_hull;
use crate::physics::{ColliderDesc, Hit, RigidBodyDesc, RigidBodyHandle};

/// How deep a body may be pressed into the sheet for a moment by its own
/// tumble, m: its middle passes the sheet, and it is put back.
const PRESSED_IN: f32 = 0.1;

/// How a thrown body met the sheet.
struct Flight {
    /// The lowest its middle went, m above the sheet.
    lowest: f32,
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
    let mut scene = Scene::new(&Mesh::sheet(3.0, 12), pose, served, None, |_| {});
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
        hits: Vec::new(),
    };
    for _ in 0..(0.5 / FRAME_DT) as usize {
        scene.step();
        let at = placed().inverse() * scene.world.body(body).expect("the body").position();
        flight.lowest = flight.lowest.min(at.y);
        flight.hits.extend(scene.world.hits_on(body));
    }
    flight
}

/// A plate 2 cm thick, as a box and as a hull.
fn thin_plates() -> [(&'static str, ColliderDesc); 2] {
    let half = Vector3::new(0.15, 0.01, 0.1);
    [
        ("box", ColliderDesc::box_shape(half)),
        (
            "shard",
            ColliderDesc::convex_hull(Arc::new(cube_hull(half))),
        ),
    ]
}

/// Asserts that no plate of the family goes through the sheet at any speed.
fn thin_plates_are_stopped(served: Served) {
    for (name, collider) in thin_plates() {
        for speed in [20.0, 40.0, 80.0] {
            for k in 0..24 {
                let lowest = fly(served, &collider, speed, k).lowest;
                assert!(
                    lowest > -PRESSED_IN,
                    "{name} {k} at {speed} m/s went {lowest} m through"
                );
            }
        }
    }
}

#[test]
fn a_thin_plate_does_not_go_through_terrain() {
    thin_plates_are_stopped(Served::Terrain);
}
