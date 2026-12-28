//! The rooms of ways to be cleared for platforms (M6 to M9 of
//! `levels/rooms/`), each played from its start to its lit brazier.
//!
//! Platforms run to a timetable, so these scripts are written in seconds for
//! the player's own speed, and every step on the ground is
//! [`timed`](Beat::timed).

use nalgebra::{Point3, Vector3};

use crate::anim_viewer::{Beat, Script};

use super::scenario::{CameraRig, Judged, Scenario};

const M6: &str = "levels/rooms/m6_low_arch.level.ron";
const M7: &str = "levels/rooms/m7_stopped_lift.level.ron";
const M8: &str = "levels/rooms/m8_borrowed_bombs.level.ron";
const M9: &str = "levels/rooms/m9_solid_comes_to_you.level.ron";

pub fn catalogue() -> Vec<Scenario> {
    vec![
        m6_cut_and_ride(),
        m7_fetch_then_clear(),
        m8_borrow_a_bomb(),
        m9_bring_it_home(),
    ]
}

/// Walk towards `(x, z)` for `seconds`.
fn walk(seconds: f32, x: f32, z: f32) -> Beat {
    Beat::walk(seconds)
        .timed()
        .towards(Vector3::new(x, 0.0, z).normalize())
}

/// Run towards `(x, z)` for `seconds`.
fn run(seconds: f32, x: f32, z: f32) -> Beat {
    Beat::run(seconds)
        .timed()
        .towards(Vector3::new(x, 0.0, z).normalize())
}

/// Jump towards `(x, z)`, steering that way for `seconds`.
fn jump(seconds: f32, x: f32, z: f32) -> Beat {
    Beat::jump(seconds).towards(Vector3::new(x, 0.0, z).normalize())
}

/// M6: one grenade over the slot from the shore, and the next crossing.
fn m6_cut_and_ride() -> Scenario {
    Scenario {
        name: "room_m6_cut_and_ride",
        summary: "Room M6: open the wall over the slot from the shore, and ride through",
        level: M6,
        start: (16.0, 11.2),
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(0.5))
            .then(
                Beat::stand(20.3)
                    .throwing_at(Vector3::new(0.0, 0.12, 1.0))
                    .named("cut"),
            )
            .then(walk(0.6, 0.0, 1.0).named("aboard"))
            .then(Beat::stand(9.7).named("ride"))
            .then(run(1.5, 0.0, 1.0).named("off"))
            .then(walk(1.0, 0.0, 1.0).named("to the brazier"))
            .then(Beat::stand(2.0)),
        camera: CameraRig::side()
            .with_azimuth(60.0)
            .with_elevation(25.0)
            .with_distance(24.0)
            .watching(Point3::new(16.0, 11.0, 20.0)),
        judged: Judged::Objective,
    }
}

/// M7: by the stopped lift and its slab to the cave and back, then three
/// grenades from the island free the lift.
fn m7_fetch_then_clear() -> Scenario {
    Scenario {
        name: "room_m7_fetch_then_clear",
        summary:
            "Room M7: over the stopped lift to the solid and back, then clear the lift and ride up",
        level: M7,
        start: (15.3, 14.5),
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(0.5))
            .then(jump(1.0, 0.0, 1.0).named("onto the lift"))
            .then(walk(0.75, 0.0, 1.0))
            .then(Beat::stand(0.4))
            .then(jump(1.0, 1.0, 0.0).named("onto the slab"))
            .then(Beat::stand(0.3))
            .then(walk(0.7, 1.0, -0.1))
            .then(jump(1.5, 1.0, 0.0).named("to the cave"))
            .then(walk(0.6, 1.0, 0.0).named("take it"))
            .then(Beat::stand(0.4))
            .then(walk(0.75, -1.0, 0.0))
            .then(jump(1.6, -1.0, 0.0).named("back"))
            .then(Beat::stand(0.3))
            .then(walk(1.0, -1.0, 0.0).named("down to the lift"))
            .then(Beat::stand(0.4))
            .then(walk(0.2, -1.0, 0.0).named("down to the lift"))
            .then(Beat::stand(0.4))
            .then(walk(1.3, -0.1, -1.0).named("ashore"))
            .then(Beat::stand(0.3))
            .then(walk(0.8, -0.25, -1.0).named("ashore"))
            .then(Beat::stand(0.4))
            .then(
                Beat::stand(2.5)
                    .throwing_at(Vector3::new(2.8, 4.0, 5.8))
                    .named("cut"),
            )
            .then(
                Beat::stand(2.5)
                    .throwing_at(Vector3::new(3.0, 4.0, 5.8))
                    .named("cut"),
            )
            .then(
                Beat::stand(2.5)
                    .throwing_at(Vector3::new(2.6, 4.5, 5.8))
                    .named("cut"),
            )
            .then(walk(1.0, 0.3, 1.0).named("to the edge"))
            .then(Beat::stand(1.0))
            .then(jump(0.95, 0.0, 1.0).named("aboard"))
            .then(Beat::stand(0.25))
            .then(walk(0.12, 0.0, 1.0).named("aboard"))
            .then(Beat::stand(1.75))
            .then(walk(1.2, 0.0, 1.0).named("off"))
            .then(walk(1.6, -0.6, 1.0).named("to the brazier"))
            .then(Beat::stand(2.0)),
        camera: CameraRig::side()
            .with_azimuth(15.0)
            .with_elevation(8.0)
            .with_distance(26.0)
            .watching(Point3::new(20.0, 14.0, 18.0)),
        judged: Judged::Objective,
    }
}

/// M8: from behind the wall to the brow for the first bomb, and back behind
/// the wall until the platform comes by.
fn m8_borrow_a_bomb() -> Scenario {
    Scenario {
        name: "room_m8_borrow_a_bomb",
        summary: "Room M8: have the piper bomb the column, wait behind the wall for the platform, and ride over",
        level: M8,
        start: (16.4, 17.4),
        yaw: 0.0,
        script: Script::new()
            .then(walk(0.6, -0.7, 1.9).named("to the brow"))
            .then(Beat::stand(3.6).named("stand for the piper"))
            .then(walk(0.75, 0.4, -0.9).named("behind the wall"))
            .then(Beat::stand(6.2).named("wait for the platform"))
            .then(walk(0.7, -0.3, -1.0).named("aboard"))
            .then(Beat::stand(6.5).named("ride"))
            .then(walk(1.0, 1.0, 0.4).named("ashore"))
            .then(walk(1.0, 0.3, 1.0).named("to the brazier"))
            .then(Beat::stand(3.0)),
        camera: CameraRig::side()
            .with_azimuth(160.0)
            .with_elevation(25.0)
            .with_distance(34.0)
            .watching(Point3::new(22.0, 8.0, 18.0)),
        judged: Judged::Objective,
    }
}

/// M9: the slab and the wall from home, the block from the islet, and home
/// again to meet the solid.
fn m9_bring_it_home() -> Scenario {
    Scenario {
        name: "room_m9_bring_it_home",
        summary:
            "Room M9: clear the lift, the wall and the block, and take the solid as it comes in",
        level: M9,
        start: (34.0, 11.2),
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(0.5))
            .then(
                Beat::stand(3.0)
                    .throwing_at(Vector3::new(-12.7, 7.5, 18.8))
                    .named("the slab"),
            )
            .then(
                Beat::stand(10.3)
                    .throwing_at(Vector3::new(0.0, 0.12, 1.0))
                    .named("the wall"),
            )
            .then(walk(0.6, 0.0, 1.0).named("aboard"))
            .then(Beat::stand(6.5).named("ride"))
            .then(walk(1.1, 0.0, 1.0).named("off"))
            .then(Beat::stand(0.6))
            .then(
                Beat::stand(12.1)
                    .throwing_at(Vector3::new(-19.0, 18.0, 23.6))
                    .named("the block"),
            )
            .then(walk(0.9, 0.0, -1.0).named("aboard"))
            .then(Beat::stand(6.6).named("ride home"))
            .then(walk(1.2, 0.0, -1.0).named("ashore"))
            .then(walk(5.1, -1.0, 0.0).named("along the shore"))
            .then(Beat::stand(23.6).named("wait for the solid"))
            .then(walk(1.35, 0.0, 1.0).named("take it"))
            .then(walk(1.9, -0.1, -1.0).named("back"))
            .then(walk(0.8, -1.0, -0.1).named("to the brazier"))
            .then(Beat::stand(2.0)),
        camera: CameraRig::side()
            .with_azimuth(60.0)
            .with_elevation(35.0)
            .with_distance(50.0)
            .watching(Point3::new(20.0, 11.0, 32.0)),
        judged: Judged::Objective,
    }
}
