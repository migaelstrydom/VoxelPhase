//! The rooms of ways to be cleared for platforms (M6 to M9 of
//! `levels/rooms/`), each played from its start to its lit brazier.
//!
//! Platforms run to a timetable of their own, so a beat here waits for a
//! platform to come, or for the character to get somewhere, and its seconds
//! are the longest it waits ([`Cue`]). Only a jump, a throw and a pause are
//! just seconds. They are the player's own: every step on the ground is
//! [`timed`](Beat::timed).

use nalgebra::{Point3, Vector3};

use crate::anim_viewer::{Beat, Cue, Script};

use super::scenario::{CameraRig, Judged, Scenario};

const M6: &str = "levels/rooms/m6_low_arch.level.ron";
const M7: &str = "levels/rooms/m7_stopped_lift.level.ron";
const M8: &str = "levels/rooms/m8_borrowed_bombs.level.ron";
const M9: &str = "levels/rooms/m9_solid_comes_to_you.level.ron";

/// The longest a wait for a platform lasts, s: more than any of them takes to
/// come round.
const ROUND: f32 = 40.0;
/// The longest a walk lasts, s, over what it needs at the player's pace.
const DAWDLE: f32 = 1.5;
/// The player's walk and run on level ground, m/s, near enough to say how
/// long a leg may take.
const WALK: f32 = 3.5;
const RUN: f32 = 6.0;

pub fn catalogue() -> Vec<Scenario> {
    vec![
        m6_cut_and_ride(),
        m7_fetch_then_clear(),
        m8_borrow_a_bomb(),
        m9_bring_it_home(),
    ]
}

/// A leg over the ground from `from` to `to`, both `(x, z)`: the way it goes,
/// its length and where it ends.
fn leg(from: (f32, f32), to: (f32, f32)) -> (Vector3<f32>, f32, Cue) {
    let way = Vector3::new(to.0 - from.0, 0.0, to.1 - from.1);
    let end = Cue::AsFarAs(Point3::new(to.0, 0.0, to.1));
    (way.normalize(), way.norm(), end)
}

/// Walk the way from `from` to `to`, `(x, z)`, until level with `to`.
fn walk(from: (f32, f32), to: (f32, f32)) -> Beat {
    let (way, length, end) = leg(from, to);
    Beat::walk(length / WALK + DAWDLE)
        .timed()
        .towards(way)
        .until(end)
}

/// Run the way from `from` to `to`, `(x, z)`, until level with `to`.
fn run(from: (f32, f32), to: (f32, f32)) -> Beat {
    let (way, length, end) = leg(from, to);
    Beat::run(length / RUN + DAWDLE)
        .timed()
        .towards(way)
        .until(end)
}

/// Jump towards `(x, z)`, steering that way for `seconds`.
fn jump(seconds: f32, x: f32, z: f32) -> Beat {
    Beat::jump(seconds).towards(Vector3::new(x, 0.0, z).normalize())
}

/// Throw towards `(x, y, z)`, and stand for `seconds`.
fn throw(seconds: f32, x: f32, y: f32, z: f32) -> Beat {
    Beat::stand(seconds).throwing_at(Vector3::new(x, y, z))
}

/// Stand until a platform bound for its stop at `(x, y, z)` has `away` metres
/// still to go.
fn await_platform(away: f32, x: f32, y: f32, z: f32) -> Beat {
    let stop = Point3::new(x, y, z);
    Beat::stand(ROUND).until(Cue::PlatformDue { stop, away })
}

/// M6: one grenade over the slot from the shore, and the next crossing.
fn m6_cut_and_ride() -> Scenario {
    let start = (16.0, 11.2);
    Scenario {
        name: "room_m6_cut_and_ride",
        summary: "Room M6: open the wall over the slot from the shore, and ride through",
        level: M6,
        start,
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(0.5))
            .then(throw(4.0, 0.0, 0.12, 1.0).named("cut"))
            .then(await_platform(0.6, 16.0, 9.85, 13.6).named("wait for it"))
            .then(walk(start, (16.0, 13.4)).named("aboard"))
            .then(await_platform(1.0, 16.0, 9.85, 33.4).named("ride"))
            .then(run((16.0, 33.4), (16.0, 37.0)).named("off"))
            .then(walk((16.0, 37.0), (16.0, 40.0)).named("to the brazier"))
            .then(Beat::stand(2.0)),
        camera: CameraRig::side()
            .with_azimuth(60.0)
            .with_elevation(25.0)
            .with_distance(24.0)
            .watching(Point3::new(16.0, 11.0, 20.0)),
        judged: Judged::Objective,
    }
}

/// M7: by the stopped lift and its slab to the cave and back, then four
/// grenades from the island free the lift, the last at the stump of the slab's
/// arm, on which it could wedge. The lift is boarded at the foot of its run,
/// so the jump sets off while it still comes down.
fn m7_fetch_then_clear() -> Scenario {
    let start = (15.3, 14.5);
    Scenario {
        name: "room_m7_fetch_then_clear",
        summary:
            "Room M7: over the stopped lift to the solid and back, then clear the lift and ride up",
        level: M7,
        start,
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(0.5))
            .then(jump(0.9, 0.0, 1.0).named("onto the lift"))
            .then(walk((15.3, 16.2), (15.3, 18.0)))
            .then(Beat::stand(0.4))
            .then(jump(1.0, 1.0, 0.0).named("onto the slab"))
            .then(Beat::stand(0.3))
            .then(walk((18.3, 18.35), (30.4, 18.1)).named("along the tongue"))
            .then(jump(1.5, 1.0, 0.0).named("to the cave"))
            .then(walk((35.6, 18.1), (37.1, 18.1)).named("take it"))
            .then(Beat::stand(0.4))
            .then(walk((37.1, 18.1), (35.7, 18.1)))
            .then(jump(1.6, -1.0, 0.0).named("back"))
            .then(Beat::stand(0.3))
            .then(walk((29.8, 18.1), (16.6, 18.1)).named("back along it"))
            .then(Beat::stand(0.4))
            .then(walk((16.4, 18.1), (15.6, 18.1)).named("down to the lift"))
            .then(Beat::stand(0.6))
            .then(walk((15.0, 18.0), (14.6, 14.0)).named("ashore"))
            .then(Beat::stand(0.3))
            .then(walk((14.6, 13.8), (14.2, 11.3)).named("ashore"))
            .then(Beat::stand(0.4))
            .then(throw(2.5, 2.8, 4.0, 5.8).named("cut"))
            .then(throw(2.5, 3.0, 4.0, 5.8).named("cut"))
            .then(throw(2.5, 2.6, 4.5, 5.8).named("cut"))
            .then(throw(3.0, 2.4, 3.6, 8.9).named("cut the stump"))
            .then(walk((14.1, 11.1), (15.5, 14.2)).named("to the edge"))
            .then(await_platform(1.4, 16.0, 12.35, 18.0).named("wait for it"))
            .then(jump(0.9, 0.0, 1.0).named("aboard"))
            .then(walk((15.5, 16.4), (14.9, 17.4)).named("aboard"))
            .then(await_platform(0.7, 16.0, 18.85, 18.0).named("ride"))
            .then(walk((14.9, 17.4), (14.9, 21.0)).named("off"))
            .then(walk((14.9, 21.0), (12.7, 24.7)).named("to the brazier"))
            .then(Beat::stand(2.0)),
        camera: CameraRig::side()
            .with_azimuth(15.0)
            .with_elevation(8.0)
            .with_distance(34.0)
            .watching(Point3::new(25.0, 14.0, 18.0)),
        judged: Judged::Objective,
    }
}

/// M8: from behind the wall to the brow for the first bomb, and back behind
/// the wall until the platform comes by.
fn m8_borrow_a_bomb() -> Scenario {
    let start = (16.4, 17.4);
    Scenario {
        name: "room_m8_borrow_a_bomb",
        summary: "Room M8: have the piper bomb the column, wait behind the wall for the platform, and ride over",
        level: M8,
        start,
        yaw: 0.0,
        script: Script::new()
            .then(walk(start, (15.7, 19.3)).named("to the brow"))
            .then(Beat::stand(3.6).named("stand for the piper"))
            .then(walk((15.7, 19.4), (16.7, 17.2)).named("behind the wall"))
            .then(await_platform(1.2, 15.5, 9.85, 14.3).named("wait for it"))
            .then(walk((16.7, 17.1), (16.0, 14.8)).named("aboard"))
            .then(await_platform(1.0, 35.7, 4.85, 14.3).named("ride"))
            .then(walk((35.7, 14.0), (38.0, 14.9)).named("ashore"))
            .then(walk((38.0, 14.9), (38.8, 17.6)).named("to the brazier"))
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
/// again to meet the solid at its dock. Its platform may have been turned by
/// the blast and stand off the dock by a corner, so the pilot walks on until
/// it has the solid, however far out that is.
fn m9_bring_it_home() -> Scenario {
    let start = (34.0, 11.2);
    Scenario {
        name: "room_m9_bring_it_home",
        summary:
            "Room M9: clear the lift, the wall and the block, and take the solid as it comes in",
        level: M9,
        start,
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(0.5))
            .then(throw(3.0, -12.7, 7.5, 18.8).named("the slab"))
            .then(throw(4.0, 0.0, 0.12, 1.0).named("the wall"))
            .then(await_platform(0.8, 34.0, 9.85, 13.6).named("wait for it"))
            .then(walk(start, (34.0, 13.6)).named("aboard"))
            .then(await_platform(1.0, 34.0, 9.85, 33.4).named("ride"))
            .then(walk((34.0, 33.4), (34.0, 35.6)).named("off"))
            .then(Beat::stand(0.6))
            .then(throw(4.0, -19.0, 18.0, 23.6).named("the block"))
            .then(await_platform(0.8, 34.0, 9.85, 33.4).named("wait for it"))
            .then(walk((34.0, 35.8), (34.0, 33.2)).named("aboard"))
            .then(await_platform(1.0, 34.0, 9.85, 13.6).named("ride home"))
            .then(walk((34.0, 13.0), (34.0, 9.0)).named("ashore"))
            .then(walk((34.0, 8.8), (16.2, 8.8)).named("along the shore"))
            .then(walk((16.0, 8.8), (16.0, 11.2)).named("to the dock"))
            .then(await_platform(1.2, 16.0, 9.85, 13.6).named("wait for the solid"))
            .then(
                Beat::walk(DAWDLE)
                    .timed()
                    .towards(Vector3::z())
                    .until(Cue::SolidsTaken)
                    .named("take it"),
            )
            .then(walk((16.0, 13.0), (15.6, 10.0)).named("back"))
            .then(walk((15.6, 9.8), (14.0, 9.0)).named("to the brazier"))
            .then(Beat::stand(2.0)),
        camera: CameraRig::side()
            .with_azimuth(60.0)
            .with_elevation(35.0)
            .with_distance(50.0)
            .watching(Point3::new(20.0, 11.0, 32.0)),
        judged: Judged::Objective,
    }
}
