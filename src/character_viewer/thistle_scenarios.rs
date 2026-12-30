//! The flying thistle (`levels/thistle_strait.level.ron`) ridden across its
//! strait: wait on the south cliff, hop onto it as it comes in, walk to its
//! middle, ride it over and hop off onto the north cliff.

use nalgebra::{Point3, Vector3};

use crate::anim_viewer::{Beat, Cue, Script};

use super::scenario::{CameraRig, Judged, Scenario};

const STRAIT: &str = "levels/thistle_strait.level.ron";
const NORTH: Vector3<f32> = Vector3::new(0.0, 0.0, 1.0);
/// Where the ferry turns round, at the south cliff and at the north.
const SOUTH_STOP: Point3<f32> = Point3::new(0.0, 4.85, -8.5);
const NORTH_STOP: Point3<f32> = Point3::new(0.0, 4.85, 8.5);

pub fn catalogue() -> Vec<Scenario> {
    vec![thistle_ride()]
}

fn thistle_ride() -> Scenario {
    let due = |stop| Cue::PlatformDue { stop, away: 1.5 };
    Scenario {
        name: "thistle_ride",
        summary: "Thistle Strait: hop onto the thistle from the south cliff, ride it over, hop off",
        level: STRAIT,
        start: (0.0, -11.4),
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(20.0).until(due(SOUTH_STOP)).named("wait"))
            .then(Beat::jump(0.9).towards(NORTH).named("board"))
            .then(Beat::stand(20.0).until(due(NORTH_STOP)).named("ride"))
            .then(Beat::walk(0.2).towards(NORTH).named("run-up off"))
            .then(Beat::jump(1.1).towards(NORTH).named("alight"))
            .then(Beat::stand(1.5).named("ashore")),
        camera: CameraRig::three_quarter()
            .with_distance(8.0)
            .with_elevation(26.0),
        judged: Judged::Motion,
    }
}
