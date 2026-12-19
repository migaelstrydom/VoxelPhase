//! Outcrops underfoot, in the test arena's garden: through the two glazed
//! arches of the landmark dome, whose glass the body's walk bursts, and up
//! and over a dome as high as the body.

use std::f32::consts::FRAC_PI_2;

use nalgebra::Vector3;

use crate::anim_viewer::{Beat, Script};

use super::scenario::{CameraRig, Judged, Scenario};

const ARENA: &str = "levels/test_arena.level.ron";
const EAST: Vector3<f32> = Vector3::new(1.0, 0.0, 0.0);
const NORTH: Vector3<f32> = Vector3::new(0.0, 0.0, 1.0);

pub fn catalogue() -> Vec<Scenario> {
    vec![doorway(), over()]
}

/// Walk at the landmark dome's near arch, through the hollow inside and out
/// by the arch opposite.
fn doorway() -> Scenario {
    Scenario {
        name: "outcrop_doorway",
        summary: "Walk in by one glazed arch of the big dome and out by the other",
        level: ARENA,
        start: (-5.7, 47.5),
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(0.3))
            .then(Beat::walk(3.5).towards(NORTH).named("through"))
            .then(Beat::stand(0.5)),
        camera: CameraRig::three_quarter().with_distance(9.0),
        judged: Judged::Motion,
    }
}

/// Hop onto the hollow dome from beside it, across its crown and off its
/// far side.
fn over() -> Scenario {
    Scenario {
        name: "outcrop_over",
        summary: "Hop onto a dome and walk over it",
        level: ARENA,
        start: (-15.7, 37.2),
        yaw: FRAC_PI_2,
        script: Script::new()
            .then(Beat::stand(0.3))
            .then(Beat::hop(0.3))
            .then(Beat::walk(0.25).towards(EAST).named("onto it"))
            .then(Beat::stand(1.0).named("on it"))
            .then(Beat::walk(1.0).towards(EAST).named("over"))
            .then(Beat::stand(0.5)),
        camera: CameraRig::side().with_distance(6.0),
        judged: Judged::Motion,
    }
}
