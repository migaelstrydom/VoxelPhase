//! The Cavalcade (`levels/cavalcade.level.ron`): a fish boarded from the quay
//! as the parade passes, ridden a whole lap, and run along and leapt from at
//! the end of the straight onto the dome's rock, and in through its glass; and
//! the way from the landing's edge past its bell-carrier to the brazier.
//!
//! The parade starts with the level and keeps its own time, so each script
//! waits for the first fish of it. As in play, run them with `--track`.

use nalgebra::Vector3;

use crate::anim_viewer::{Beat, Cue, Script};

use super::moves::run;
use super::scenario::{CameraRig, Judged, Scenario};

const CAVALCADE: &str = "levels/cavalcade.level.ron";
/// Off the quay, across the parade's way.
const OUT: Vector3<f32> = Vector3::new(1.0, 0.0, 0.0);
/// Along the first straight, towards the dome.
const ALONG: Vector3<f32> = Vector3::new(0.0, 0.0, -1.0);
/// On the quay's edge, a stride back, short of where the straight is halfway.
const QUAY_EDGE: (f32, f32) = (-20.9, 4.0);
/// Facing off the quay.
const FACING_OUT: f32 = std::f32::consts::FRAC_PI_2;
/// On the landing where a fish lets its rider off, the bell-carrier before
/// them; beside it, as they go round; and before the brazier.
const LANDING: (f32, f32) = (22.0, 2.0);
const ROUND_THE_BELL: (f32, f32) = (30.0, 3.0);
const BY_THE_BRAZIER: (f32, f32) = (33.0, -1.5);

pub fn catalogue() -> Vec<Scenario> {
    vec![ride(), leap(), landing()]
}

/// Waits for the first fish and jumps onto it at a run: a walking jump gets
/// there with little to spare.
fn boarding() -> Script {
    Script::new()
        .then(Beat::stand(3.0).named("wait"))
        .then(Beat::run(0.2).towards(OUT).named("run-up"))
        .then(Beat {
            sprint: true,
            ..Beat::jump(1.05).towards(OUT).named("board")
        })
}

/// Round the whole lap standing still, which takes some 36 s: both bends and
/// both dips.
fn ride() -> Scenario {
    Scenario {
        name: "cavalcade_ride",
        summary: "Cavalcade: jump onto the first fish from the quay and stand on it for a lap",
        level: CAVALCADE,
        start: QUAY_EDGE,
        yaw: FACING_OUT,
        script: boarding().then(Beat::stand(38.0).named("ride")),
        camera: CameraRig::three_quarter()
            .with_distance(9.0)
            .with_elevation(24.0),
        judged: Judged::Motion,
    }
}

/// Along the fish at a run as the straight ends, off it onto the dome's rock,
/// and on through the glass of the arch.
fn leap() -> Scenario {
    Scenario {
        name: "cavalcade_leap",
        summary: "Cavalcade: board a fish, leap off it onto the dome's rock and burst in",
        level: CAVALCADE,
        start: QUAY_EDGE,
        yaw: FACING_OUT,
        script: boarding()
            .then(Beat::stand(4.2).named("ride"))
            .then(Beat::run(0.2).towards(ALONG).named("run along"))
            .then(Beat::jump(1.4).towards(ALONG).named("leap"))
            .then(Beat::run(1.2).towards(ALONG).named("burst in"))
            .then(Beat::stand(1.0).named("inside")),
        camera: CameraRig::three_quarter()
            .with_azimuth(40.0)
            .with_distance(10.0),
        judged: Judged::Motion,
    }
}

/// Over the bell-carrier's ring where they stand, and round it to the brazier.
fn landing() -> Scenario {
    let ring = Cue::Shock { within: 2.4 };
    Scenario {
        name: "cavalcade_landing",
        summary: "Cavalcade: jump the bell-carrier's ring on the landing, and go round it",
        level: CAVALCADE,
        start: LANDING,
        yaw: FACING_OUT,
        script: Script::new()
            .then(Beat::stand(12.0).named("wait").until(ring))
            .then(Beat::hop(1.4).named("jump"))
            .then(run(LANDING, ROUND_THE_BELL).named("round"))
            .then(run(ROUND_THE_BELL, BY_THE_BRAZIER).named("to the brazier"))
            .then(Beat::stand(1.0).named("there")),
        camera: CameraRig::three_quarter().with_distance(12.0),
        judged: Judged::Encounter,
    }
}
