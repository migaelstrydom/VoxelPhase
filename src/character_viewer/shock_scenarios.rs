//! The bell-carrier's slam (`creature::Slam`) and the ring of shock it sets
//! off (`creature::ShockRing`): on its own lawn, stood in close and far off,
//! jumped over, and sat out in a crater and behind a wall; and on the bridge
//! it holds in room C4.
//!
//! The character is the level's player here, or no creature would notice it.
//! The report's `harm` column names the band of what the ring gave.

use std::f32::consts::PI;

use nalgebra::Point3;

use crate::anim_viewer::{Beat, Cue, Script};

use super::moves::{lob, walk};
use super::scenario::{CameraRig, Judged, Scenario};

const LAWN: &str = "levels/bestiary/bell_carrier.level.ron";
const BRIDGE: &str = "levels/rooms/c4_bell_on_the_bridge.level.ron";
/// On the lawn, south of the bell-carrier: where its first ring knocks down,
/// where it only staggers, and out of its sight.
const CLOSE: (f32, f32) = (0.0, 4.0);
const FAR: (f32, f32) = (0.0, 10.0);
const UNSEEN: (f32, f32) = (0.0, 18.0);
/// Where a crater is dug on the lawn, in its sight.
const CRATER: (f32, f32) = (0.0, 11.0);
/// Down in it, once it is dug.
const IN_THE_CRATER: (f32, f32) = (0.0, 12.5);
/// Past the end of the lawn's stub of wall, in its sight, and behind it.
const BY_THE_WALL: (f32, f32) = (-1.5, 10.5);
const BEHIND_THE_WALL: (f32, f32) = (-6.0, 10.5);
/// On the bridge's north end, the carrier on its middle, and there on its
/// brink.
const ON_THE_BRIDGE: (f32, f32) = (20.0, 19.5);
const ON_ITS_BRINK: (f32, f32) = (20.6, 19.5);
/// How far off a ring is jumped, m: about a third of a second.
const JUMPED_AT: f32 = 2.4;
/// The longest a script waits for a ring, s.
const SLAMS_WITHIN: f32 = 15.0;

pub fn catalogue() -> Vec<Scenario> {
    vec![
        close(),
        far(),
        jumped(),
        crater(),
        wall(),
        bridge(),
        bridge_brink(),
        bridge_jumped(),
    ]
}

/// Jumps the first ring that comes, where they stand.
fn jumps() -> Script {
    let ring = Cue::Shock { within: JUMPED_AT };
    Script::new()
        .then(Beat::stand(SLAMS_WITHIN).named("wait").until(ring))
        .then(Beat::hop(1.4).named("jump"))
        .then(Beat::stand(0.5).named("after"))
}

/// A scenario on the lawn, facing the bell-carrier from the south.
fn on_the_lawn(
    name: &'static str,
    summary: &'static str,
    start: (f32, f32),
    script: Script,
) -> Scenario {
    Scenario {
        name,
        summary,
        level: LAWN,
        start,
        yaw: PI,
        script,
        camera: CameraRig::side()
            .with_azimuth(75.0)
            .with_distance(0.5 * start.1.abs() + 5.0)
            .watching(Point3::new(0.0, 0.7, 0.5 * start.1)),
        judged: Judged::Encounter,
    }
}

fn close() -> Scenario {
    on_the_lawn(
        "shock_close",
        "The bell-carrier slams the ground 4 m off: knocked down",
        CLOSE,
        Script::new().then(Beat::stand(6.0)),
    )
}

fn far() -> Scenario {
    on_the_lawn(
        "shock_far",
        "The bell-carrier slams the ground as far off as it does: staggered",
        FAR,
        Script::new().then(Beat::stand(5.0)),
    )
}

fn jumped() -> Scenario {
    on_the_lawn(
        "shock_jumped",
        "The bell-carrier slams the ground, and its ring is jumped over",
        FAR,
        jumps(),
    )
}

/// A crater dug from out of its sight, and stood in as it comes.
fn crater() -> Scenario {
    on_the_lawn(
        "shock_crater",
        "The bell-carrier slams the ground at somebody down a crater",
        UNSEEN,
        Script::new()
            .then(lob(2.0, [UNSEEN.0, 0.0, UNSEEN.1], [CRATER.0, 0.0, CRATER.1]).named("dig"))
            .then(walk(UNSEEN, IN_THE_CRATER).named("in"))
            .then(Beat::stand(9.0).named("sit out")),
    )
}

fn wall() -> Scenario {
    on_the_lawn(
        "shock_wall",
        "The bell-carrier slams the ground at somebody behind a wall",
        BY_THE_WALL,
        Script::new()
            .then(Beat::stand(1.5).named("seen"))
            .then(walk(BY_THE_WALL, BEHIND_THE_WALL).named("behind"))
            .then(Beat::stand(7.0).named("sit out")),
    )
}

/// A scenario on C4's bridge, facing the bell-carrier.
fn on_the_bridge(
    name: &'static str,
    summary: &'static str,
    start: (f32, f32),
    script: Script,
) -> Scenario {
    Scenario {
        name,
        summary,
        level: BRIDGE,
        start,
        yaw: 0.0,
        script,
        camera: CameraRig::side().with_azimuth(90.0).with_distance(10.0),
        judged: Judged::Encounter,
    }
}

fn bridge() -> Scenario {
    on_the_bridge(
        "shock_bridge",
        "Room C4: the bell-carrier slams the bridge somebody stands on",
        ON_THE_BRIDGE,
        Script::new().then(Beat::stand(6.0)),
    )
}

fn bridge_brink() -> Scenario {
    on_the_bridge(
        "shock_bridge_brink",
        "Room C4: the bell-carrier slams the bridge somebody stands on the brink of",
        ON_ITS_BRINK,
        Script::new().then(Beat::stand(6.0)),
    )
}

fn bridge_jumped() -> Scenario {
    on_the_bridge(
        "shock_bridge_jumped",
        "Room C4: the bell-carrier slams the bridge, and its ring is jumped over",
        ON_THE_BRIDGE,
        jumps(),
    )
}
