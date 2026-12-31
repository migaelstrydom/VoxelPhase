//! The water part (`levels/high_water.level.ron`), played from its start to
//! its lit brazier.

use nalgebra::Point3;

use crate::anim_viewer::{Beat, Boating, Cue};

use super::moves::{
    await_platform, carried, in_order, jump, lob, run, running_jump, swim, throw, walk,
};
use super::scenario::{CameraRig, Judged, Scenario};

/// Where it begins, `(x, z)`: the foot of the ramp out of the cistern.
const START: (f32, f32) = (12.0, 34.0);

/// The shell where it waits in the flume, and the solid over the cistern.
const SHELL: Point3<f32> = Point3::new(41.0, 24.0, -54.0);
const SOLID: Point3<f32> = Point3::new(15.5, 12.75, 15.0);

/// The longest they are at it with the shell under the solid, s.
const AT_IT: f32 = 150.0;

pub fn catalogue() -> Vec<Scenario> {
    vec![high_water()]
}

fn high_water() -> Scenario {
    let stages = [rise(), drain(), raft(), lift(), ride(), home()];
    Scenario {
        name: "high_water",
        summary: "High Water: the whole ring, the ride down and the brazier",
        level: "levels/high_water.level.ron",
        start: START,
        yaw: 180.0,
        script: in_order(stages),
        camera: CameraRig::side()
            .with_azimuth(40.0)
            .with_elevation(45.0)
            .with_distance(110.0)
            .watching(Point3::new(0.0, 15.0, -15.0)),
        judged: Judged::Objective,
    }
}

/// Up the ramp, past the brazier, over to the tank; the piper first, from
/// two places, for its bomb comes down on the first.
fn rise() -> Vec<Beat> {
    vec![
        walk(START, (12.0, 44.0)).named("up the ramp"),
        walk((12.0, 44.0), (6.2, 43.5)).named("to the brink"),
        jump(1.4, -1.0, 0.0).named("across"),
        walk((1.1, 43.6), (-2.4, 43.0)).named("across"),
        lob(0.4, [-2.4, 10.5, 43.0], [-24.0, 10.6, 41.0]).named("the piper"),
        walk((-2.4, 43.0), (-2.4, 38.9)).named("out from under its bomb"),
        lob(1.4, [-2.4, 10.5, 38.9], [-24.0, 10.6, 41.0]).named("the piper, if it lives"),
        lob(40.0, [-2.4, 10.5, 38.9], [-12.5, 7.5, 48.4]).named("the tank"),
        walk((-2.4, 38.9), (-6.0, 43.0)).named("in"),
        swim((-6.0, 43.2), (-20.0, 43.0)),
        jump(1.0, -1.0, 0.0).named("ashore"),
        walk((-20.5, 43.0), (-24.6, 43.0)).named("to the dock"),
        walk((-24.6, 42.0), (-24.6, 43.0)).named("level with its middle"),
        await_platform(1.2, -27.6, 9.95, 43.0).named("wait for it"),
        walk((-24.6, 43.0), (-27.2, 43.0)).named("aboard"),
        await_platform(0.5, -43.0, 14.45, 26.6).named("ride"),
        walk((-43.0, 26.6), (-45.0, 22.5)).named("off"),
    ]
}

/// The fish-walker as it comes round the rim, or it would haul them off the
/// shelf; then down there, the pit's dam, round by the rim and down to the
/// passage.
fn drain() -> Vec<Beat> {
    vec![
        walk((-45.0, 22.5), (-48.6, 22.5)).named("back, for room to throw"),
        lob(0.8, [-48.6, 14.5, 22.5], [-41.3, 15.2, 21.6]).named("the fish-walker"),
        lob(2.2, [-48.6, 14.5, 22.5], [-43.4, 15.2, 21.9]).named("the fish-walker, if it lives"),
        walk((-48.6, 22.5), (-47.5, 20.0)).named("to the ramp"),
        walk((-47.5, 20.0), (-52.0, 11.0)).named("down to the shelf"),
        lob(30.0, [-52.0, 9.5, 11.0], [-39.0, 8.0, 11.0]).named("the pit's dam"),
        walk((-52.0, 11.0), (-47.2, 20.6)).named("back up"),
        walk((-47.2, 20.6), (-45.4, 19.7)).named("round the rim"),
        running_jump(1.6, 1.0, 0.0).named("over the craters"),
        jump(1.4, 1.0, 0.0).named("over the craters"),
        walk((-34.4, 19.7), (-23.2, 19.0)).named("round the rim"),
        walk((-23.2, 19.0), (-23.2, 7.5)).named("down the ramp"),
        walk((-23.2, 7.5), (-29.0, 7.5)).named("to the passage"),
        swim((-29.0, 7.5), (-29.0, -5.0)).named("through"),
        walk((-29.0, -5.0), (-29.0, -12.0)).named("through"),
        walk((-29.0, -12.0), (-29.0, -18.0)).named("through"),
        walk((-29.0, -18.0), (-29.0, -26.4)).named("to the dock"),
        await_platform(1.2, -29.0, 13.95, -29.6).named("wait for it"),
        walk((-29.0, -26.4), (-29.0, -29.2)).named("aboard"),
        await_platform(0.5, -29.0, 17.95, -44.4).named("ride"),
        walk((-29.0, -44.4), (-29.0, -48.0)).named("off"),
    ]
}

/// The reservoir's dam, faced, for a grenade glances off it along its face;
/// the crate up its well, the island.
fn raft() -> Vec<Beat> {
    vec![
        walk((-29.0, -48.0), (-26.0, -51.2)).named("to face the dam"),
        lob(28.0, [-26.0, 18.0, -51.2], [-31.5, 19.6, -55.0]).named("the reservoir"),
        walk((-26.0, -51.2), (-24.2, -51.4)).named("to the well"),
        walk((-24.2, -51.4), (-24.0, -52.2)).named("to the well"),
        jump(0.7, 0.0, -1.0).named("onto the crate"),
        Beat::stand(0.5),
        walk((-24.0, -55.6), (-24.0, -55.1)).named("onto the crate"),
        Beat::stand(0.8).named("until it lies still"),
        jump(1.2, 0.0, -1.0).named("onto the island"),
        walk((-23.8, -57.8), (-24.7, -59.5)).named("to the dock"),
        await_platform(0.7, -24.0, 21.65, -62.2).named("wait for it"),
        walk((-24.7, -59.5), (-24.3, -61.8)).named("aboard"),
        await_platform(0.5, -34.4, 25.45, -68.5).named("ride"),
        walk((-34.4, -68.5), (-39.0, -69.5)).named("off"),
    ]
}

/// Down the pit's steps and through its tunnel into the shaft; from there the
/// pool's dam, back up the tunnel; up with the water and out.
fn lift() -> Vec<Beat> {
    vec![
        walk((-39.0, -69.5), (-39.1, -78.9)).named("to the steps"),
        walk((-39.1, -79.0), (-32.0, -79.0)).named("down the steps"),
        walk((-32.0, -79.0), (-32.0, -84.0)).named("across the pit"),
        walk((-32.0, -84.0), (-22.5, -84.0)).named("through the tunnel"),
        lob(38.0, [-22.5, 13.5, -84.0], [-41.0, 19.6, -84.0]).named("the pool's dam"),
        swim((-22.5, -84.0), (-20.6, -84.0)),
        jump(1.2, 1.0, 0.0).named("out of the shaft"),
        walk((-18.0, -86.0), (-17.8, -84.2)).named("level with the dock"),
        walk((-17.8, -84.0), (-11.2, -84.0)).named("to the dock"),
        await_platform(1.2, -8.4, 21.45, -84.0).named("wait for it"),
        walk((-11.2, -84.0), (-8.6, -83.8)).named("aboard"),
        await_platform(0.5, 14.0, 29.35, -71.65).named("ride"),
        walk((14.0, -71.6), (14.0, -68.6)).named("off"),
    ]
}

/// Round the lake, down into the flume, aboard, and the dam from aboard; then
/// each curtain of sand as they come up to it.
fn ride() -> Vec<Beat> {
    vec![
        walk((14.0, -68.6), (29.4, -68.5)).named("round the lake"),
        walk((29.4, -68.5), (29.5, -62.5)).named("round the lake"),
        walk((29.5, -62.5), (33.0, -60.0)).named("down"),
        walk((33.0, -60.0), (33.2, -56.8)).named("down"),
        walk((33.2, -56.8), (36.0, -54.0)).named("down"),
        run((36.0, -54.0), (38.4, -54.0)).named("aboard"),
        walk((38.4, -54.0), (41.0, -54.0)).named("aboard"),
        Beat::stand(0.5),
        throw(0.5, -10.0, 1.8, 0.0).named("the lake's dam"),
        carried(8.0, 59.1, -35.8),
        throw(0.3, -0.25, 0.0, 1.0).named("the first curtain"),
        carried(7.0, 47.4, -19.7),
        throw(0.3, -1.0, 0.0, 1.0).named("the second"),
        carried(5.5, 40.9, -13.2),
        throw(6.0, -1.0, 0.0, 1.0).named("the third"),
    ]
}

/// The shell, wherever the water has taken it, and off it at the solid; then
/// to the brazier, level with the ramp first, from whichever side.
fn home() -> Vec<Beat> {
    let boating = Boating {
        craft: SHELL,
        place: SOLID,
    };
    let x = START.0;
    vec![
        Beat::boat(AT_IT, boating)
            .until(Cue::SolidsTaken)
            .named("the shell and the solid"),
        swim((x + 9.0, SOLID.z), (x, SOLID.z)),
        swim((x - 9.0, SOLID.z), (x, SOLID.z)),
        swim((x, SOLID.z), (x, 36.5)).named("to the ramp"),
        walk((x, 36.5), (x, 40.0)).named("up the ramp"),
        walk((x, 40.0), (x, 43.0)).named("up the ramp"),
        walk((x, 43.0), (x, 45.0)).named("to the brazier"),
        Beat::stand(1.0),
    ]
}
