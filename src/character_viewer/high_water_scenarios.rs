//! The water part (`levels/high_water.level.ron`), played from its start to
//! its lit brazier.

use nalgebra::{Point3, Vector3};

use crate::anim_viewer::{Beat, Cue, Script};

use super::moves::{await_platform, jump, lob, run, throw, walk};
use super::scenario::{CameraRig, Judged, Scenario};

/// Where it begins, `(x, z)`: the foot of the ramp out of the cistern.
const START: (f32, f32) = (12.0, 27.6);

/// Under the solid, `(x, z)`.
const SOLID: (f32, f32) = (12.0, 13.0);

/// The longest a swim to a place lasts, s.
const SWIM: f32 = 12.0;

/// How often they turn back under the solid and jump at it, as the cistern
/// fills: about 3 s each.
const TRIES: usize = 20;

pub fn catalogue() -> Vec<Scenario> {
    vec![high_water()]
}

fn high_water() -> Scenario {
    let stages = [rise(), drain(), raft(), how_high(), ride(), home()];
    Scenario {
        name: "high_water",
        summary: "High Water: the whole ring, the ride down and the brazier",
        level: "levels/high_water.level.ron",
        start: START,
        yaw: 180.0,
        script: stages
            .into_iter()
            .flatten()
            .fold(Script::new().then(Beat::stand(0.5)), Script::then),
        camera: CameraRig::side()
            .with_azimuth(40.0)
            .with_elevation(45.0)
            .with_distance(110.0)
            .watching(Point3::new(0.0, 15.0, -15.0)),
        judged: Judged::Objective,
    }
}

/// Swim the way from `from` to `to`, `(x, z)`, until level with `to`.
fn swim(from: (f32, f32), to: (f32, f32)) -> Beat {
    let way = Vector3::new(to.0 - from.0, 0.0, to.1 - from.1);
    Beat::walk(SWIM)
        .timed()
        .towards(way.normalize())
        .until(Cue::AsFarAs(Point3::new(to.0, 0.0, to.1)))
        .named("swim")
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
        Beat {
            sprint: true,
            ..jump(1.6, 1.0, 0.0)
        }
        .named("over the craters"),
        jump(1.4, 1.0, 0.0).named("over the craters"),
        walk((-34.4, 19.7), (-23.2, 19.0)).named("round the rim"),
        walk((-23.2, 19.0), (-23.2, 7.5)).named("down the ramp"),
        walk((-23.2, 7.5), (-29.0, 7.5)).named("to the passage"),
        walk((-29.0, 7.5), (-29.0, -5.0)).named("through"),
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

/// Down to the shelf, the pool's dam at the height that suits the door, and
/// round to swim for it.
fn how_high() -> Vec<Beat> {
    vec![
        walk((-39.0, -69.5), (-47.5, -72.5)).named("to the ramp"),
        walk((-47.5, -72.5), (-52.0, -81.0)).named("down to the shelf"),
        lob(28.0, [-52.0, 20.0, -81.0], [-37.0, 20.5, -80.0]).named("the pool's dam"),
        walk((-52.0, -81.0), (-47.3, -72.2)).named("back up"),
        walk((-47.3, -72.2), (-36.0, -72.5)).named("round the rim"),
        walk((-36.0, -72.5), (-29.0, -72.5)).named("round the rim"),
        walk((-29.0, -72.5), (-28.8, -76.0)).named("in"),
        swim((-29.0, -76.0), (-29.0, -80.0)),
        swim((-29.0, -80.0), (-21.5, -80.0)),
        walk((-21.5, -80.0), (-20.5, -80.0)).named("in at the door"),
        jump(1.0, 1.0, 0.0).named("in at the door"),
        walk((-20.5, -80.0), (-8.0, -80.0)).named("through"),
        walk((-8.0, -80.0), (-1.2, -80.0)).named("to the dock"),
        await_platform(1.2, 1.6, 24.95, -80.0).named("wait for it"),
        walk((-1.2, -80.0), (1.2, -80.0)).named("aboard"),
        await_platform(0.5, 6.0, 29.35, -71.65).named("ride"),
        walk((6.0, -71.6), (6.0, -68.6)).named("off"),
    ]
}

/// Round the lake, down into the flume, aboard, and the dam from aboard.
fn ride() -> Vec<Beat> {
    vec![
        walk((6.0, -68.6), (29.4, -68.5)).named("round the lake"),
        walk((29.4, -68.5), (29.5, -62.5)).named("round the lake"),
        walk((29.5, -62.5), (33.0, -60.0)).named("down"),
        walk((33.0, -60.0), (33.2, -56.8)).named("down"),
        walk((33.2, -56.8), (36.0, -54.0)).named("down"),
        run((36.0, -54.0), (38.4, -54.0)).named("aboard"),
        walk((38.4, -54.0), (41.0, -54.0)).named("aboard"),
        Beat::stand(0.5),
        throw(42.0, -10.0, 1.8, 0.0).named("the lake's dam"),
    ]
}

/// From where the flume drops them, north-east of the solid, to under it,
/// jumping as the water rises; then to the brazier.
fn home() -> Vec<Beat> {
    let (x, z) = SOLID;
    let back_under = [
        swim((x + 9.0, z), SOLID),
        swim((x - 9.0, z), SOLID),
        swim((x, z - 9.0), SOLID),
        swim((x, z + 9.0), SOLID),
        Beat::hop(1.0).named("jump at it"),
    ];
    let mut beats: Vec<Beat> = std::iter::repeat_n(back_under, TRIES).flatten().collect();
    beats.extend([
        swim(SOLID, (x, 31.0)).named("to the ramp"),
        walk((x, 31.0), (x, 35.0)).named("up the ramp"),
        walk((x, 35.0), (x, 39.0)).named("up the ramp"),
        walk((x, 39.0), (x, 43.0)).named("up the ramp"),
        walk((x, 43.0), (x, 46.0)).named("to the brazier"),
        Beat::stand(1.0),
    ]);
    beats
}
