//! The ledge scenarios, in the Ledge Garden (`levels/ledge_garden.level.ron`):
//! jumping at a wall too high to clear and catching its lip, then each way
//! off it; the same jump pushing in, climbing it from the top; a mantle
//! onto a box at the chest; a lip under a roof, hung from with no room to
//! climb; light and heavy boxes, small to mantle and tall to hang from; and
//! platforms rising, going side to side, going diagonally and holding still,
//! caught by the rim and ridden.

use std::f32::consts::FRAC_PI_2;

use nalgebra::Vector3;

use crate::anim_viewer::{Beat, Script};

use super::scenario::{CameraRig, Judged, Scenario};

const LEDGE_GARDEN: &str = "levels/ledge_garden.level.ron";
/// The wall's face is at x = 7; the body starts with its capsule 15 cm off it.
const AT_THE_WALL: f32 = 6.6;
/// Into the wall.
const INTO: Vector3<f32> = Vector3::new(1.0, 0.0, 0.0);
const OUT: Vector3<f32> = Vector3::new(-1.0, 0.0, 0.0);
const ALONG: Vector3<f32> = Vector3::new(0.0, 0.0, 1.0);

/// A scenario facing the wall at lane `z`: `script` after a moment's stand.
fn at_wall(name: &'static str, summary: &'static str, z: f32, script: Script) -> Scenario {
    Scenario {
        name,
        summary,
        level: LEDGE_GARDEN,
        start: (AT_THE_WALL, z),
        yaw: FRAC_PI_2,
        script,
        camera: CameraRig::side().with_distance(6.0).with_elevation(15.0),
        judged: Judged::Motion,
    }
}

/// Stand, jump full height at the wall with the stick let go, and hang from
/// its lip; then `then`.
fn hang_then(then: &[Beat]) -> Script {
    jump_at(0.3, then)
}

/// Stand for `wait` seconds (for a platform to come round), jump full height
/// with the stick let go, and hang; then `then`.
fn jump_at(wait: f32, then: &[Beat]) -> Script {
    let mut script = Script::new()
        .then(Beat::stand(wait))
        .then(Beat::jump(0.8).named("jump").towards(Vector3::zeros()))
        .then(Beat::stand(1.0).named("hang"));
    for beat in then {
        script = script.then(beat.clone());
    }
    script.then(Beat::stand(1.0).named("after"))
}

/// Walk from 2 m back into whatever stands at lane `z`.
fn walk_in(name: &'static str, summary: &'static str, z: f32) -> Scenario {
    Scenario {
        start: (5.0, z),
        ..at_wall(
            name,
            summary,
            z,
            Script::new()
                .then(Beat::stand(0.3))
                .then(Beat::walk(2.0).named("mantle").towards(INTO))
                .then(Beat::stand(1.0).named("after")),
        )
    }
}

/// A station of natural lips in the Ledge Garden, and its scenarios' names,
/// each naming the lip it is played on.
struct NaturalLip {
    /// The lane the station stands on.
    z: f32,
    /// Where a body starts on the lane, 15 cm off the face there.
    start_x: f32,
    hang: &'static str,
    pull_up: &'static str,
    shimmy: &'static str,
    jump_mantle: &'static str,
}

/// The natural lips, massif walls 3.2 m high (`levels/ledge_garden.level.ron`,
/// z 84 to 144).
const NATURAL_LIPS: [NaturalLip; 11] = [
    NaturalLip {
        z: 84.0,
        start_x: 6.6,
        hang: "ledge_lip_shoulder_02_hang",
        pull_up: "ledge_lip_shoulder_02_pull_up",
        shimmy: "ledge_lip_shoulder_02_shimmy",
        jump_mantle: "ledge_lip_shoulder_02_jump_mantle",
    },
    NaturalLip {
        z: 90.0,
        start_x: 6.6,
        hang: "ledge_lip_shoulder_05_hang",
        pull_up: "ledge_lip_shoulder_05_pull_up",
        shimmy: "ledge_lip_shoulder_05_shimmy",
        jump_mantle: "ledge_lip_shoulder_05_jump_mantle",
    },
    NaturalLip {
        z: 96.0,
        start_x: 6.6,
        hang: "ledge_lip_shoulder_08_hang",
        pull_up: "ledge_lip_shoulder_08_pull_up",
        shimmy: "ledge_lip_shoulder_08_shimmy",
        jump_mantle: "ledge_lip_shoulder_08_jump_mantle",
    },
    NaturalLip {
        z: 102.0,
        start_x: 6.6,
        hang: "ledge_lip_swollen_01_hang",
        pull_up: "ledge_lip_swollen_01_pull_up",
        shimmy: "ledge_lip_swollen_01_shimmy",
        jump_mantle: "ledge_lip_swollen_01_jump_mantle",
    },
    NaturalLip {
        z: 108.0,
        start_x: 6.6,
        hang: "ledge_lip_swollen_025_hang",
        pull_up: "ledge_lip_swollen_025_pull_up",
        shimmy: "ledge_lip_swollen_025_shimmy",
        jump_mantle: "ledge_lip_swollen_025_jump_mantle",
    },
    NaturalLip {
        z: 114.0,
        start_x: 6.6,
        hang: "ledge_lip_slanting_hang",
        pull_up: "ledge_lip_slanting_pull_up",
        shimmy: "ledge_lip_slanting_shimmy",
        jump_mantle: "ledge_lip_slanting_jump_mantle",
    },
    NaturalLip {
        z: 120.0,
        start_x: 6.6,
        hang: "ledge_lip_rising_hang",
        pull_up: "ledge_lip_rising_pull_up",
        shimmy: "ledge_lip_rising_shimmy",
        jump_mantle: "ledge_lip_rising_jump_mantle",
    },
    NaturalLip {
        z: 126.0,
        start_x: 6.6,
        hang: "ledge_lip_falling_hang",
        pull_up: "ledge_lip_falling_pull_up",
        shimmy: "ledge_lip_falling_shimmy",
        jump_mantle: "ledge_lip_falling_jump_mantle",
    },
    NaturalLip {
        z: 132.0,
        start_x: 6.6,
        hang: "ledge_lip_leaning_hang",
        pull_up: "ledge_lip_leaning_pull_up",
        shimmy: "ledge_lip_leaning_shimmy",
        jump_mantle: "ledge_lip_leaning_jump_mantle",
    },
    NaturalLip {
        z: 138.0,
        start_x: 7.0,
        hang: "ledge_lip_winding_hang",
        pull_up: "ledge_lip_winding_pull_up",
        shimmy: "ledge_lip_winding_shimmy",
        jump_mantle: "ledge_lip_winding_jump_mantle",
    },
    NaturalLip {
        z: 144.0,
        start_x: 6.85,
        hang: "ledge_lip_natural_hang",
        pull_up: "ledge_lip_natural_pull_up",
        shimmy: "ledge_lip_natural_shimmy",
        jump_mantle: "ledge_lip_natural_jump_mantle",
    },
];

/// Each natural lip caught and hung from, pulled up onto, shimmied along,
/// and climbed from the top of a jump.
fn natural_lips() -> impl Iterator<Item = Scenario> {
    NATURAL_LIPS.iter().flat_map(|station| {
        let play = |name, summary, script| Scenario {
            start: (station.start_x, station.z),
            ..at_wall(name, summary, station.z, script)
        };
        [
            play(
                station.hang,
                "Ledge: jump at a natural lip and hang from it",
                hang_then(&[Beat::stand(1.5).named("hang")]),
            ),
            play(
                station.pull_up,
                "Ledge: hang from a natural lip and pull up onto it",
                hang_then(&[Beat::walk(1.2).named("pull").towards(INTO)]),
            ),
            play(
                station.shimmy,
                "Ledge: hang from a natural lip and shimmy along it",
                hang_then(&[Beat::walk(1.5).named("shimmy").timed().towards(ALONG)]),
            ),
            play(
                station.jump_mantle,
                "Ledge: jump at a natural lip pushing in, and climb it",
                Script::new()
                    .then(Beat::stand(0.3))
                    .then(Beat::jump(0.8).named("jump").towards(INTO))
                    .then(Beat::walk(1.0).named("on").towards(INTO))
                    .then(Beat::stand(1.0).named("after")),
            ),
        ]
    })
}

pub fn catalogue() -> Vec<Scenario> {
    vec![
        at_wall(
            "ledge_hang",
            "Ledge: jump at a wall too high to clear and hang from its lip",
            0.0,
            hang_then(&[]),
        ),
        at_wall(
            "ledge_jump_mantle",
            "Ledge: jump at the wall pushing into it, and climb it from the top of the jump",
            0.0,
            Script::new()
                .then(Beat::stand(0.3))
                .then(Beat::jump(0.8).named("jump").towards(INTO))
                .then(Beat::walk(1.0).named("on").towards(INTO))
                .then(Beat::stand(1.0).named("after")),
        ),
        at_wall(
            "ledge_drop",
            "Ledge: hang, then hold the stick away from the wall to drop",
            0.0,
            hang_then(&[Beat::walk(0.6).named("away").towards(OUT)]),
        ),
        at_wall(
            "ledge_crouch_drop",
            "Ledge: hang, then press crouch to drop at once",
            0.0,
            hang_then(&[Beat::crouch_still(0.3).named("crouch")]),
        ),
        at_wall(
            "ledge_pull_up",
            "Ledge: hang, then hold the stick into the wall to pull up onto it",
            0.0,
            hang_then(&[Beat::walk(1.2).named("pull").towards(INTO)]),
        ),
        at_wall(
            "ledge_back_jump",
            "Ledge: hang, then jump straight out from the wall",
            0.0,
            hang_then(&[
                Beat::jump(0.5).named("back"),
                Beat::stand(1.0).named("land"),
            ]),
        ),
        at_wall(
            "ledge_shimmy",
            "Ledge: hang, then shimmy along the lip with the stick",
            0.0,
            hang_then(&[Beat::walk(1.5).named("shimmy").timed().towards(ALONG)]),
        ),
        at_wall(
            "ledge_no_room",
            "Ledge: hang from a lip under a roof; pushing in only strains",
            18.0,
            hang_then(&[Beat::walk(1.2).named("strain").towards(INTO)]),
        ),
        Scenario {
            start: (6.7, 12.16),
            ..at_wall(
                "ledge_mantle_standing",
                "Ledge: standing at a box at the chest, push into it and climb onto it",
                12.16,
                Script::new()
                    .then(Beat::stand(0.5))
                    .then(Beat::walk(2.5).named("mantle").towards(INTO))
                    .then(Beat::stand(0.5).named("after")),
            )
        },
        Scenario {
            start: (12.9, 15.6),
            yaw: 0.0,
            ..at_wall(
                "ledge_roof_side",
                "Ledge: jump at the side of the roofed wall, into the gap under its roof, pushing in",
                15.6,
                Script::new()
                    .then(Beat::stand(0.3))
                    .then(Beat::jump(0.8).named("jump").towards(Vector3::z()))
                    .then(Beat::walk(2.5).named("push").towards(Vector3::z()))
                    .then(Beat::stand(1.0).named("after")),
            )
        },
        Scenario {
            start: (12.9, 13.6),
            yaw: 0.0,
            ..at_wall(
                "ledge_roof_side_run",
                "Ledge: run and jump at the side of the roofed wall, into the gap under its roof",
                13.6,
                Script::new()
                    .then(Beat::stand(0.3))
                    .then(Beat::walk(0.35).named("run").towards(Vector3::z()))
                    .then(Beat::jump(0.8).named("jump").towards(Vector3::z()))
                    .then(Beat::walk(2.5).named("push").towards(Vector3::z()))
                    .then(Beat::stand(1.0).named("after")),
            )
        },
        walk_in(
            "ledge_light_mantle",
            "Ledge: walk into a light box at the chest: too light to hold, it is shoved",
            24.0,
        ),
        walk_in(
            "ledge_heavy_mantle",
            "Ledge: walk into a heavy box at the chest and climb onto it",
            36.0,
        ),
        at_wall(
            "ledge_light_tall",
            "Ledge: jump at a light box too tall to clear: too light to hold, it is not caught",
            30.0,
            hang_then(&[
                Beat::stand(1.5).named("hang"),
                Beat::walk(1.2).named("pull").towards(INTO),
            ]),
        ),
        at_wall(
            "ledge_heavy_tall",
            "Ledge: jump at a heavy box too tall to clear, hang from it, and pull up",
            42.0,
            hang_then(&[
                Beat::stand(1.5).named("hang"),
                Beat::walk(1.2).named("pull").towards(INTO),
            ]),
        ),
        at_wall(
            "ledge_heavy_shimmy",
            "Ledge: hang from a heavy box and shimmy along its lip to the end",
            42.0,
            hang_then(&[Beat::walk(2.0).named("shimmy").timed().towards(ALONG)]),
        ),
        at_wall(
            "ledge_platform_lift",
            "Ledge: catch a rising platform's rim and ride it up and down",
            50.0,
            jump_at(2.0, &[Beat::stand(6.0).named("ride")]),
        ),
        at_wall(
            "ledge_platform_side",
            "Ledge: catch a platform going side to side and ride it",
            58.0,
            jump_at(1.8, &[Beat::stand(5.0).named("ride")]),
        ),
        at_wall(
            "ledge_platform_diagonal",
            "Ledge: catch a platform going diagonally to the side and up, and ride it",
            66.0,
            jump_at(2.0, &[Beat::stand(5.0).named("ride")]),
        ),
        at_wall(
            "ledge_platform_still",
            "Ledge: hang from a platform holding still, then pull up onto it",
            74.0,
            hang_then(&[
                Beat::stand(1.5).named("hang"),
                Beat::walk(1.2).named("pull").towards(INTO),
            ]),
        ),
        Scenario {
            start: (5.0, 12.0),
            ..at_wall(
                "ledge_mantle",
                "Ledge: walk into a box at the chest and climb onto it",
                12.0,
                Script::new()
                    .then(Beat::stand(0.3))
                    .then(Beat::walk(2.0).named("mantle").towards(INTO))
                    .then(Beat::stand(1.0).named("after")),
            )
        },
    ]
    .into_iter()
    .chain(natural_lips())
    .collect()
}
