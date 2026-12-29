//! The fish-walker's bite (`creature::Haul`): caught by it on its own lawn,
//! beside a pond, and hauled in standing still; freed by jumping; pulling
//! away on foot; and with a grenade by the two of them. And, in the
//! Cavalcade, caught at the brow of the quay, between two of them, and on the
//! beach.
//!
//! The character is the level's player here, or no creature would notice it.
//! The report's `held` transitions say when it is caught and let go.

use std::f32::consts::PI;

use nalgebra::Vector3;

use crate::anim_viewer::{Beat, Cue, Script};

use super::scenario::{CameraRig, Judged, Scenario};

const LAWN: &str = "levels/bestiary/fish_walker.level.ron";
const CAVALCADE: &str = "levels/cavalcade.level.ron";
/// On the lawn, a few metres south of the fish-walker, facing it.
const BEFORE_IT: (f32, f32) = (0.0, 6.0);
/// On the quay, between the two that walk it, and on its brow.
const BETWEEN_THEM: (f32, f32) = (-26.0, 0.0);
const ON_THE_BROW: (f32, f32) = (-21.2, 4.0);
/// On its beach, inland of the one that keeps it.
const ON_THE_BEACH: (f32, f32) = (-17.0, -69.5);
/// Away from the fish-walker on the lawn, and across the lawn from the pond.
const SOUTH: Vector3<f32> = Vector3::new(0.0, 0.0, 1.0);
const FROM_THE_POND: Vector3<f32> = Vector3::new(-1.0, 0.0, 0.0);
/// Level, at the fish-walker as it hauls them to the pond.
const AT_IT: Vector3<f32> = Vector3::new(0.85, 0.0, -0.53);
/// The longest a script waits to be caught, s.
const CAUGHT_WITHIN: f32 = 12.0;
/// How often somebody at the jump button presses it, s.
const BETWEEN_JUMPS: f32 = 0.25;

pub fn catalogue() -> Vec<Scenario> {
    vec![
        passive(),
        jump_free(),
        pull(),
        run(),
        grenade(),
        brow(),
        two(),
        beach(),
    ]
}

/// Waits to be caught.
fn caught() -> Script {
    Script::new().then(Beat::stand(CAUGHT_WITHIN).named("wait").until(Cue::Caught))
}

/// A scenario on the lawn.
fn on_the_lawn(name: &'static str, summary: &'static str, script: Script) -> Scenario {
    Scenario {
        name,
        summary,
        level: LAWN,
        start: BEFORE_IT,
        yaw: PI,
        script,
        camera: CameraRig::side().with_azimuth(32.0),
        judged: Judged::Encounter,
    }
}

fn passive() -> Scenario {
    on_the_lawn(
        "haul_passive",
        "Caught by the fish-walker and hauled into its pond, doing nothing",
        caught().then(Beat::stand(8.0).named("held")),
    )
}

fn jump_free() -> Scenario {
    let jumps = (0..8).fold(
        caught().then(Beat::stand(0.4).named("held")),
        |script, _| script.then(Beat::jump(BETWEEN_JUMPS).towards(SOUTH).named("jump")),
    );
    on_the_lawn(
        "haul_jump_free",
        "Caught by the fish-walker, and free of it by jumping",
        jumps.then(Beat::run(3.0).towards(SOUTH).named("away")),
    )
}

fn pull() -> Scenario {
    on_the_lawn(
        "haul_pull",
        "Caught by the fish-walker, and walking away from its pond all the while",
        caught().then(Beat::walk(8.0).towards(FROM_THE_POND).named("pull")),
    )
}

/// Seen coming, it is run from: it never catches them.
fn run() -> Scenario {
    on_the_lawn(
        "haul_run",
        "Run from the fish-walker as it comes",
        Script::new()
            .then(Beat::stand(1.0).named("wait"))
            .then(Beat::run(4.0).towards(SOUTH).named("run")),
    )
}

/// Too near to go off on the fish-walker, it bounces off and goes off where it
/// lands, near enough to knock the both of them down.
fn grenade() -> Scenario {
    on_the_lawn(
        "haul_grenade",
        "Caught by the fish-walker, and a grenade thrown in its face",
        caught()
            .then(Beat::stand(0.8).named("held"))
            .then(Beat::stand(0.5).throwing_at(AT_IT).named("throw"))
            .then(Beat::stand(6.0).named("after")),
    )
}

/// Back to the brow, over the lake.
fn brow() -> Scenario {
    Scenario {
        name: "haul_brow",
        summary: "Cavalcade: caught by a fish-walker on the brow of the quay",
        level: CAVALCADE,
        start: ON_THE_BROW,
        yaw: -0.5 * PI,
        script: caught().then(Beat::stand(8.0).named("held")),
        camera: CameraRig::side().with_distance(8.0),
        judged: Judged::Encounter,
    }
}

fn two() -> Scenario {
    Scenario {
        name: "haul_two",
        summary: "Cavalcade: caught between the quay's two fish-walkers",
        level: CAVALCADE,
        start: BETWEEN_THEM,
        yaw: -0.5 * PI,
        script: caught().then(Beat::stand(16.0).named("held")),
        camera: CameraRig::side().with_azimuth(60.0).with_distance(8.0),
        judged: Judged::Encounter,
    }
}

fn beach() -> Scenario {
    Scenario {
        name: "haul_beach",
        summary: "Cavalcade: caught by the fish-walker on the beach",
        level: CAVALCADE,
        start: ON_THE_BEACH,
        yaw: 0.0,
        script: caught().then(Beat::stand(8.0).named("held")),
        camera: CameraRig::side().with_distance(8.0),
        judged: Judged::Encounter,
    }
}
