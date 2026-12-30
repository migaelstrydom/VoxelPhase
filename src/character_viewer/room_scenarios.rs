//! The puzzle rooms of `levels/rooms/`, played through: the steps of each
//! room's way out that a script can be trusted with, done by the body the
//! player has.

use std::f32::consts::FRAC_PI_2;

use nalgebra::{Point3, Vector3};

use crate::anim_viewer::{Beat, Cue, Script};

use super::moves::{jump, lob, run, walk};
use super::scenario::{CameraRig, Judged, Scenario};

const E3: &str = "levels/rooms/e3_rubble_ramp.level.ron";
const E5: &str = "levels/rooms/e5_bank_and_stair.level.ron";
const E7: &str = "levels/rooms/e7_crates_on_the_corner.level.ron";
const O1: &str = "levels/rooms/o1_crate_step.level.ron";
const O3: &str = "levels/rooms/o3_trampoline.level.ron";
const B2: &str = "levels/rooms/b2_shimmy.level.ron";
const M2: &str = "levels/rooms/m2_platform_and_column.level.ron";
const O2: &str = "levels/rooms/o2_raft.level.ron";
const C4: &str = "levels/rooms/c4_bell_on_the_bridge.level.ron";
const NORTH: Vector3<f32> = Vector3::new(0.0, 0.0, 1.0);
const EAST: Vector3<f32> = Vector3::new(1.0, 0.0, 0.0);
const WEST: Vector3<f32> = Vector3::new(-1.0, 0.0, 0.0);
/// No stick: a jump straight up.
const STILL: Vector3<f32> = Vector3::new(0.0, 0.0, 0.0);

pub fn catalogue() -> Vec<Scenario> {
    vec![
        e3_legs(),
        e5_climb(),
        e7_push(),
        o1_push(),
        o3_carry(),
        b2_shimmy(),
        m2_cut_and_ride(),
        o2_raft(),
        o1_brazier(),
        o1_brazier_blast(),
        c4_draw_off(),
        c4_jump_over(),
        c4_dig(),
    ]
}

/// E3: blow the slab's four legs from the floor and watch it come down.
///
/// Thrown from 4.3 m back: a grenade arms 0.15 s after it leaves the hand,
/// 3 m at throw speed, and one that strikes a leg nearer than that bounces
/// back unarmed and goes off at the thrower's feet. The climb is left to
/// play: the slab cracks as it falls, and the pile it makes is not one a
/// fixed script can be trusted to find a way up.
fn e3_legs() -> Scenario {
    Scenario {
        name: "room_e3_legs",
        summary: "Room E3: blow the slab's four legs from 4 m back and watch it come down",
        level: E3,
        start: (13.0, 11.0),
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(0.3))
            .then(Beat::stand(3.0).throwing_at(NORTH).named("front west"))
            .then(Beat::walk(1.2).towards(EAST).named("east"))
            .then(Beat::stand(3.0).throwing_at(NORTH).named("front east"))
            .then(Beat::stand(3.0).throwing_at(NORTH).named("back east"))
            .then(Beat::walk(1.2).towards(WEST).named("west"))
            .then(Beat::stand(3.0).throwing_at(NORTH).named("back west"))
            .then(Beat::stand(4.0).named("settle")),
        camera: CameraRig::side()
            .with_azimuth(-100.0)
            .with_distance(14.0)
            .with_elevation(30.0),
        judged: Judged::Motion,
    }
}

/// E5: climb the bank, catch the landing's lip from its top, and walk up
/// the stair to the exit.
fn e5_climb() -> Scenario {
    Scenario {
        name: "room_e5_climb",
        summary: "Room E5: up the bank, the landing and the stair to the exit",
        level: E5,
        start: (16.0, 9.5),
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(0.3))
            .then(Beat::jump(0.9).towards(NORTH).named("onto the bank"))
            .then(Beat::stand(0.3))
            .then(Beat::jump(0.9).towards(NORTH).named("to the landing"))
            .then(Beat::walk(1.5).towards(NORTH).named("pull up"))
            .then(Beat::walk(2.5).towards(NORTH).named("up the stair"))
            .then(Beat::stand(0.5).named("at the exit")),
        camera: CameraRig::side().with_distance(14.0).with_elevation(20.0),
        judged: Judged::Motion,
    }
}

/// E7: cross onto the north arm, walk it to the crates and shove them off the
/// corner's open side, then go east to the exit.
fn e7_push() -> Scenario {
    Scenario {
        name: "room_e7_push",
        summary: "Room E7: shove the crates off the corner and walk on to the exit",
        level: E7,
        start: (15.0, 6.5),
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(0.3))
            .then(Beat::jump(0.8).towards(NORTH).named("onto the arm"))
            .then(Beat::walk(4.9).towards(NORTH).named("along it and shove"))
            .then(Beat::stand(2.0).named("watch"))
            .then(Beat::walk(3.2).towards(EAST).named("east"))
            .then(Beat::walk(0.7).towards(NORTH).named("to the exit"))
            .then(Beat::stand(0.5).named("at the exit")),
        camera: CameraRig::side()
            .with_azimuth(-100.0)
            .with_distance(20.0)
            .with_elevation(35.0),
        judged: Judged::Motion,
    }
}

/// O1: push the crate to the cliff's foot, climb it and catch the lip.
fn o1_push() -> Scenario {
    Scenario {
        name: "room_o1_push",
        summary: "Room O1: push the crate to the cliff, climb it, catch the lip",
        level: O1,
        start: (10.0, 9.5),
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(0.3))
            .then(Beat::walk(6.0).towards(NORTH).named("push"))
            .then(Beat::jump(0.9).towards(NORTH).named("onto the crate"))
            .then(Beat::stand(0.3))
            .then(Beat::jump(0.9).towards(NORTH).named("to the lip"))
            .then(Beat::walk(2.0).towards(NORTH).named("pull up")),
        camera: CameraRig::side().with_distance(12.0).with_elevation(20.0),
        judged: Judged::Motion,
    }
}

/// O1, from the top of its cliff: walk on into the brazier. It is heavy
/// enough that the walker leans on it and it stays standing. (The pilot's
/// body is not the `Player`, so the brazier is not lit here.)
fn o1_brazier() -> Scenario {
    Scenario {
        name: "room_o1_brazier",
        summary: "Room O1: walk into the brazier on the clifftop and lean on it; it stands",
        level: O1,
        start: (16.0, 21.0),
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(0.5))
            .then(Beat::walk(3.5).towards(NORTH).named("into the brazier"))
            .then(Beat::stand(3.0).named("leaning")),
        camera: CameraRig::three_quarter()
            .with_distance(5.0)
            .with_elevation(25.0)
            .watching(Point3::new(16.0, 7.3, 26.0)),
        judged: Judged::Motion,
    }
}

/// O1, from the top of its cliff: a grenade thrown at the brazier from
/// 5 m knocks it over, and the level is lost.
fn o1_brazier_blast() -> Scenario {
    Scenario {
        name: "room_o1_brazier_blast",
        summary: "Room O1: throw a grenade at the brazier on the clifftop and knock it over",
        level: O1,
        start: (16.0, 21.0),
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(0.5))
            .then(Beat::stand(4.0).throwing_at(NORTH).named("throw"))
            .then(Beat::stand(2.0).named("settle")),
        camera: CameraRig::three_quarter()
            .with_distance(7.0)
            .with_elevation(25.0)
            .watching(Point3::new(16.0, 7.3, 24.0)),
        judged: Judged::Motion,
    }
}

/// O3: carry the trampoline to the cliff's foot, bounce on it, pump it, and
/// lean into the cliff at the top of a bounce. Walked into, a trampoline is
/// not pushed: the walker goes in under its bed.
fn o3_carry() -> Scenario {
    Scenario {
        name: "room_o3_carry",
        summary: "Room O3: carry the trampoline to the cliff, bounce, and catch the lip",
        level: O3,
        start: (16.0, 9.0),
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(0.3))
            .then(Beat::walk(0.3).towards(NORTH).named("up to it"))
            .then(Beat::stand(0.5).grabbing().named("grab"))
            .then(
                Beat::walk(3.5)
                    .towards(NORTH)
                    .grabbing()
                    .named("carry")
                    .timed(),
            )
            .then(Beat::stand(0.5).named("let go"))
            .then(Beat::jump(0.7).towards(NORTH).named("on"))
            .then(Beat::stand(2.0).named("ride"))
            .then(Beat::hop(1.0).named("pump"))
            .then(Beat::hop(1.0).named("pump"))
            .then(Beat::hop(1.0).named("pump"))
            .then(Beat::hop(1.2).towards(NORTH).named("for the lip"))
            .then(Beat::walk(2.0).towards(NORTH).named("pull up")),
        camera: CameraRig::side().with_distance(12.0).with_elevation(15.0),
        judged: Judged::Motion,
    }
}

/// B2: face the west wall, jump and catch its lip, shimmy north past the
/// chasm, and drop to the floor beyond.
///
fn b2_shimmy() -> Scenario {
    let into = WEST;
    let along = NORTH;
    Scenario {
        name: "room_b2_shimmy",
        summary: "Room B2: catch the west wall's lip, shimmy past the chasm, drop beyond",
        level: B2,
        start: (10.3, 8.0),
        yaw: -FRAC_PI_2,
        script: Script::new()
            .then(Beat::stand(0.3))
            .then(Beat::jump(0.8).towards(STILL).named("jump"))
            .then(Beat::stand(1.0).named("hang"))
            .then(Beat::walk(16.0).towards(along).named("shimmy").timed())
            .then(Beat::crouch_still(0.3).named("drop"))
            .then(Beat::walk(1.5).towards(along).named("to the exit"))
            .then(Beat::stand(0.5).towards(into)),
        camera: CameraRig::side().with_distance(14.0).with_elevation(25.0),
        judged: Judged::Motion,
    }
}

/// M2: cut the column from the ground, wait for the platform, set off the
/// moment the column went, to come back, step onto it, and ride it across.
fn m2_cut_and_ride() -> Scenario {
    const WAIT: f32 = 10.6;
    Scenario {
        name: "room_m2_cut_and_ride",
        summary: "Room M2: cut the column at the deck's height, board, and ride across",
        level: M2,
        start: (16.0, 9.0),
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(0.3))
            .then(
                Beat::stand(2.5)
                    .throwing_at(Vector3::new(0.0, -0.3, 1.0))
                    .named("cut"),
            )
            .then(Beat::walk(0.4).towards(NORTH).named("to the edge"))
            .then(Beat::stand(WAIT).named("wait"))
            .then(Beat::walk(0.6).towards(NORTH).named("board"))
            .then(Beat::stand(7.0).named("ride"))
            .then(Beat::walk(2.2).towards(NORTH).named("off"))
            .then(Beat::stand(0.5).named("at the exit")),
        camera: CameraRig::side().with_distance(20.0).with_elevation(25.0),
        judged: Judged::Motion,
    }
}

/// O2: hole the dam from the floor, wait for the well to fill and float the
/// crate up, step onto it, and jump to the island.
fn o2_raft() -> Scenario {
    Scenario {
        name: "room_o2_raft",
        summary:
            "Room O2: hole the dam, let the well float the crate up, jump from it to the island",
        level: O2,
        start: (16.0, 13.0),
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(0.3))
            .then(
                Beat::stand(60.0)
                    .throwing_at(Vector3::new(-7.5, 1.0, 7.0))
                    .named("throw and wait"),
            )
            .then(Beat::walk(0.9).towards(NORTH).named("to the well"))
            .then(Beat::jump(0.5).towards(NORTH).named("onto the crate"))
            .then(Beat::stand(0.5))
            .then(Beat::jump(0.9).towards(NORTH).named("to the island"))
            .then(Beat::stand(0.5).named("on the island")),
        camera: CameraRig::side()
            .with_distance(18.0)
            .with_elevation(30.0)
            .watching(Point3::new(14.0, 10.0, 20.0)),
        judged: Judged::Motion,
    }
}

/// Wait for the bell-carrier's ring, and jump it where they stand.
fn jump_the_ring(script: Script) -> Script {
    let ring = Cue::Shock { within: 2.4 };
    script
        .then(Beat::stand(12.0).named("wait").until(ring))
        .then(Beat::hop(1.4).named("jump"))
}

/// A way past C4's bell-carrier, from the wide island.
fn c4(name: &'static str, summary: &'static str, script: Script, judged: Judged) -> Scenario {
    Scenario {
        name,
        summary,
        level: C4,
        start: C4_START,
        yaw: 0.0,
        script,
        camera: CameraRig::side()
            .with_azimuth(-60.0)
            .with_distance(26.0)
            .with_elevation(35.0)
            .watching(Point3::new(20.0, 10.0, 20.0)),
        judged,
    }
}

/// On the wide island, before the bridge.
const C4_START: (f32, f32) = (20.0, 14.0);
/// On the bridge's near end, where the bell-carrier, its back turned, hears
/// them.
const C4_HEARD: (f32, f32) = (20.0, 19.4);
/// In the island's corner, where the bell-carrier is drawn to; along the
/// island's far side; the bridge's two ends; and before the brazier.
const C4_CORNER: (f32, f32) = (14.0, 6.0);
const C4_ROUND: (f32, f32) = (25.0, 7.0);
const C4_BRIDGE: (f32, f32) = (20.0, 18.0);
const C4_ACROSS: (f32, f32) = (20.0, 31.0);
const C4_BRAZIER: (f32, f32) = (20.0, 33.8);

/// Walk up to the bell-carrier until it hears them.
fn c4_is_heard() -> Script {
    Script::new().then(walk(C4_START, C4_HEARD).named("up"))
}

/// C4: draw the bell-carrier off the bridge into a corner of the wide island,
/// and run round it.
fn c4_draw_off() -> Scenario {
    let drawn = jump_the_ring(c4_is_heard()).then(run(C4_HEARD, C4_CORNER).named("draw"));
    c4(
        "room_c4_draw_off",
        "Room C4: draw the bell-carrier off the bridge, and run round it",
        jump_the_ring(drawn)
            .then(run(C4_CORNER, C4_ROUND).named("round"))
            .then(run(C4_ROUND, C4_BRIDGE).named("back"))
            .then(run(C4_BRIDGE, C4_ACROSS).named("across"))
            .then(run(C4_ACROSS, C4_BRAZIER).named("in"))
            .then(Beat::stand(3.0).named("end")),
        Judged::Objective,
    )
}

/// C4: jump the bell-carrier's ring, then the bell-carrier.
fn c4_jump_over() -> Scenario {
    const TAKEOFF: (f32, f32) = (20.0, 20.2);
    c4(
        "room_c4_jump_over",
        "Room C4: jump the bell-carrier's ring, then the bell-carrier on the bridge",
        jump_the_ring(c4_is_heard())
            .then(run(C4_HEARD, TAKEOFF).named("run"))
            .then(jump(1.4, 0.0, 1.0).named("over"))
            .then(run(TAKEOFF, C4_ACROSS).named("across"))
            .then(run(C4_ACROSS, C4_BRAZIER).named("in"))
            .then(Beat::stand(3.0).named("end")),
        Judged::Objective,
    )
}

/// C4: dig the bridge out from under the bell-carrier. The far island falls
/// with it, so nobody crosses.
fn c4_dig() -> Scenario {
    c4(
        "room_c4_dig",
        "Room C4: dig the bridge out from under the bell-carrier",
        Script::new()
            .then(lob(0.5, [20.0, 10.0, 14.0], [20.0, 10.0, 24.5]).named("dig"))
            .then(Beat::stand(5.0).named("after")),
        Judged::Encounter,
    )
}
