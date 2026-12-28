//! The crossing from peak to peak (`levels/peak_to_peak.level.ron`), played
//! from its start to its lit brazier, and each of its stages played from the
//! island it begins on.

use nalgebra::{Point3, Vector3};

use crate::anim_viewer::{Beat, Script};
use crate::projectile::GrenadeConfig;

use super::platform_room_scenarios::{await_platform, jump, run, walk};
use super::scenario::{CameraRig, Judged, Scenario};

const LEVEL: &str = "levels/peak_to_peak.level.ron";

/// How high over the ground a grenade leaves the hand, m.
const HAND_HEIGHT: f32 = 1.2;

/// One stage: the island it begins on, and what is done from there to the
/// next.
struct Stage {
    name: &'static str,
    summary: &'static str,
    /// Where it begins, `(x, z)`.
    start: (f32, f32),
    beats: Vec<Beat>,
    /// What its film looks at.
    watch: Point3<f32>,
}

pub fn catalogue() -> Vec<Scenario> {
    let stages = [near_peak(), through_the_wall(), up_the_lift(), far_peak()];
    let whole = Stage {
        name: "crossing",
        summary: "Peak to peak: the whole crossing, both solids and the brazier",
        start: stages[0].start,
        beats: stages
            .iter()
            .flat_map(|stage| stage.beats.clone())
            .collect(),
        watch: Point3::new(22.0, 15.0, 65.0),
    };
    stages
        .into_iter()
        .chain([whole])
        .map(Stage::scenario)
        .collect()
}

impl Stage {
    fn scenario(self) -> Scenario {
        let script = Script::new().then(Beat::stand(0.5));
        Scenario {
            name: self.name,
            summary: self.summary,
            level: LEVEL,
            start: self.start,
            yaw: 0.0,
            script: self.beats.into_iter().fold(script, Script::then),
            camera: CameraRig::side()
                .with_azimuth(60.0)
                .with_elevation(30.0)
                .with_distance(60.0)
                .watching(self.watch),
            judged: Judged::Objective,
        }
    }
}

/// Throw from the ground at `from` so that the grenade comes down on `to`, by
/// the flatter of the two arcs that do, and stand for `seconds`.
fn lob(seconds: f32, from: (f32, f32, f32), to: (f32, f32, f32)) -> Beat {
    let grenade = GrenadeConfig::default();
    let way = Vector3::new(to.0 - from.0, to.1 - from.1 - HAND_HEIGHT, to.2 - from.2);
    let (far, up) = (way.xz().norm(), way.y);
    let square = grenade.throw_speed.powi(2);
    let drop = grenade.gravity * far;
    let reach = square * square - grenade.gravity * (drop * far + 2.0 * up * square);
    let climb = ((square - reach.max(0.0).sqrt()) / drop).atan();
    // What the camera has to look at for the throw to climb that steeply.
    let pitch = (climb - grenade.upward_offset) / grenade.pitch_influence;
    Beat::stand(seconds).throwing_at(Vector3::new(way.x, far * pitch.tan(), way.z))
}

/// Room M8 and the solid's first column. The piper goes once its bomb has
/// done its work: from the ferry there is no stepping aside.
fn near_peak() -> Stage {
    let start = (18.4, 10.4);
    Stage {
        name: "crossing_near_peak",
        summary:
            "Peak to peak, stage 1: the solid's first column, a borrowed bomb, and the ride to S1",
        start,
        beats: vec![
            lob(3.0, (18.4, 15.0, 10.4), (44.0, 17.4, 32.4)).named("the solid's column"),
            walk(start, (20.3, 9.7)).named("to the brow"),
            Beat::stand(2.4).named("stand for the piper"),
            lob(1.2, (20.4, 15.0, 9.7), (20.8, 10.6, 32.5)).named("the piper"),
            walk((20.4, 9.7), (18.2, 10.7)).named("behind the wall"),
            await_platform(1.2, 15.3, 14.85, 9.5).named("wait for it"),
            walk((18.1, 10.7), (15.8, 10.0)).named("aboard"),
            await_platform(1.0, 15.3, 9.85, 29.7).named("ride"),
            walk((15.2, 29.7), (15.6, 34.0)).named("off"),
        ],
        watch: Point3::new(24.0, 13.0, 20.0),
    }
}

/// Room M6 and the post across the solid's track.
fn through_the_wall() -> Stage {
    let start = (15.6, 34.0);
    Stage {
        name: "crossing_wall",
        summary: "Peak to peak, stage 2: the wall, the solid's post, and the ride to S2",
        start,
        beats: vec![
            lob(2.0, (15.6, 10.0, 34.0), (20.8, 10.6, 32.5)).named("the piper, if it lives"),
            walk(start, (20.0, 38.8)).named("to the dock"),
            lob(3.0, (20.0, 10.0, 38.8), (20.0, 11.4, 50.0)).named("over the slot"),
            lob(3.0, (20.0, 10.0, 38.8), (44.0, 17.4, 50.6)).named("the solid's post"),
            await_platform(0.6, 20.0, 9.85, 41.2).named("wait for it"),
            walk((20.0, 38.8), (20.0, 41.0)).named("aboard"),
            await_platform(1.0, 20.0, 9.85, 61.0).named("ride"),
            run((20.0, 61.0), (20.0, 65.0)).named("off"),
        ],
        watch: Point3::new(28.0, 12.0, 50.0),
    }
}

/// Room M7 in its mirror, and the solid's third column.
fn up_the_lift() -> Stage {
    let start = (20.7, 71.1);
    let cut = |x| lob(2.5, (21.8, 10.0, 67.9), (x, 13.7, 73.6)).named("cut");
    Stage {
        name: "crossing_lift",
        summary: "Peak to peak, stage 3: the second solid, the lift, and the solid's third column",
        start,
        beats: vec![
            walk((20.0, 65.0), start).named("to the edge"),
            Beat::stand(0.5),
            jump(0.9, 0.0, 1.0).named("onto the lift"),
            walk((20.7, 72.8), (20.7, 74.6)),
            Beat::stand(0.4),
            jump(1.0, -1.0, 0.0).named("onto the slab"),
            Beat::stand(0.3),
            walk((17.7, 74.95), (5.6, 74.7)).named("along the tongue"),
            jump(1.5, -1.0, 0.0).named("to the cave"),
            walk((0.4, 74.7), (-1.1, 74.7)).named("take it"),
            Beat::stand(0.4),
            walk((-1.1, 74.7), (0.3, 74.7)),
            jump(1.6, 1.0, 0.0).named("back"),
            Beat::stand(0.3),
            walk((6.2, 74.7), (19.4, 74.7)).named("back along it"),
            Beat::stand(0.4),
            walk((19.6, 74.7), (20.4, 74.7)).named("down to the lift"),
            Beat::stand(0.6),
            walk((21.0, 74.6), (21.4, 70.6)).named("ashore"),
            Beat::stand(0.3),
            walk((21.4, 70.4), (21.8, 67.9)).named("ashore"),
            Beat::stand(0.4),
            cut(19.0),
            cut(18.8),
            cut(19.4),
            cut(19.2),
            walk((21.9, 67.7), (20.5, 70.8)).named("to the edge"),
            await_platform(1.4, 20.0, 12.35, 74.6).named("wait for it"),
            jump(0.9, 0.0, 1.0).named("aboard"),
            walk((20.5, 73.0), (21.1, 74.0)).named("aboard"),
            await_platform(0.7, 20.0, 18.85, 74.6).named("ride"),
            walk((21.1, 74.0), (21.1, 80.0)).named("off"),
        ],
        watch: Point3::new(16.0, 15.0, 75.0),
    }
}

/// The third column, the block at the crossing, the last ferry, and the solid
/// at its dock.
fn far_peak() -> Stage {
    let start = (21.1, 80.0);
    Stage {
        name: "crossing_far_peak",
        summary: "Peak to peak, stage 4: the solid across the last ferry's track, and the brazier",
        start,
        beats: vec![
            lob(3.0, (21.1, 19.0, 80.0), (44.0, 20.6, 82.0)).named("the third column"),
            walk(start, (21.0, 85.4)).named("to the brink"),
            lob(3.0, (21.0, 19.0, 85.4), (17.4, 18.6, 103.4)).named("the block"),
            await_platform(0.6, 21.0, 18.85, 88.0).named("wait for it"),
            walk((21.0, 85.4), (21.0, 87.8)).named("aboard"),
            await_platform(1.0, 21.0, 18.85, 120.4).named("ride"),
            walk((21.0, 120.4), (21.0, 125.0)).named("off"),
            walk((21.0, 125.0), (8.0, 124.0)).named("along the shore"),
            await_platform(0.6, 8.0, 18.75, 121.0).named("wait for the solid"),
            walk((8.0, 124.0), (8.0, 121.2)).named("take it"),
            walk((8.0, 121.2), (8.0, 125.0)).named("back"),
            walk((8.0, 125.0), (12.0, 127.0)).named("to the brazier"),
            Beat::stand(2.0),
        ],
        watch: Point3::new(22.0, 18.0, 104.0),
    }
}
