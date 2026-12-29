//! The crossing from peak to peak (`levels/peak_to_peak.level.ron`), played
//! from its start to its lit brazier.

use nalgebra::Point3;

use crate::anim_viewer::{Beat, Script};

use super::moves::{await_platform, jump, lob, platform_docked, run, walk};
use super::scenario::{CameraRig, Judged, Scenario};

/// Where it begins, `(x, z)`.
const START: (f32, f32) = (18.4, 10.4);

pub fn catalogue() -> Vec<Scenario> {
    vec![crossing()]
}

fn crossing() -> Scenario {
    let stages = [near_peak(), through_the_wall(), up_the_lift(), far_peak()];
    Scenario {
        name: "crossing",
        summary: "Peak to peak: the whole crossing, both solids and the brazier",
        level: "levels/peak_to_peak.level.ron",
        start: START,
        yaw: 0.0,
        script: stages
            .into_iter()
            .flatten()
            .fold(Script::new().then(Beat::stand(0.5)), Script::then),
        camera: CameraRig::side()
            .with_azimuth(60.0)
            .with_elevation(30.0)
            .with_distance(60.0)
            .watching(Point3::new(22.0, 15.0, 65.0)),
        judged: Judged::Objective,
    }
}

/// Room M8 and the solid's first column. The piper goes once its bomb has
/// done its work: from the ferry there is no stepping aside.
fn near_peak() -> Vec<Beat> {
    vec![
        lob(3.0, [18.4, 15.0, 10.4], [44.0, 17.4, 32.4]).named("the solid's column"),
        walk(START, (20.3, 9.7)).named("to the brow"),
        Beat::stand(2.4).named("stand for the piper"),
        lob(1.2, [20.4, 15.0, 9.7], [20.8, 10.6, 32.5]).named("the piper"),
        walk((20.4, 9.7), (18.2, 10.7)).named("behind the wall"),
        await_platform(1.2, 15.3, 14.85, 9.5).named("wait for it"),
        walk((18.1, 10.7), (15.8, 10.0)).named("aboard"),
        await_platform(1.0, 15.3, 9.85, 29.7).named("ride"),
        walk((15.2, 29.7), (15.6, 34.0)).named("off"),
    ]
}

/// Room M6 and the post across the solid's track.
fn through_the_wall() -> Vec<Beat> {
    let start = (15.6, 34.0);
    vec![
        lob(2.0, [15.6, 10.0, 34.0], [20.8, 10.6, 32.5]).named("the piper, if it lives"),
        walk(start, (20.0, 38.8)).named("to the dock"),
        lob(3.0, [20.0, 10.0, 38.8], [20.0, 11.4, 50.0]).named("over the slot"),
        lob(3.0, [20.0, 10.0, 38.8], [44.0, 17.4, 50.6]).named("the solid's post"),
        await_platform(0.6, 20.0, 9.85, 41.2).named("wait for it"),
        walk((20.0, 38.8), (20.0, 41.0)).named("aboard"),
        await_platform(1.0, 20.0, 9.85, 61.0).named("ride"),
        run((20.0, 61.0), (20.0, 65.0)).named("off"),
    ]
}

/// Room M7 in its mirror.
fn up_the_lift() -> Vec<Beat> {
    let start = (20.8, 71.1);
    let cut = |x| lob(2.5, [21.8, 10.0, 67.9], [x, 13.2, 73.8]).named("cut");
    vec![
        walk((20.0, 65.0), start).named("to the edge"),
        Beat::stand(0.5),
        jump(0.9, 0.0, 1.0).named("onto the lift"),
        walk((20.8, 72.8), (20.8, 74.3)),
        Beat::stand(0.4),
        jump(1.0, -1.0, 0.0).named("onto the slab"),
        Beat::stand(0.3),
        walk((18.6, 74.3), (5.6, 74.3)).named("along the tongue"),
        jump(1.5, -1.0, 0.0).named("to the table"),
        walk((0.4, 74.3), (-1.1, 74.5)).named("take it"),
        Beat::stand(0.4),
        walk((-1.1, 74.5), (0.3, 74.3)),
        jump(1.6, 1.0, 0.0).named("back"),
        Beat::stand(0.3),
        walk((6.2, 74.3), (19.6, 74.3)).named("back along it"),
        Beat::stand(0.4),
        jump(1.4, 0.0, -1.0).named("ashore"),
        walk((19.8, 70.2), (21.8, 67.9)).named("ashore"),
        Beat::stand(0.4),
        cut(19.8),
        cut(19.6),
        walk((21.9, 67.7), (20.5, 70.8)).named("to the edge"),
        await_platform(1.4, 20.0, 12.35, 74.3).named("wait for it"),
        jump(0.9, 0.0, 1.0).named("aboard"),
        walk((20.5, 73.0), (20.8, 73.8)).named("aboard"),
        await_platform(0.7, 20.0, 18.85, 74.3).named("ride"),
        walk((20.8, 73.8), (20.8, 80.0)).named("off"),
    ]
}

/// The third column, the block at the crossing, the last ferry, and the solid
/// at its dock.
fn far_peak() -> Vec<Beat> {
    let start = (20.8, 80.0);
    vec![
        lob(3.0, [20.8, 19.0, 80.0], [44.0, 20.6, 82.0]).named("the third column"),
        walk(start, (21.0, 85.4)).named("to the brink"),
        lob(3.0, [21.0, 19.0, 85.4], [17.4, 18.6, 103.4]).named("the block"),
        await_platform(0.6, 21.0, 18.85, 88.0).named("wait for it"),
        walk((21.0, 85.4), (21.0, 87.8)).named("aboard"),
        await_platform(1.0, 21.0, 18.85, 120.4).named("ride"),
        walk((21.0, 120.4), (21.0, 125.0)).named("off"),
        walk((21.0, 125.0), (8.0, 124.0)).named("along the shore"),
        platform_docked(1.0, 8.0, 18.75, 121.0).named("wait for the solid"),
        walk((8.0, 124.0), (8.0, 121.2)).named("take it"),
        walk((8.0, 121.2), (8.0, 125.0)).named("back"),
        walk((8.0, 125.0), (12.0, 127.0)).named("to the brazier"),
        Beat::stand(2.0),
    ]
}
