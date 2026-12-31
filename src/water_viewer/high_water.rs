//! The water part (`levels/high_water.level.ron`): how its pools answer the
//! throws its stages ask for, and that they stand still until then.

use nalgebra::Point3;

use super::scenario::{Action, Beat, Probe, Scenario};

const LEVEL: &str = include_str!("../../levels/high_water.level.ron");

/// Every scenario of the part, in the order `--list` prints them.
pub fn scenarios() -> Vec<Scenario> {
    vec![untouched(), let_go()]
}

/// Nothing holed: no pool leaks, spills or creeps.
fn untouched() -> Scenario {
    scenario(
        "high_water_untouched",
        "High Water: every pool left alone for five minutes",
        300.0,
        vec![],
    )
}

/// When the lake's dam is holed in `high_water_let_go`, s: long after the
/// others, so that whatever of theirs could reach the cistern has.
pub(super) const LAKE_AT: f32 = 60.0;

/// The five dams, each where a throw from the place meant for it strikes: the
/// four round the ring together, then the lake's.
fn let_go() -> Scenario {
    let ring = [
        Point3::new(-12.5, 7.7, 47.7),
        Point3::new(-39.5, 8.2, 10.7),
        Point3::new(-31.3, 19.6, -54.6),
        Point3::new(-40.7, 19.5, -84.0),
    ];
    let lake = Point3::new(31.2, 25.4, -53.5);
    scenario(
        "high_water_let_go",
        "High Water: every dam holed where its stage means it to be, the lake's last",
        LAKE_AT + 150.0,
        ring.into_iter()
            .map(|centre| (1.0, centre))
            .chain([(LAKE_AT, lake)])
            .map(|(at, centre)| Beat {
                at,
                action: Action::Grenade { centre },
            })
            .collect(),
    )
}

fn scenario(
    name: &'static str,
    description: &'static str,
    duration: f32,
    beats: Vec<Beat>,
) -> Scenario {
    let probe = |name, x, y, z| Probe {
        name,
        at: Point3::new(x, y, z),
    };
    Scenario {
        name,
        description,
        level: LEVEL,
        duration,
        beats,
        probes: vec![
            probe("cistern", 18.0, 3.0, 7.0),
            probe("tank", -13.0, 8.0, 58.0),
            probe("rise pit", -13.0, 7.0, 43.0),
            probe("drain pit", -29.0, 8.0, 11.0),
            probe("reservoir", -36.0, 20.0, -55.0),
            probe("well", -24.0, 16.0, -55.0),
            probe("pool", -49.0, 19.0, -84.0),
            probe("lift pit", -34.0, 15.0, -84.0),
            probe("shaft", -22.5, 15.0, -84.0),
            probe("lake", 10.0, 26.0, -54.0),
        ],
        camera: (Point3::new(-75.0, 85.0, 85.0), Point3::new(5.0, 5.0, -15.0)),
    }
}
