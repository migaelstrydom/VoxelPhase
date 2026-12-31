//! Places in the shipped levels where water runs fast and falls far: what is
//! drawn of it is hardest to keep whole there.

use nalgebra::Point3;

use super::scenario::{Action, Beat, Probe, Scenario};

const INTRO: &str = include_str!("../../levels/intro.level.ron");
const WATER_PARK: &str = include_str!("../../levels/water_park.level.ron");
const ISLAND_SEA: &str = include_str!("../../levels/island_sea.level.ron");

/// Every scenario in a shipped level, in the order `--list` prints them.
pub fn scenarios() -> Vec<Scenario> {
    vec![
        intro_breach(),
        water_park_dam(),
        water_park_undercroft(),
        island_sea(),
    ]
}

/// Grenades at one second in, all at once.
fn grenades(at: &[(f32, f32, f32)]) -> Vec<Beat> {
    (at.iter())
        .map(|&(x, y, z)| Beat {
            at: 1.0,
            action: Action::Grenade {
                centre: Point3::new(x, y, z),
            },
        })
        .collect()
}

fn intro_breach() -> Scenario {
    Scenario {
        name: "intro_breach",
        description: "the intro's lake let out over its lip by four grenades, down a cliff",
        level: INTRO,
        duration: 20.0,
        beats: grenades(&[
            (10.5, 18.0, -120.0),
            (12.0, 16.8, -120.0),
            (13.5, 15.4, -120.0),
            (11.0, 16.0, -120.0),
        ]),
        probes: Vec::new(),
        camera: (
            Point3::new(14.8, 18.4, -118.0),
            Point3::new(11.0, 16.8, -120.0),
        ),
    }
}

fn water_park_dam() -> Scenario {
    Scenario {
        name: "water_park_dam",
        description: "water_park's dam breached by two grenades",
        level: WATER_PARK,
        duration: 20.0,
        beats: grenades(&[(-49.0, 8.0, 40.0), (-49.0, 6.5, 40.0)]),
        probes: Vec::new(),
        camera: (Point3::new(-46.8, 9.6, 40.6), Point3::new(-49.8, 7.9, 41.8)),
    }
}

fn water_park_undercroft() -> Scenario {
    Scenario {
        name: "water_park_undercroft",
        description: "water_park's pond let through the roof of the cavern under it",
        level: WATER_PARK,
        duration: 10.0,
        beats: grenades(&[(-60.0, 4.8, -6.0)]),
        probes: vec![Probe {
            name: "cavern",
            at: Point3::new(-60.0, 0.0, -6.0),
        }],
        camera: (Point3::new(-47.2, 2.6, -6.9), Point3::new(-60.0, 2.0, -6.4)),
    }
}

fn island_sea() -> Scenario {
    Scenario {
        name: "island_sea",
        description: "island_sea left alone: its falls, its streams and the sea's shore",
        level: ISLAND_SEA,
        duration: 10.0,
        beats: Vec::new(),
        probes: Vec::new(),
        camera: (Point3::new(38.0, 0.9, 9.5), Point3::new(38.0, 0.0, 8.0)),
    }
}
