//! The puzzle rooms of `levels/rooms/` whose way out is water: how the room's
//! water answers each breach a player might make, and how it runs until one.

use nalgebra::Point3;

use super::scenario::{Action, Beat, Probe, Scenario};

const W1: &str = include_str!("../../levels/rooms/w1_flood_the_hollow.level.ron");
const W2: &str = include_str!("../../levels/rooms/w2_drain_the_pit.level.ron");
const W3: &str = include_str!("../../levels/rooms/w3_which_bank.level.ron");
const W4: &str = include_str!("../../levels/rooms/w4_turn_the_stream.level.ron");
const C11: &str = include_str!("../../levels/rooms/c11_washed_off.level.ron");

/// Every room scenario, in the order `--list` prints them.
pub fn scenarios() -> Vec<Scenario> {
    vec![
        w1_breach(4.5),
        w1_breach(1.5),
        w2_breach(1.5),
        w2_breach(6.0),
        w3_breach(),
        w4_stream(),
        w4_breach(),
        c11_flood(),
    ]
}

/// W1's dam holed from the pit's side, `height` above the pit's floor:
/// chest height is where a grenade thrown from the floor strikes it.
fn w1_breach(height: f32) -> Scenario {
    let (name, description) = if height > 2.0 {
        (
            "room_w1_breach_high",
            "W1: the dam holed above the island's height, where a lobbed throw strikes it",
        )
    } else {
        (
            "room_w1_breach_chest",
            "W1: the dam holed at chest height, low enough to drown its own outlet",
        )
    };
    Scenario {
        name,
        description,
        level: W1,
        duration: 240.0,
        beats: vec![Beat {
            at: 1.0,
            action: Action::Grenade {
                centre: Point3::new(11.2, 5.0 + height, 20.0),
            },
        }],
        probes: vec![
            Probe {
                name: "reservoir",
                at: Point3::new(6.0, 7.0, 20.0),
            },
            Probe {
                name: "pit",
                at: Point3::new(17.0, 6.0, 14.0),
            },
        ],
        camera: (Point3::new(21.0, 15.0, 13.0), Point3::new(11.0, 7.0, 20.0)),
    }
}

/// W2's dam holed from the channel's side, `height` above the channel's
/// floor: chest height for a throw from the channel, high for one from the
/// rim.
fn w2_breach(height: f32) -> Scenario {
    let (name, description) = if height < 3.0 {
        (
            "room_w2_breach_low",
            "W2: the dam holed at chest height from the channel's floor",
        )
    } else {
        (
            "room_w2_breach_high",
            "W2: the dam holed high, where a throw from the rim strikes it",
        )
    };
    Scenario {
        name,
        description,
        level: W2,
        duration: 120.0,
        beats: vec![Beat {
            at: 1.0,
            action: Action::Grenade {
                centre: Point3::new(25.7, 2.0 + height, 16.0),
            },
        }],
        probes: vec![
            Probe {
                name: "pit",
                at: Point3::new(12.0, 3.0, 12.0),
            },
            Probe {
                name: "channel",
                at: Point3::new(32.0, 3.0, 16.0),
            },
        ],
        camera: (Point3::new(34.0, 16.0, 4.0), Point3::new(20.0, 4.0, 16.0)),
    }
}

/// W3's west dam holed from the ledge, over the island's height: the right
/// answer.
fn w3_breach() -> Scenario {
    Scenario {
        name: "room_w3_breach",
        description: "W3: the west dam holed above the island's height",
        level: W3,
        duration: 240.0,
        beats: vec![Beat {
            at: 1.0,
            action: Action::Grenade {
                centre: Point3::new(13.0, 12.0, 34.0),
            },
        }],
        probes: vec![
            Probe {
                name: "reservoir",
                at: Point3::new(23.0, 8.0, 40.0),
            },
            Probe {
                name: "west",
                at: Point3::new(6.0, 6.0, 20.0),
            },
        ],
        camera: (Point3::new(20.0, 19.0, 12.0), Point3::new(13.0, 9.0, 30.0)),
    }
}

/// W4's stream, a metre deep and 4 m wide, before anything is done to it.
fn w4_stream() -> Scenario {
    let along = |name, z| Probe {
        name,
        at: Point3::new(11.0, 9.0, z),
    };
    Scenario {
        name: "room_w4_stream",
        description: "W4: the stream runs down its channel, left alone",
        level: W4,
        duration: 90.0,
        beats: vec![],
        probes: vec![
            along("head", 8.0),
            along("above", 14.0),
            along("gap", 21.0),
            along("below", 28.0),
            along("foot", 34.0),
        ],
        camera: (Point3::new(11.0, 11.7, 5.5), Point3::new(11.0, 9.3, 20.0)),
    }
}

/// W4's stream turned into the pit: the sand holed from the pit's floor, at
/// the height of the stream.
fn w4_breach() -> Scenario {
    Scenario {
        name: "room_w4_breach",
        description: "W4: the sand beside the stream holed at the stream's height",
        level: W4,
        duration: 240.0,
        beats: vec![Beat {
            at: 1.0,
            action: Action::Grenade {
                centre: Point3::new(15.2, 9.5, 21.0),
            },
        }],
        probes: vec![
            Probe {
                name: "above",
                at: Point3::new(11.0, 9.0, 14.0),
            },
            Probe {
                name: "below",
                at: Point3::new(11.0, 9.0, 30.0),
            },
            Probe {
                name: "pit",
                at: Point3::new(18.0, 3.0, 16.0),
            },
        ],
        camera: (Point3::new(26.0, 15.0, 13.0), Point3::new(14.0, 8.0, 21.0)),
    }
}

/// C11's dam holed at its foot: the flood that comes down the ridge.
fn c11_flood() -> Scenario {
    let along = |name, z| Probe {
        name,
        at: Point3::new(20.0, 10.2, z),
    };
    Scenario {
        name: "room_c11_flood",
        description: "C11: the dam holed at its foot, and the flood down the ridge",
        level: C11,
        duration: 40.0,
        beats: vec![Beat {
            at: 1.0,
            action: Action::Grenade {
                centre: Point3::new(20.0, 10.8, 30.8),
            },
        }],
        probes: vec![
            along("dam", 29.0),
            along("stalker", 20.0),
            along("foot", 8.0),
        ],
        camera: (Point3::new(32.0, 18.0, 10.0), Point3::new(20.0, 10.0, 20.0)),
    }
}
