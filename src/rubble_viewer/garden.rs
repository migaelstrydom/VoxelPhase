//! The stations of `levels/rubble_garden.level.ron`, the rubble play-test
//! level, as scenarios: what each station promises a player, held as a test.

use std::sync::LazyLock;

use nalgebra::Point3;
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};

use super::driver::Run;
use super::scenario::{Blast, Scenario};
use super::scenarios::largest;

const GARDEN: &str = include_str!("../../levels/rubble_garden.level.ron");
/// The garden on the lattice the test arena uses, 1 m a voxel: coarse enough that
/// a hull's inset is a hundredth of a voxel, and a tenth of a voxel shows.
static COARSE_GARDEN: LazyLock<String> = LazyLock::new(|| {
    let coarse = GARDEN.replace("voxel_size: 0.5", "voxel_size: 1.0");
    assert_ne!(
        coarse, GARDEN,
        "the garden's voxel size is written otherwise"
    );
    coarse
});

/// Every garden scenario, in the order `--list` prints them.
pub fn scenarios() -> Vec<Scenario> {
    vec![
        tall_columns(),
        short_columns(),
        boundary_column(),
        table_one_leg(),
        table_every_leg(),
        hoodoo_stem(),
        island_chip(),
        stalactite_root(),
        pavilion_piers(),
        short_bridge(),
        long_bridge(),
        lip_root(),
        lip_underside(),
        hill_free_for_all(),
        hill_shell(),
        fins_and_walls(),
        coarse_hill(),
        coarse_fins(),
    ]
}

fn grenade(x: f32, y: f32, z: f32) -> Blast {
    Blast::grenade(Point3::new(x, y, z))
}

/// Passes when something of at least `min` samples fell.
fn something_fell(run: &Run, min: usize) -> Result<(), String> {
    match largest(run) {
        n if n >= min => Ok(()),
        n => Err(format!(
            "expected a fragment of at least {min} samples, largest {n}"
        )),
    }
}

/// Passes when nothing of `max` samples or more fell.
fn nothing_big_fell(run: &Run, max: usize) -> Result<(), String> {
    match largest(run) {
        n if n < max => Ok(()),
        n => Err(format!(
            "expected nothing of {max} samples or more to fall, a fragment of {n} did"
        )),
    }
}

fn tall_columns() -> Scenario {
    Scenario {
        name: "garden_tall_columns",
        description:
            "garden back row: a grenade at the foot of each 10 m column drops the thin ones whole",
        level: GARDEN,
        blasts: vec![
            grenade(15.9, 2.6, 84.0),
            grenade(22.4, 2.6, 84.0),
            grenade(27.9, 2.6, 84.0),
            grenade(32.2, 2.6, 84.0),
            grenade(35.9, 2.6, 84.0),
            grenade(39.1, 2.6, 84.0),
        ],
        known_gap: None,
        expect: |run| something_fell(run, 80),
    }
}

fn short_columns() -> Scenario {
    Scenario {
        name: "garden_short_columns",
        description: "garden front row: a grenade at the foot of each 3.5 m column drops it",
        level: GARDEN,
        blasts: vec![
            grenade(29.2, 2.6, 77.0),
            grenade(33.4, 2.6, 77.0),
            grenade(37.1, 2.6, 77.0),
        ],
        known_gap: None,
        expect: |run| something_fell(run, 15),
    }
}

fn boundary_column() -> Scenario {
    Scenario {
        name: "garden_boundary_column",
        description: "garden corner: a column against the segment's edge drops like any other",
        level: GARDEN,
        // It stands 0.7 m from the segment's open edge: whether it tumbles
        // over that once it has landed is the luck of its spin.
        blasts: vec![grenade(1.6, 1.6, 95.0)],
        known_gap: None,
        expect: |run| something_fell(run, 8),
    }
}

fn table_one_leg() -> Scenario {
    Scenario {
        name: "garden_table_one_leg",
        description: "garden table: with one leg blown it stands on the other three",
        level: GARDEN,
        blasts: vec![grenade(23.6, 3.0, 39.6)],
        known_gap: None,
        expect: |run| nothing_big_fell(run, 50),
    }
}

fn table_every_leg() -> Scenario {
    Scenario {
        name: "garden_table_every_leg",
        description: "garden table: with every leg blown the slab falls",
        level: GARDEN,
        blasts: vec![
            grenade(23.6, 3.0, 39.6),
            grenade(28.4, 3.0, 39.6),
            grenade(23.6, 3.0, 44.4),
            grenade(28.4, 3.0, 44.4),
        ],
        known_gap: None,
        expect: |run| something_fell(run, 500),
    }
}

fn hoodoo_stem() -> Scenario {
    Scenario {
        name: "garden_hoodoo_stem",
        description: "garden hoodoo: blowing the stem drops the cap",
        level: GARDEN,
        blasts: vec![grenade(14.6, 4.0, 48.0)],
        known_gap: None,
        expect: |run| something_fell(run, 150),
    }
}

fn island_chip() -> Scenario {
    Scenario {
        name: "garden_island_chip",
        description: "garden island: a grenade on its edge chips it, and it stays in the sky",
        level: GARDEN,
        blasts: vec![grenade(17.5, 14.2, 34.0)],
        known_gap: None,
        expect: |run| nothing_big_fell(run, 50),
    }
}

fn stalactite_root() -> Scenario {
    Scenario {
        name: "garden_stalactite_root",
        description: "garden pavilion: a grenade at the root of the thickest stalactite drops it",
        level: GARDEN,
        blasts: vec![grenade(21.5, 7.6, 59.0)],
        known_gap: None,
        expect: |run| something_fell(run, 30),
    }
}

/// The play-test case: both piers cut, the roof and its stalactites come
/// down together, and whatever it cracks into must not carry flaps or strips
/// thinner than the roof drew them.
fn pavilion_piers() -> Scenario {
    Scenario {
        name: "garden_pavilion_piers",
        description: "garden pavilion: both piers cut, the roof drops with its stalactites",
        level: GARDEN,
        blasts: vec![
            grenade(19.0, 3.0, 60.0),
            grenade(29.0, 3.0, 60.0),
            grenade(19.0, 6.0, 60.0),
            grenade(29.0, 6.0, 60.0),
        ],
        known_gap: None,
        expect: |run| something_fell(run, 300),
    }
}

fn short_bridge() -> Scenario {
    Scenario {
        name: "garden_short_bridge",
        description: "garden bridges: the 6 m deck cut at both ends, a grenade each, falls",
        level: GARDEN,
        blasts: vec![grenade(8.2, 8.0, 8.0), grenade(13.8, 8.0, 8.0)],
        known_gap: None,
        expect: |run| something_fell(run, 50),
    }
}

fn long_bridge() -> Scenario {
    Scenario {
        name: "garden_long_bridge",
        description: "garden bridges: the 28 m deck cut at both ends, two grenades each, falls",
        level: GARDEN,
        blasts: vec![
            grenade(8.8, 8.0, 24.0),
            grenade(8.8, 7.5, 24.0),
            grenade(35.2, 8.0, 24.0),
            grenade(35.2, 7.5, 24.0),
        ],
        known_gap: None,
        expect: |run| something_fell(run, 300),
    }
}

fn lip_root() -> Scenario {
    Scenario {
        name: "garden_lip_root",
        description:
            "garden cliff: grenades on the cliff top along the root of the 0.7 m lip drop it",
        level: GARDEN,
        blasts: vec![
            grenade(84.4, 12.0, 50.5),
            grenade(84.4, 12.0, 52.0),
            grenade(84.4, 12.0, 53.5),
        ],
        known_gap: None,
        expect: |run| something_fell(run, 10),
    }
}

fn lip_underside() -> Scenario {
    Scenario {
        name: "garden_lip_underside",
        description: "garden cliff: grenades under the thinnest lip, against the face",
        level: GARDEN,
        blasts: vec![grenade(83.5, 10.5, 51.0), grenade(83.5, 10.5, 53.0)],
        known_gap: None,
        expect: |_| Ok(()),
    }
}

/// Grenades thrown at random over the cave hill: the free-for-all.
fn hill_free_for_all() -> Scenario {
    let mut rng = StdRng::seed_from_u64(7);
    let blasts = (0..30)
        .map(|_| {
            let (x, z) = (rng.gen_range(54.0..70.0), rng.gen_range(50.0..66.0));
            let r = ((x - 62.0f32).powi(2) + (z - 58.0f32).powi(2)).sqrt();
            let surface = 2.0 + 4.5 * (1.0 + (std::f32::consts::PI * r / 11.0).cos());
            grenade(x, surface + rng.gen_range(-1.5..0.5), z)
        })
        .collect();
    Scenario {
        name: "garden_hill",
        description: "garden hill: 30 seeded grenades into the caves; nothing left may float",
        level: GARDEN,
        blasts,
        known_gap: None,
        expect: |_| Ok(()),
    }
}

/// The play-test case: grenades round the hill's foot free its shell, a
/// hollow dome too intricate for one body's hulls to hold without covering
/// the hollow.
fn hill_shell() -> Scenario {
    let blasts = [(9.0, 3.0), (8.0, 4.5)]
        .into_iter()
        .flat_map(|(radius, height)| {
            (0..14).map(move |k| {
                let angle = k as f32 * std::f32::consts::TAU / 14.0;
                grenade(
                    62.0 + radius * angle.cos(),
                    height,
                    58.0 + radius * angle.sin(),
                )
            })
        })
        .collect();
    Scenario {
        name: "garden_hill_shell",
        description: "garden hill: a ring of grenades round its foot drops the hollow shell",
        level: GARDEN,
        blasts,
        known_gap: None,
        expect: |run| match largest(run) {
            n if n >= 1000 => Ok(()),
            n => Err(format!(
                "expected the shell to come down, largest fragment {n}"
            )),
        },
    }
}

fn fins_and_walls() -> Scenario {
    Scenario {
        name: "garden_fins_and_walls",
        description: "garden fins and slab walls: a grenade through the root of each",
        level: GARDEN,
        blasts: vec![
            grenade(54.0, 3.0, 33.0),
            grenade(58.0, 3.0, 33.0),
            grenade(62.0, 3.0, 33.0),
            grenade(66.0, 3.0, 33.0),
            grenade(62.0, 3.0, 11.2),
            grenade(62.0, 3.0, 16.7),
            grenade(62.0, 3.0, 21.5),
        ],
        known_gap: None,
        expect: |_| Ok(()),
    }
}

fn coarse_hill() -> Scenario {
    Scenario {
        name: "coarse_hill",
        description: "garden hill at 1 m voxels: the same 30 grenades into the caves",
        level: &COARSE_GARDEN,
        expect: |run| something_fell(run, 20),
        ..hill_free_for_all()
    }
}

/// Fins one sample thick, standing in the ground by a ridge: a hull that
/// reaches a hair under the ridge is thrown out of it.
fn coarse_fins() -> Scenario {
    Scenario {
        name: "coarse_fins",
        description: "garden fins at 1 m voxels: a grenade through the root of each",
        level: &COARSE_GARDEN,
        expect: |run| something_fell(run, 30),
        ..fins_and_walls()
    }
}
