//! The scenarios as tests: each runs headlessly and checks what the water
//! did.

use nalgebra::Point3;
use rayon::prelude::*;

use crate::level::{LevelObject, WaterBody};
use crate::terrain::BlastConfig;
use crate::water::field::WaterField;

use super::driver::{run as run_scenario, Run, RunConfig};
use super::high_water;
use super::scenarios::{catalogue, find};

fn run(name: &str) -> Run {
    let scenario = find(name).unwrap_or_else(|| panic!("no scenario {name}"));
    run_scenario(&scenario, RunConfig::default(), &[], |_, _, _| {}).unwrap()
}

fn probe(run: &Run, name: &str) -> Vec<Option<f32>> {
    let index = run.probe_names.iter().position(|p| *p == name).unwrap();
    run.samples.iter().map(|s| s.probes[index]).collect()
}

/// The case the network got wrong: a grenade in a running river's bed. The
/// river above the crater keeps its level while the crater fills, and the
/// river below comes back to the level it ran at before.
#[test]
fn a_crater_in_a_river_leaves_the_river_above_it_alone() {
    let run = run("river_blast");
    for name in ["upper", "above"] {
        let levels = probe(&run, name);
        let before = levels[0].unwrap();
        for (sample, level) in run.samples.iter().zip(&levels) {
            let level = level.unwrap_or_else(|| panic!("{name} dry at {}", sample.time));
            assert!(
                (level - before).abs() < 0.03,
                "{name} moved from {before} to {level} at {} s",
                sample.time
            );
        }
    }
    for name in ["below", "lower"] {
        let levels = probe(&run, name);
        let (before, after) = (levels[0].unwrap(), levels.last().unwrap().unwrap());
        assert!(
            (after - before).abs() < 0.02,
            "{name} ran at {before} before and {after} after"
        );
    }
}

/// Every scenario: the ledger balances, no cell goes below empty, and
/// nothing becomes infinite or NaN.
#[test]
fn every_scenario_conserves_water_and_stays_finite() {
    catalogue().par_iter().for_each(|scenario| {
        let run = run_scenario(scenario, RunConfig::default(), &[], |_, _, _| {}).unwrap();
        for s in &run.samples {
            assert!(s.finite, "{}: not finite at {} s", run.scenario, s.time);
            assert!(
                s.shallowest > -1.0e-9,
                "{}: a cell at {} m at {} s",
                run.scenario,
                s.shallowest,
                s.time
            );
            let scale = 1.0 + s.volume + s.sunk.abs();
            assert!(
                s.ledger_error.abs() < 1.0e-9 * scale,
                "{}: ledger off by {} m³ at {} s",
                run.scenario,
                s.ledger_error,
                s.time
            );
        }
    });
}

/// Water nothing disturbs does not move, and once it has been seen to be
/// calm, a few seconds after the level opens, it costs nothing.
#[test]
fn still_water_sleeps_where_it_stands() {
    let run = run("island_pool");
    for s in &run.samples {
        assert_eq!(s.probes, run.samples[0].probes, "moved at {} s", s.time);
        if s.time > 3.0 {
            assert_eq!(s.awake, 0, "awake chunks at {} s", s.time);
        }
    }
}

/// Water a blast set moving comes to rest, and sleeps.
#[test]
fn disturbed_water_comes_to_rest() {
    for name in ["sea_wall", "spill_merge"] {
        let run = run(name);
        let last = run.samples.last().unwrap();
        assert_eq!(
            last.awake, 0,
            "{name}: {} chunks awake at the end",
            last.awake
        );
    }
}

/// A pit opening into a closed tunnel fills it to its roof and no further,
/// then goes on rising above it.
#[test]
fn a_full_cave_takes_no_more_water() {
    const ROOF: f32 = 3.0;
    let run = run("cave_pool");
    for (s, level) in run.samples.iter().zip(probe(&run, "tunnel")) {
        if let Some(level) = level {
            assert!(level < ROOF + 0.05, "tunnel at {level} at {} s", s.time);
        }
    }
    let pit = probe(&run, "pit").last().copied().flatten().unwrap();
    assert!(pit > ROOF + 1.0, "the pit stopped at {pit}");
}

/// A pool fills only the hollow its seed lies in, from wherever in it the
/// seed is: not the valley below a lake authored above its rim, and all of
/// a pond seeded on its slope.
#[test]
fn a_pool_fills_its_own_hollow() {
    let breached = run("river");
    assert!(
        breached.samples[0].volume < 100.0,
        "a breached lake opened with {} m³",
        breached.samples[0].volume
    );
    let pond = run("island_pool");
    assert_eq!(probe(&pond, "pond")[0], Some(-1.5));
    assert_eq!(probe(&pond, "pond_open")[0], Some(-1.5));
}

/// A river runs as deep across the lattice as along it. Blending a face's
/// flow towards the dry bank ahead of it held a diagonal river 11 cm high
/// here and rising, as if its bed were rougher.
#[test]
fn a_river_runs_as_deep_across_the_lattice_as_along_it() {
    let run = run("bearing");
    let (along, across) = (probe(&run, "along"), probe(&run, "across"));
    let (along, across) = (
        along.last().unwrap().unwrap(),
        across.last().unwrap().unwrap(),
    );
    assert!(
        (along - across).abs() < 0.02,
        "along the lattice at {along}, across it at {across}"
    );
}

/// Room W1's promise: a grenade that holes the dam above the island's height
/// floods the pit to the island's top (10.0), within a swimmer's reach of its
/// lip and no deeper than a wade over it. A hole lower down stops passing
/// water once the pit rises over it, short of the island.
#[test]
fn room_w1_a_high_breach_floods_the_pit_to_the_island() {
    const ISLAND_TOP: f32 = 10.0;
    let run = run("room_w1_breach_high");
    let pit = probe(&run, "pit").last().copied().flatten();
    let pit = pit.unwrap_or_else(|| panic!("the pit is dry"));
    assert!(
        (ISLAND_TOP - 0.2..ISLAND_TOP + 0.2).contains(&pit),
        "the pit stands at {pit}, not within 0.2 m of the island's top at {ISLAND_TOP}"
    );
}

/// Room W2's promise: the dam holed low, from the channel's floor, drains the
/// pit to a wade over the exit on its floor (2.0); holed high, from the rim,
/// it leaves the pit too deep to reach the exit from its surface.
#[test]
fn room_w2_only_a_low_breach_drains_the_pit() {
    const WADE: f32 = 3.0;
    let low = run("room_w2_breach_low");
    let low = probe(&low, "pit").last().copied().flatten().unwrap_or(2.0);
    assert!(
        low < WADE,
        "holed low, the pit stands at {low}, over {WADE}"
    );
    let high = run("room_w2_breach_high");
    let high = probe(&high, "pit").last().copied().flatten();
    let high = high.unwrap_or_else(|| panic!("holed high, the pit drained dry"));
    assert!(
        high > 5.0,
        "holed high, the pit fell to {high}: the exit is in reach"
    );
}

/// Room W4's stream runs smooth for as long as nothing touches it. Faces
/// that trade speed over a deep face's whole depth make momentum from
/// nothing where a thin film runs beside it, and the stream then heaves by
/// itself after less than a minute, by a quarter of its depth.
#[test]
fn room_w4_the_stream_lies_smooth_left_alone() {
    let run = run("room_w4_stream");
    let end = run.samples.last().unwrap().time;
    for name in ["head", "above", "gap", "below", "foot"] {
        let levels = probe(&run, name);
        let last: Vec<f32> = (run.samples.iter().zip(&levels))
            .filter(|(sample, _)| sample.time > end - 10.0)
            .map(|(_, level)| level.unwrap_or_else(|| panic!("the stream is dry at its {name}")))
            .collect();
        let highest = last.iter().copied().fold(f32::MIN, f32::max);
        let lowest = last.iter().copied().fold(f32::MAX, f32::min);
        assert!(
            highest - lowest < 0.01,
            "at its {name} the stream ranges from {lowest} to {highest}"
        );
    }
}

/// A grenade in the ground beside a waterfall leaves the water it has in
/// the air there, every fall pouring, and the white water at its foot.
#[test]
fn a_blast_beside_a_waterfall_takes_nothing_from_it() {
    /// The falls pouring, the water in the air, m³, and the foam in all.
    fn waterfall(field: &WaterField) -> (usize, f64, f32) {
        let falls = field.falls();
        let foam = (0..field.cells().len())
            .flat_map(|slot| &field.cells().water(slot).foam)
            .sum();
        let pouring = falls.iter().filter(|fall| fall.flies()).count();
        (pouring, falls.aloft(), foam)
    }
    let mut scenario = find("cliff_fall").unwrap();
    scenario.duration = 30.0;
    let mut checked = false;
    run_scenario(
        &scenario,
        RunConfig::default(),
        &[30.0],
        |_, terrain, field| {
            let (pouring, aloft, foam) = waterfall(field);
            assert!(pouring > 0 && aloft > 0.1 && foam > 1.0);
            // In the plateau, in the same 8 m of ground as the fall.
            let centre = Point3::new(-2.0, 8.0, 5.5);
            terrain.detonate(centre, &BlastConfig::fixed_radius(1.5));
            terrain.update();
            field.on_terrain_update(terrain);
            assert_eq!(waterfall(field), (pouring, aloft, foam));
            checked = true;
        },
    )
    .unwrap();
    assert!(checked);
}

/// High Water's promise at rest: every pool opens at the level the level file
/// gives it, for one with a hole in its wall opens lower or dry; what no pool
/// is authored in, the pit and the well to be filled, opens dry; and until a
/// dam is holed none of it changes.
#[test]
fn high_water_stands_still_until_a_dam_is_holed() {
    const STILL: f32 = 0.02;
    let scenario = find("high_water_untouched").unwrap();
    let water = scenario.level().unwrap().water.unwrap();
    let authored = |at: Point3<f32>| {
        water.bodies.iter().find_map(|body| match body {
            WaterBody::Pool {
                seed,
                surface_level,
            } if *seed == (at.x, at.z) => Some(*surface_level),
            _ => None,
        })
    };
    let pools = scenario.probes.iter().filter_map(|p| authored(p.at));
    assert_eq!(
        pools.count(),
        water.bodies.len(),
        "a pool no probe stands in"
    );

    let run = run("high_water_untouched");
    for (index, place) in scenario.probes.iter().enumerate() {
        let wanted = authored(place.at);
        for s in &run.samples {
            let stands = s.probes[index];
            let as_authored = match (wanted, stands) {
                (Some(wanted), Some(stands)) => (stands - wanted).abs() < STILL,
                (wanted, stands) => wanted == stands,
            };
            assert!(
                as_authored,
                "{}: {stands:?} at {} s, authored {wanted:?}",
                place.name, s.time
            );
        }
    }
}

/// High Water's promise at play: each dam holed where its stage means it to
/// be puts the water where the way on needs it, and none but the lake's
/// brings any to the cistern.
#[test]
fn high_water_let_go_opens_every_way_on() {
    let run = run("high_water_let_go");
    let cistern = probe(&run, "cistern");
    let before = cistern[0].unwrap();
    for (sample, level) in run.samples.iter().zip(&cistern) {
        if sample.time < high_water::LAKE_AT {
            let level = level.unwrap();
            assert!(
                (level - before).abs() < 0.02,
                "the cistern went from {before} to {level} at {} s, the lake still held",
                sample.time
            );
        }
    }

    const PASSAGE_FLOOR: f32 = 6.5;
    let last = |name| probe(&run, name).last().copied().flatten();
    if let Some(level) = last("drain pit") {
        assert!(
            level < PASSAGE_FLOOR + 0.8,
            "the drain pit stands at {level}, over a wade to the passage's floor, {PASSAGE_FLOOR}"
        );
    }
    for (name, wanted, why) in [
        (
            "rise pit",
            10.0..10.8,
            "a swim ashore at the far shelf, 10.0",
        ),
        (
            "well",
            17.6..18.4,
            "the crate up at the floor's level, 18.0",
        ),
        (
            "shaft",
            20.3..21.5,
            "a hop out over its lip, 21.5, and no flood over that",
        ),
        (
            "cistern",
            9.1..9.8,
            "the shell under the solid, and kept in by the rim, 10.0",
        ),
    ] {
        let level = last(name).unwrap_or_else(|| panic!("{name} is dry: {why}"));
        assert!(
            wanted.contains(&level),
            "{name} stands at {level}, not in {wanted:?}: {why}"
        );
    }
}

/// High Water's promise of the shell: with the cistern as full as the lake
/// makes it the solid is out of a swimmer's reach, and well within a leap off
/// the shell even if a good part of the water is lost on the way.
#[test]
fn high_water_solid_takes_the_shell() {
    /// How high over still water the middle of a solid is at most that is
    /// taken with a swimmer's best jump, and with one off the floating shell,
    /// m: tried at every 0.2 m with the player's own jump.
    const SWIMMER: f32 = 2.8;
    const OFF_THE_SHELL: f32 = 4.2;
    /// How far short the swimmer has to fall, and what there has to be to
    /// spare off the shell, m.
    const SHORT: f32 = 0.5;
    const SPARE: f32 = 0.5;

    let level = find("high_water_let_go").unwrap().level().unwrap();
    let solid = level
        .objects()
        .find_map(|(_, object)| match object {
            LevelObject::Solid { pos, .. } => Some(pos.1),
            _ => None,
        })
        .unwrap();
    let run = run("high_water_let_go");
    let cistern = probe(&run, "cistern");
    let fullest = cistern.iter().flatten().fold(f32::MIN, |a, b| a.max(*b));
    let over = solid - fullest;
    assert!(
        over > SWIMMER + SHORT,
        "the solid is {over} m over the fullest water, and a swimmer takes it at {SWIMMER}"
    );
    assert!(
        over < OFF_THE_SHELL - SPARE,
        "the solid is {over} m over the fullest water, and a leap off the shell reaches {OFF_THE_SHELL}"
    );
}

/// High Water's promise on the ride: each curtain of sand crosses the whole
/// flume, and hangs over its bed so that the water passes under it and the
/// shell does not.
#[test]
fn high_water_curtains_hang_across_the_flume() {
    /// How far from the middle of the flume, which is 7 m wide, they are
    /// looked for, m, and in what steps.
    const ACROSS: f32 = 3.25;
    /// How far from the middle its bed is flat, short of the walls' feet, m.
    const FLAT: f32 = 2.0;
    const STEP: f32 = 0.25;
    /// How finely heights are felt for, and how far off they may be, m.
    const FEEL: f32 = 0.05;
    const OFF: f32 = 0.3;

    let (_, terrain) = find("high_water_let_go").unwrap().terrain().unwrap();
    // The middle of each, a way across the flume, and how high it hangs.
    let curtains = [
        (Point3::new(57.0, 24.9, -36.0), (0.970, 0.242), 1.6),
        (Point3::new(46.0, 23.7, -21.0), (0.707, 0.707), 1.9),
        (Point3::new(39.5, 23.2, -14.5), (0.707, 0.707), 1.9),
    ];
    for (nth, (middle, (x, z), hangs)) in (1..).zip(curtains) {
        let steps = (ACROSS / STEP) as i32;
        for aside in (-steps..=steps).map(|step| step as f32 * STEP) {
            let solid = |y| terrain.is_mesh_solid_at(middle.x + aside * x, y, middle.z + aside * z);
            assert!(
                solid(middle.y),
                "curtain {nth} is not there {aside} m from the middle"
            );
            if aside.abs() > FLAT {
                continue;
            }
            let down_from = |top: f32| (0..200).map(move |n| top - n as f32 * FEEL);
            let foot = down_from(middle.y).find(|y| !solid(*y)).unwrap();
            let bed = down_from(foot).find(|y| solid(*y)).unwrap();
            assert!(
                (foot - bed - hangs).abs() < OFF,
                "curtain {nth} hangs {} m over the bed {aside} m from the middle, not {hangs}",
                foot - bed
            );
        }
    }
}
