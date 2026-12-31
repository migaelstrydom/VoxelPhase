//! Falls found, followed and brought down on small fields laid by hand.

use nalgebra::{Point3, Vector2};

use crate::water::falling::{fall_time, off_map};
use crate::water::field::cells::{FieldCells, CELL_AREA};
use crate::water::field::conduits;
use crate::water::field::faces::Axis;
use crate::water::field::solver::FieldSolver;
use crate::water::field::testing::{
    cell, chunk_of, every_face, face_east, face_east_of, open, roofed, stacked, undermine,
};
use crate::water::geometry::{Column, SpanGraph, SpanIndex, CHUNK_COLUMNS, COLUMN_SIZE};
use crate::water::GRAVITY;

use super::arc::footprint;
use super::coming_down::{set_down, BACKED_UP, CARRIED};
use super::falls::GRACE;
use super::leaving::{JET_SPEED_SHARE, MIN_POUR};
use super::{Fall, Falls};

/// One chunk whose floor is `floor(i)` along x, the same on every row,
/// awake, with faces laid.
fn terrace(floor: impl Fn(i32) -> f32) -> (SpanGraph, FieldCells) {
    chunk_of(|i, _| open(floor(i)))
}

/// Set the discharge of the +x face of cell (i, k).
fn pour(cells: &mut FieldCells, i: i32, k: i32, q: f32) {
    let at = face_east(cells, i, k);
    *cells.q_mut(at) = q;
}

/// The flight of the +x face of cell (i, k), by its place in the chunk's.
fn flight_east(cells: &FieldCells, i: i32, k: i32) -> Option<u32> {
    cells.flow[0].flight[face_east(cells, i, k).index as usize]
}

/// Whether no face's water flies.
fn none_flies(cells: &FieldCells) -> bool {
    cells.flow[0].flights.is_empty() && cells.flow[0].flight.iter().all(Option::is_none)
}

/// A cliff 4 m high at x = 2 m: columns 0..4 stand on it.
fn cliff() -> (SpanGraph, FieldCells) {
    terrace(|i| if i < 4 { 4.0 } else { 0.0 })
}

#[test]
fn water_flying_out_over_ground_that_ends_falls_into_the_void() {
    // A ledge at 4 m, a lip half a metre lower one column wide past it,
    // and nothing beyond: the edge of a floating island.
    let (graph, mut cells) = stacked(|i, _| match i {
        0..=3 => vec![open(4.0)],
        4 => vec![open(3.5)],
        _ => Vec::new(),
    });
    // Columns with no ground have no cells, so the cells are not laid
    // out as `cell` finds them.
    let ledge = cells.index(&graph, Column::new(3, 5), 0).unwrap();
    *cells.depth_mut(ledge) = 0.5;
    let over = face_east_of(&cells, ledge);
    *cells.q_mut(over) = 1.0;
    let mut found = Falls::default();
    found.find(&graph, &mut cells, None, 0.0);
    let fall = *found.get(ledge, 0).expect("it falls to +x");
    // 2 m/s clears the lip's column before it has dropped to it.
    assert_eq!(fall.into, None);
    assert!(fall.into_void, "it falls into the void");
    let drop = fall.lip.y - off_map(fall.lip.y as f64, None) as f32;
    assert!(
        (fall.foot.y - (fall.lip.y - drop)).abs() < 1.0e-4,
        "{:?}",
        fall.foot
    );
    assert!(
        (fall.foot.x - (fall.lip.x + 2.0 * fall_time(drop))).abs() < 0.1,
        "{:?}",
        fall.foot
    );
    assert_eq!(fall.landing, fall.foot);
}

#[test]
fn water_over_a_cliff_lands_out_from_its_foot_by_how_fast_it_left() {
    let (graph, mut cells) = cliff();
    *cells.depth_mut(cell(3, 5)) = 0.5;
    pour(&mut cells, 3, 5, 1.0);
    let mut found = Falls::default();
    found.find(&graph, &mut cells, None, 0.0);
    let fall = *found.get(cell(3, 5), 0).expect("it falls to +x");
    // 1 m²/s over 0.5 m is 2 m/s; 4.5 m takes √(2·4.5/g) s.
    let flight = fall_time(4.5);
    assert!((fall.lip - Point3::new(2.0, 4.5, 2.75)).norm() < 1.0e-5);
    assert!(
        (fall.foot.x - (2.0 + 2.0 * flight)).abs() < 1.0e-2,
        "{:?}",
        fall.foot
    );
    assert!(fall.foot.y.abs() < 1.0e-5);
    let landed = Column::containing(fall.foot.x, fall.foot.z);
    assert_eq!(fall.into, Some(cell(landed.i, landed.k)));
    assert!(landed.i > 4, "it clears the cell at the cliff's foot");
    let flight = flight_east(&cells, 3, 5).expect("its face flies");
    assert!(cells.flow[0].flights[flight as usize].from_owner);
    assert_eq!(footprint(&graph, &cells, &fall)[0], fall.into.unwrap());
    assert_eq!(found.len(), 1);
}

#[test]
fn a_fall_its_water_still_pours_over_is_kept_on_through_a_surge_and_ends_after_it() {
    let (graph, mut cells) = cliff();
    *cells.depth_mut(cell(3, 5)) = 0.5;
    pour(&mut cells, 3, 5, 1.0);
    let mut found = Falls::default();
    let dt = 1.0 / 60.0;
    found.find(&graph, &mut cells, None, dt);
    let lip = found.get(cell(3, 5), 0).expect("it falls").lip;
    // The water below the cliff surges up to 0.3 m under its lip: no
    // fall would be found there, but this one is kept on as it was...
    for i in 4..CHUNK_COLUMNS {
        *cells.depth_mut(cell(i, 5)) = 4.2;
    }
    found.find(&graph, &mut cells, None, dt);
    let kept = found.get(cell(3, 5), 0).expect("kept on");
    assert!(kept.spent.is_none() && kept.lip == lip);
    // ...until the water has stood there longer than a surge would.
    for _ in 0..=(GRACE / dt) as usize {
        found.find(&graph, &mut cells, None, dt);
    }
    let ended = found.get(cell(3, 5), 0);
    assert!(ended.is_none_or(|fall| fall.spent.is_some()));
}

#[test]
fn falls_into_a_gap_off_both_its_sides_meet_and_come_down_together() {
    // Ground at 4 m but for a gap 2 m wide, from x = 2 m to 4 m, with
    // water 0.5 m deep pouring into it off both sides.
    let land_from = |left: f32, right: f32| -> (Fall, Fall) {
        let (graph, mut cells) = terrace(|i| if (4..8).contains(&i) { 0.0 } else { 4.0 });
        for i in [3, 8] {
            *cells.depth_mut(cell(i, 5)) = 0.5;
        }
        pour(&mut cells, 3, 5, left);
        pour(&mut cells, 7, 5, -right);
        let mut found = Falls::default();
        found.find(&graph, &mut cells, None, 0.0);
        let left = *found
            .get(cell(3, 5), 0)
            .expect("water falls in off the left");
        let right = *found.get(cell(8, 5), 2).expect("and off the right");
        (left, right)
    };
    // Alone, each would fly 1.9 m: on past where the other comes down.
    // Pouring alike, they meet in the middle...
    let (left, right) = land_from(1.0, 1.0);
    for fall in [left, right] {
        assert!((fall.foot.x - 3.0).abs() < 0.02, "{:?}", fall.foot);
        assert!(fall.foot.y.abs() < 1.0e-5);
    }
    // ...and the one carrying four times the momentum carries the
    // meeting four fifths of the way across.
    let (left, right) = land_from(2.0, 1.0);
    for fall in [left, right] {
        assert!((fall.foot.x - 3.6).abs() < 0.02, "{:?}", fall.foot);
    }
}

#[test]
fn a_fall_into_a_cave_wider_than_where_it_lands_pours_on_unchecked() {
    // A ledge at 4 m over the mouth of a cave 6 m high and 6 m deep
    // that runs the chunk's width: a second's water in the air is more
    // than the cells it lands in hold, but nothing to the cave.
    let (graph, mut cells) = chunk_of(|i, _| match i {
        0..=3 => open(4.0),
        _ => roofed(0.0, 6.0),
    });
    let ledge: Vec<SpanIndex> = (4..=6).map(|k| cell(3, k)).collect();
    let mut solver = FieldSolver::default();
    let mut found = Falls::default();
    let dt = 1.0 / 60.0;
    let mut poured = 0;
    for _ in 0..(3.0 / dt) as usize {
        for &at in &ledge {
            *cells.depth_mut(at) = 1.0;
        }
        let stepped = solver.step(&mut cells, dt);
        found.find(&graph, &mut cells, Some(&stepped.brinks), dt);
        let pouring = |at: &SpanIndex| found.get(*at, 0).is_some_and(|f| f.spent.is_none());
        if poured > 0 || ledge.iter().all(pouring) {
            assert!(
                ledge.iter().all(pouring),
                "a fall stopped after {poured} steps"
            );
            poured += 1;
        }
    }
    assert!(poured > 150, "it poured for {poured} steps");
}

#[test]
fn a_thick_stream_comes_down_over_the_ground_between_its_underside_and_its_top() {
    let (graph, mut cells) = cliff();
    *cells.depth_mut(cell(3, 5)) = 2.0;
    pour(&mut cells, 3, 5, 8.0);
    let mut found = Falls::default();
    found.find(&graph, &mut cells, None, 0.0);
    let fall = *found.get(cell(3, 5), 0).expect("it falls");
    let into = footprint(&graph, &cells, &fall);
    // Its top falls 6 m and its underside 4 m, at 4 m/s: 0.8 m apart.
    assert!(into.len() >= 2, "{into:?}");
    assert_eq!(into[0], fall.into.unwrap());
    let nearest = (into.iter().map(|c| c.flat % CHUNK_COLUMNS as u32))
        .min()
        .unwrap();
    let landed = Column::containing(fall.foot.x, fall.foot.z);
    assert!(
        (nearest as i32) < landed.i,
        "none nearer than its top lands"
    );
    assert!(into.iter().all(|c| c.flat / CHUNK_COLUMNS as u32 == 5));
}

#[test]
fn it_comes_down_on_the_water_standing_below() {
    let (graph, mut cells) = cliff();
    *cells.depth_mut(cell(3, 5)) = 0.5;
    for i in 4..CHUNK_COLUMNS {
        *cells.depth_mut(cell(i, 5)) = 1.5;
    }
    pour(&mut cells, 3, 5, 1.0);
    let mut found = Falls::default();
    found.find(&graph, &mut cells, None, 0.0);
    let fall = found.get(cell(3, 5), 0).expect("it falls");
    assert!((fall.foot.y - 1.5).abs() < 1.0e-5);
    assert!((fall.foot.x - (2.0 + 2.0 * fall_time(3.0))).abs() < 1.0e-2);
}

#[test]
fn a_wall_in_its_way_sends_it_down_to_the_cell_before_the_wall() {
    // A slot 1 m wide at the cliff's foot, then ground as high as the
    // ledge again.
    let (graph, mut cells) = terrace(|i| if (4..6).contains(&i) { 0.0 } else { 4.0 });
    *cells.depth_mut(cell(3, 5)) = 0.5;
    pour(&mut cells, 3, 5, 1.0);
    let mut found = Falls::default();
    found.find(&graph, &mut cells, None, 0.0);
    let fall = found.get(cell(3, 5), 0).expect("it falls");
    assert_eq!(fall.into, Some(cell(5, 5)));
    // It strikes the wall 1 m out, 0.5 s on, and its arc runs on behind
    // the wall down to the slot's floor.
    assert!((fall.landing.x - 3.0).abs() < 1.0e-2, "{:?}", fall.landing);
    assert!((fall.landing.y - (4.5 - 0.5 * GRAVITY * 0.25)).abs() < 1.0e-2);
    assert!((fall.foot.x - (2.0 + 2.0 * fall_time(4.5))).abs() < 1.0e-2);
    assert!(fall.foot.y.abs() < 1.0e-5);
}

#[test]
fn water_that_slopes_or_barely_pours_does_not_fall() {
    let (graph, mut cells) = terrace(|i| if i < 4 { 0.15 } else { 0.0 });
    *cells.depth_mut(cell(3, 5)) = 0.5;
    pour(&mut cells, 3, 5, 1.0);
    let mut found = Falls::default();
    found.find(&graph, &mut cells, None, 0.0);
    assert!(found.is_empty(), "deep water over a low step slopes");

    let (graph, mut cells) = cliff();
    *cells.depth_mut(cell(3, 5)) = 0.5;
    pour(&mut cells, 3, 5, 0.5 * MIN_POUR);
    found.find(&graph, &mut cells, None, 0.0);
    assert!(found.is_empty(), "a seep is no fall");
}

#[test]
fn falls_side_by_side_run_on_into_each_other_and_the_last_ends() {
    let (graph, mut cells) = cliff();
    for k in 5..8 {
        *cells.depth_mut(cell(3, k)) = 0.5;
        pour(&mut cells, 3, k, 1.0);
    }
    let mut found = Falls::default();
    found.find(&graph, &mut cells, None, 0.0);
    let middle = *found.get(cell(3, 6), 0).unwrap();
    // The +x edge's ends lie towards −z, then +z.
    let (before, meets) = found.beside(&graph, &cells, &middle, 0).unwrap();
    assert_eq!((before.from, meets), (cell(3, 5), 1));
    let (after, meets) = found.beside(&graph, &cells, &middle, 1).unwrap();
    assert_eq!((after.from, meets), (cell(3, 7), 0));
    let last = *found.get(cell(3, 7), 0).unwrap();
    assert!(found.beside(&graph, &cells, &last, 1).is_none());
}

#[test]
fn a_fall_runs_on_round_an_outer_corner_into_its_own_cell_s_other_edge() {
    // A pillar one column wide standing 4 m over the floor.
    let (graph, mut cells) = chunk_of(|i, k| open(if (i, k) == (3, 5) { 4.0 } else { 0.0 }));
    *cells.depth_mut(cell(3, 5)) = 0.5;
    for at in every_face(&cells) {
        if cells.owner(at) == cell(3, 5) {
            *cells.q_mut(at) = 1.0;
        }
    }
    let mut found = Falls::default();
    found.find(&graph, &mut cells, None, 0.0);
    let east = *found.get(cell(3, 5), 0).expect("over its +x edge");
    let north = *found.get(cell(3, 5), 1).expect("over its +z edge");
    // The +x edge's end towards +z meets the +z edge's end towards +x.
    let (round, meets) = found.beside(&graph, &cells, &east, 1).unwrap();
    assert_eq!((round.direction, meets), (north.direction, 1));
    let (back, meets) = found.beside(&graph, &cells, &north, 1).unwrap();
    assert_eq!((back.direction, meets), (east.direction, 1));
}

/// A dam 1 m thick at x = 1.5 m, holed from 1 m to 2.5 m up, holding
/// water 5 m deep behind it over a dry floor in front: the hole runs
/// full, carrying `q` m²/s.
fn holed_dam(q: f32) -> (SpanGraph, FieldCells) {
    let (graph, mut cells) = chunk_of(|i, _| match i {
        3 | 4 => roofed(1.0, 2.5),
        _ => open(0.0),
    });
    for i in 0..3 {
        *cells.depth_mut(cell(i, 5)) = 5.0;
    }
    for i in 3..5 {
        *cells.depth_mut(cell(i, 5)) = 1.5;
        pour(&mut cells, i - 1, 5, q);
    }
    pour(&mut cells, 4, 5, q);
    (graph, cells)
}

#[test]
fn water_driven_through_a_hole_bursts_out_as_a_jet_at_the_speed_of_its_head() {
    let (graph, mut cells) = holed_dam(4.0);
    let mut found = Falls::default();
    found.find(&graph, &mut cells, None, 0.0);
    let jet = *found.get(cell(4, 5), 0).expect("it bursts out of the hole");
    assert!(jet.driven);
    // 3.25 m of head over the middle of the opening.
    let speed = JET_SPEED_SHARE * (2.0 * GRAVITY * 3.25).sqrt();
    assert!((jet.velocity - Vector2::new(speed, 0.0)).norm() < 1.0e-3);
    assert!(
        (jet.depth - 4.0 / speed).abs() < 1.0e-4,
        "as thick as carries it"
    );
    assert!((jet.lip.y - (1.75 + 0.5 * jet.depth)).abs() < 1.0e-4);
    assert!(jet.foot.x > 2.5 + 3.0, "thrown well clear: {:?}", jet.foot);
    assert_eq!(found.len(), 1, "nothing falls inside the hole");
}

#[test]
fn a_hole_half_drowned_by_its_own_water_still_throws_the_top_of_its_jet() {
    let (graph, mut cells) = holed_dam(4.0);
    // The jet's middle is at 1.75 m and its top a quarter metre higher.
    for i in 5..CHUNK_COLUMNS {
        *cells.depth_mut(cell(i, 5)) = 1.7;
    }
    let mut found = Falls::default();
    found.find(&graph, &mut cells, None, 0.0);
    let jet = *found.get(cell(4, 5), 0).expect("its top clears the water");
    assert!(jet.driven && !jet.drowned && jet.lip.y > 1.95);
    assert!((jet.roof() - 2.5).abs() < 1.0e-3, "it fills its hole");
    assert_eq!(cells.flow[0].flights.len(), 1);
}

#[test]
fn a_jet_drowned_under_its_hole_s_roof_is_kept_to_be_seen_and_none_of_it_flies() {
    let (graph, mut cells) = holed_dam(4.0);
    let mut found = Falls::default();
    // Water over the jet's top, at 2 m, but well under the hole's roof,
    // at 2.5 m.
    for i in 5..CHUNK_COLUMNS {
        *cells.depth_mut(cell(i, 5)) = 2.1;
    }
    found.find(&graph, &mut cells, None, 0.0);
    let jet = *found.get(cell(4, 5), 0).expect("the hole's top is clear");
    assert!(jet.driven && jet.drowned && jet.spent.is_none());
    assert!(none_flies(&cells), "its water runs on over its face");
    // Water up to the hole's roof: nothing of it is left to see, once
    // it has stood there longer than a surge would.
    for i in 5..CHUNK_COLUMNS {
        *cells.depth_mut(cell(i, 5)) = 2.5;
    }
    found.find(&graph, &mut cells, None, 2.0 * GRACE);
    assert!(found.iter().all(|fall| fall.spent.is_some()));
}

#[test]
fn a_jet_found_before_holds_to_how_it_was_until_the_water_outside_passes_its_line_by_a_margin() {
    // Each case: the water outside the hole as the jet is first found,
    // then as it is found again; and whether a jet found afresh in the
    // second is seen, and drowned.
    let found_at = |first: Option<f64>, then: f64| -> Option<Fall> {
        let (graph, mut cells) = holed_dam(4.0);
        let mut found = Falls::default();
        for outside in first.into_iter().chain([then]) {
            for i in 5..CHUNK_COLUMNS {
                *cells.depth_mut(cell(i, 5)) = outside;
            }
            found.find(&graph, &mut cells, None, 0.0);
        }
        found
            .get(cell(4, 5), 0)
            .filter(|jet| jet.spent.is_none())
            .copied()
    };
    // The jet's top stands at 2.01 m and its hole's roof at 2.5 m. With
    // the water outside 0.2 m under its top, a new jet is drowned...
    let fresh = found_at(None, 1.8).expect("seen");
    assert!(fresh.drowned);
    // ...but one that was flying flies on.
    let flew = found_at(Some(1.7), 1.8).expect("seen");
    assert!(!flew.drowned);
    // With the water 0.1 m under the hole's roof, a new jet is not seen
    // at all, but one that was drowned under it still is.
    assert!(found_at(None, 2.4).is_none());
    let kept = found_at(Some(2.1), 2.4).expect("still seen");
    assert!(kept.drowned);
}

#[test]
fn a_jet_that_meets_water_before_it_has_dropped_does_not_fly() {
    let (graph, mut cells) = holed_dam(4.0);
    // The cell at the hole's mouth is dry, but water stands as high as
    // the jet's top from the next one on: under the hole's roof.
    for i in 6..CHUNK_COLUMNS {
        *cells.depth_mut(cell(i, 5)) = 2.0;
    }
    let mut found = Falls::default();
    found.find(&graph, &mut cells, None, 0.0);
    let jet = found
        .get(cell(4, 5), 0)
        .expect("it is seen running into it");
    assert!(jet.drowned && none_flies(&cells));
    // Up to the hole's roof, and once it has stood there longer than a
    // surge would, it is no fall at all.
    for i in 6..CHUNK_COLUMNS {
        *cells.depth_mut(cell(i, 5)) = 2.5;
    }
    found.find(&graph, &mut cells, None, 2.0 * GRACE);
    assert!(found.iter().all(|fall| fall.spent.is_some()));
}

#[test]
fn jets_side_by_side_even_out_how_high_their_tops_stand() {
    let (graph, mut cells) = chunk_of(|i, _| match i {
        3 | 4 => roofed(1.0, 2.5),
        _ => open(0.0),
    });
    for (k, q) in [(5, 4.0), (6, 8.0)] {
        for i in 0..3 {
            *cells.depth_mut(cell(i, k)) = 5.0;
        }
        for i in 3..5 {
            *cells.depth_mut(cell(i, k)) = 1.5;
            pour(&mut cells, i - 1, k, q);
        }
        pour(&mut cells, 4, k, q);
    }
    let mut found = Falls::default();
    found.find(&graph, &mut cells, None, 0.0);
    let (thin, thick) = (
        *found.get(cell(4, 5), 0).expect("a jet"),
        *found.get(cell(4, 6), 0).expect("a jet"),
    );
    assert!(thin.driven && thick.driven);
    // Each as thick as carries its own flow, their tops would stand a
    // quarter metre apart.
    let speed = JET_SPEED_SHARE * (2.0 * GRAVITY * 3.25).sqrt();
    let apart = 0.5 * (8.0 - 4.0) / speed;
    assert!(thick.lip.y > thin.lip.y);
    assert!(thick.lip.y - thin.lip.y < 0.3 * apart);
    assert!(thick.depth - thin.depth < 0.3 * 2.0 * apart);
}

#[test]
fn a_jet_kept_on_for_a_moment_stays_as_it_was() {
    // Two holes side by side, the ground running on from the floor of each,
    // the one a metre lower, and a pond driving both.
    let floor = |k: i32| if k == 5 { 1.0 } else { 0.0 };
    let (graph, mut cells) = chunk_of(|i, k| match i {
        3 | 4 => roofed(floor(k), floor(k) + 1.5),
        _ => open(floor(k)),
    });
    let stand = |cells: &mut FieldCells, k: i32, pond: f64| {
        for i in 0..5 {
            let most = if i < 3 { pond } else { pond.min(1.5) };
            *cells.depth_mut(cell(i, k)) = most;
            pour(cells, i, k, 4.0);
        }
    };
    stand(&mut cells, 5, 4.0);
    stand(&mut cells, 6, 5.0);
    let mut found = Falls::default();
    found.find(&graph, &mut cells, None, 0.0);
    let jet = *found.get(cell(4, 5), 0).expect("a jet");
    assert!(jet.driven && jet.lip.y > 1.0, "{}", jet.lip.y);
    // The upper pond sinks under its hole's roof, and drives none any more.
    stand(&mut cells, 5, 1.0);
    for _ in 0..8 {
        found.find(&graph, &mut cells, None, 1.0 / 60.0);
        let kept = found.get(cell(4, 5), 0).expect("kept on");
        assert!(kept.driven && kept.lapsed > 0.0);
        assert_eq!(kept.lip.y, jet.lip.y);
    }
}

#[test]
fn a_jet_into_a_cave_sends_over_no_more_than_has_room_to_land() {
    // Water 4 m deep behind a dam holed 1 m to 1.5 m up, and beyond the
    // dam a cave under the same ground, its roof no higher than the
    // hole's: two columns long, so the jet has more in the air than
    // the cave has room for before the first of it is down. What lands
    // in the cave does not spread back into the hole it came through:
    // that fills from the lake as soon as the jet stops.
    let (graph, mut cells) = stacked(|i, k| match i {
        1..=6 if k == 5 => vec![open(0.0)],
        7..=8 if k == 5 => vec![roofed(1.0, 1.5), open(6.0)],
        9..=10 if k == 5 => vec![roofed(0.0, 1.5), open(6.0)],
        _ => vec![open(50.0)],
    });
    let row = |columns: std::ops::RangeInclusive<i32>| -> Vec<SpanIndex> {
        columns
            .map(|i| cells.index(&graph, Column::new(i, 5), 0).unwrap())
            .collect()
    };
    let (pond, hole, cave) = (row(1..=6), row(7..=8), row(9..=10));
    for &at in &pond {
        *cells.depth_mut(at) = 4.0;
    }
    let mut solver = FieldSolver::default();
    let mut found = Falls::default();
    let dt = 1.0 / 60.0;
    let mut jetted = 0.0;
    for _ in 0..(10.0 / dt) as usize {
        let stepped = solver.step(&mut cells, dt);
        conduits::find(&mut cells, &stepped.pressed);
        let lost = found.find(&graph, &mut cells, Some(&stepped.brinks), dt);
        assert_eq!(lost, 0.0);
        let room: f64 = (cave.iter())
            .map(|&at| cells.room(at).max(0.0) * CELL_AREA)
            .sum();
        // What a jet that has stopped still has in the air was sent
        // while there was room for it; the lake, driving its water on
        // through the hole, may fill the cave under it before it lands.
        let pouring = found.iter().filter(|fall| fall.spent.is_none());
        let aloft: f64 = pouring.map(|fall| fall.aloft).sum::<f64>()
            + cells.flow[0].flights.iter().map(|f| f.aloft).sum::<f64>();
        if found.iter().any(|fall| fall.driven) {
            jetted += aloft;
        }
        assert!(aloft <= room + 0.05, "{aloft} m³ aloft, room for {room}");
        let roofed = hole.iter().chain(&cave);
        let over = roofed.map(|&at| -cells.room(at)).fold(0.0, f64::max);
        assert!(over < 0.01, "{over} m over a roof");
    }
    assert!(jetted > 0.0, "a jet flew into the cave");
    assert!(cave.iter().all(|&at| cells.full(at)), "and filled it");
    assert!(found.aloft() < 1.0e-9, "and all it threw came down");
}

#[test]
fn deep_water_over_a_slot_in_its_side_jets_through_it_and_fills_the_pocket_beyond() {
    // A lake 10 m deep over a floor at 4 m. Beside its first five
    // columns the floor is a slab from 4.2 m to 4.5 m, with a pocket
    // under it down to 2 m: the lake reaches the pocket through a slot
    // 0.2 m high at its foot.
    let (graph, mut cells) = stacked(|i, k| match i {
        1..=5 if k == 5 => vec![open(4.0)],
        6..=8 if k == 5 => vec![roofed(2.0, 4.2), open(4.5)],
        _ => vec![open(50.0)],
    });
    let at = |i: i32, ordinal: u8| cells.index(&graph, Column::new(i, 5), ordinal).unwrap();
    let lake: Vec<SpanIndex> = (1..=5)
        .map(|i| at(i, 0))
        .chain((6..=8).map(|i| at(i, 1)))
        .collect();
    let pocket: Vec<SpanIndex> = (6..=8).map(|i| at(i, 0)).collect();
    for &cell in &lake {
        *cells.depth_mut(cell) = 14.0 - cells.bed(cell) as f64;
    }
    let mut solver = FieldSolver::default();
    let mut found = Falls::default();
    let dt = 1.0 / 60.0;
    let mut jetted = false;
    for _ in 0..(20.0 / dt) as usize {
        let stepped = solver.step(&mut cells, dt);
        conduits::find(&mut cells, &stepped.pressed);
        let lost = found.find(&graph, &mut cells, Some(&stepped.brinks), dt);
        assert_eq!(lost, 0.0);
        for fall in found.iter().filter(|fall| fall.spent.is_none()) {
            assert!(fall.driven, "nothing goes over the top of the lake");
            assert!(fall.lip.y < 4.2 && fall.lip.y > 4.0, "{:?}", fall.lip);
            assert!(pocket.contains(&fall.into.expect("it lands")));
            jetted = true;
        }
    }
    assert!(jetted, "a jet came through the slot");
    assert!(pocket.iter().all(|&cell| cells.full(cell)), "and filled it");
    assert_eq!(found.len(), 0, "then nothing falls");
}

#[test]
fn the_last_of_a_fall_backs_up_out_of_a_full_cave() {
    // A cave two columns long, full, that opens onto a pool.
    let (graph, mut cells) = chunk_of(|i, k| match i {
        4..=5 if k == 5 => roofed(0.0, 1.0),
        6..=9 if k == 5 => open(0.0),
        _ => open(50.0),
    });
    for i in 4..=5 {
        *cells.depth_mut(cell(i, 5)) = 1.0;
    }
    let lost = set_down(&graph, &mut cells, &[cell(4, 5)], 0.5);
    assert_eq!(lost, 0.0);
    assert!(cells.room(cell(4, 5)).abs() < 1.0e-9 && cells.room(cell(5, 5)).abs() < 1.0e-9);
    // It spreads out of the cave as a sheet over the nearest cells
    // with room, not a column in the first of them.
    let held = cells.volume();
    assert!((held - 1.0).abs() < 1.0e-9, "all of it is down: {held}");
    let outside = (0..CHUNK_COLUMNS).flat_map(|i| (0..CHUNK_COLUMNS).map(move |k| (i, k)));
    for (i, k) in outside.filter(|&(i, k)| k != 5 || !(4..=5).contains(&i)) {
        assert!(cells.depth(cell(i, k)) <= BACKED_UP + 1.0e-9, "({i}, {k})");
    }
    assert!((cells.depth(cell(6, 5)) - BACKED_UP).abs() < 1.0e-9);
    assert!((cells.depth(cell(7, 5)) - BACKED_UP).abs() < 1.0e-9);

    // With nowhere in reach to back up into, it stands over the roof.
    let (graph, mut cells) = chunk_of(|i, k| match i {
        4..=5 if k == 5 => roofed(0.0, 1.0),
        _ => open(50.0),
    });
    for i in 4..=5 {
        *cells.depth_mut(cell(i, 5)) = 1.0;
    }
    set_down(&graph, &mut cells, &[cell(4, 5)], 0.5);
    assert!((cells.depth(cell(4, 5)) - 3.0).abs() < 1.0e-9);
}

#[test]
fn a_spent_fall_backs_up_out_of_a_full_cave_as_it_comes_due() {
    // A ledge at 4 m over a cave three columns long that opens onto a pool.
    let (graph, mut cells) = chunk_of(|i, k| match i {
        3 if k == 5 => open(4.0),
        4..=6 if k == 5 => roofed(0.0, 6.0),
        7.. if k == 5 => open(0.0),
        _ => open(50.0),
    });
    *cells.depth_mut(cell(3, 5)) = 0.5;
    pour(&mut cells, 3, 5, 0.5);
    let mut found = Falls::default();
    let dt = 1.0 / 60.0;
    for _ in 0..(2.0 / dt) as usize {
        found.find(&graph, &mut cells, None, dt);
    }
    // The cave fills, and the fall stops, with this much in the air.
    const ALOFT: f64 = 1.5;
    pour(&mut cells, 3, 5, 0.0);
    for i in 4..=6 {
        *cells.depth_mut(cell(i, 5)) = 6.0;
    }
    let fall = &mut found.chunks[0][0];
    fall.aloft = ALOFT;
    let coming_down = fall.coming_down() as f64;
    assert!(coming_down > 0.5);

    let even = ALOFT * dt as f64 / coming_down;
    let before = cells.volume();
    let mut held = before;
    for _ in 0..(2.0 * coming_down / dt as f64) as usize {
        found.find(&graph, &mut cells, None, dt);
        let came = cells.volume() - held;
        assert!(came < 1.5 * even, "{came} m³ in a step, evenly {even}");
        held += came;
    }
    assert!(found.is_empty() && found.aloft() == 0.0);
    assert!((held - before - ALOFT).abs() < 1.0e-9, "all of it is down");
    assert!((4..=6).all(|i| cells.room(cell(i, 5)).abs() < 1.0e-9));
}

#[test]
fn an_arc_that_meets_water_pressed_under_a_roof_comes_down_before_it() {
    // Shallow open water below a ledge 1 m high, and from 2 m out a
    // cavity under a roof at 1 m, filled to it.
    let (graph, mut cells) = chunk_of(|i, _| match i {
        0..=3 => open(1.0),
        4..=7 => open(0.0),
        _ => roofed(0.0, 1.0),
    });
    for i in 4..CHUNK_COLUMNS {
        *cells.depth_mut(cell(i, 5)) = if i < 8 { 0.3 } else { 1.0 };
    }
    *cells.depth_mut(cell(3, 5)) = 0.5;
    // 5 m/s off the ledge: 2 m out its top has dropped 0.8 m, to
    // between the open water and the roof.
    pour(&mut cells, 3, 5, 2.5);
    let mut found = Falls::default();
    found.find(&graph, &mut cells, None, 0.0);
    let fall = *found.get(cell(3, 5), 0).expect("it falls");
    assert_eq!(fall.into, Some(cell(7, 5)), "the last cell under open sky");
    assert!((fall.landing.x - 4.0).abs() < 1.0e-2 && fall.landing != fall.foot);
}

#[test]
fn a_hole_with_no_water_over_its_roof_pours_as_a_lip_does() {
    let (graph, mut cells) = holed_dam(1.0);
    for i in 0..3 {
        *cells.depth_mut(cell(i, 5)) = 2.2;
    }
    *cells.depth_mut(cell(4, 5)) = 0.6;
    let mut found = Falls::default();
    found.find(&graph, &mut cells, None, 0.0);
    let fall = *found.get(cell(4, 5), 0).expect("it pours out");
    assert!(!fall.driven);
    assert!(
        (fall.lip.y - 1.6).abs() < 1.0e-5,
        "off the top of its water"
    );
}

/// Send 1 m²/s over the cliff's +x face of cell (3, 5) for `seconds`,
/// in frames, finding the falls again after each, and holding the water
/// below the cliff `pool` deep. Returns the volume that came down.
fn pour_for(
    graph: &SpanGraph,
    cells: &mut FieldCells,
    found: &mut Falls,
    seconds: f32,
    pool: f64,
) -> f64 {
    let dt = 1.0 / 60.0;
    let mut landed = 0.0;
    for _ in 0..(seconds / dt).round() as usize {
        if let Some(flight) = flight_east(cells, 3, 5) {
            let flight = &mut cells.flow[0].flights[flight as usize];
            flight.aloft += 1.0 * COLUMN_SIZE as f64 * dt as f64;
        }
        landed += settle(graph, cells, found, dt, pool);
    }
    landed
}

/// Find the falls again `dt` seconds on, and take what came down out of
/// the water below the cliff, which is held `pool` deep. Returns it.
fn settle(graph: &SpanGraph, cells: &mut FieldCells, found: &mut Falls, dt: f32, pool: f64) -> f64 {
    let lost = found.find(graph, cells, None, dt);
    assert_eq!(lost, 0.0, "none leaves the world");
    let mut landed = 0.0;
    for i in 4..CHUNK_COLUMNS {
        for k in 0..CHUNK_COLUMNS {
            let depth = cells.depth_mut(cell(i, k));
            landed += (*depth - pool) * CELL_AREA;
            *depth = pool;
        }
    }
    landed
}

/// Water 0.5 m deep going over the cliff at 2 m/s into water `pool`
/// deep, as its fall is first found.
fn poured(pool: f64) -> (SpanGraph, FieldCells, Falls) {
    let (graph, mut cells) = cliff();
    *cells.depth_mut(cell(3, 5)) = 0.5;
    for i in 4..CHUNK_COLUMNS {
        for k in 0..CHUNK_COLUMNS {
            *cells.depth_mut(cell(i, k)) = pool;
        }
    }
    pour(&mut cells, 3, 5, 1.0);
    let mut found = Falls::default();
    found.find(&graph, &mut cells, None, 0.0);
    (graph, cells, found)
}

#[test]
fn its_water_comes_down_only_once_it_has_had_time_to_fall() {
    let (graph, mut cells, mut found) = poured(0.0);
    // 4.5 m takes 0.96 s.
    let landed = pour_for(&graph, &mut cells, &mut found, 0.8, 0.0);
    let fall = *found.get(cell(3, 5), 0).unwrap();
    assert!(!fall.lands() && (fall.age - 0.8).abs() < 0.02);
    assert_eq!(fall.flying(), (0.0, fall.age));
    assert_eq!(landed, 0.0, "none of it is down yet");
    assert!(
        (found.aloft() - 0.8 * 0.5).abs() < 0.02,
        "{}",
        found.aloft()
    );
    assert!(cells.pushes.is_empty());

    let landed = pour_for(&graph, &mut cells, &mut found, 4.0, 0.0);
    let fall = *found.get(cell(3, 5), 0).unwrap();
    assert!(fall.lands());
    // As much comes down as goes over: what it holds in the air is what
    // goes over in the time it takes to fall.
    let steady = 0.5 * fall.flight_time() as f64;
    assert!(
        (found.aloft() - steady).abs() < 0.05 * steady,
        "{}",
        found.aloft()
    );
    assert!((landed + found.aloft() - 4.8 * 0.5).abs() < 1.0e-6);
}

#[test]
fn a_fall_whose_landing_comes_suddenly_nearer_brings_its_water_down_no_faster() {
    let (graph, mut cells, mut found) = poured(0.0);
    pour_for(&graph, &mut cells, &mut found, 3.0, 0.0);
    let aloft = found.aloft();
    // The water below rises to 1.5 m under the lip: little over half
    // the flight. What was in the air is still a second from landing.
    for i in 4..CHUNK_COLUMNS {
        for k in 0..CHUNK_COLUMNS {
            *cells.depth_mut(cell(i, k)) = 3.0;
        }
    }
    let dt = 1.0 / 60.0;
    let landed = settle(&graph, &mut cells, &mut found, dt, 3.0);
    let fall = *found.get(cell(3, 5), 0).unwrap();
    assert!(fall.flight_time() < 0.6 && fall.settling > 0.9, "{fall:?}");
    let over = 0.5 * dt as f64;
    assert!(landed < 1.3 * over, "{landed} of {aloft} in a step");
    // Once the last of that is down, it holds what its shorter fall
    // does.
    pour_for(&graph, &mut cells, &mut found, 2.0, 3.0);
    let steady = 0.5 * found.get(cell(3, 5), 0).unwrap().flight_time() as f64;
    let left = found.aloft();
    assert!(
        (left - steady).abs() < 0.1 * steady,
        "{left} against {steady}"
    );
}

#[test]
fn a_fall_that_stops_is_kept_until_the_last_of_its_water_is_down() {
    let (graph, mut cells, mut found) = poured(0.0);
    let mut landed = pour_for(&graph, &mut cells, &mut found, 3.0, 0.0);
    pour(&mut cells, 3, 5, 0.0);
    landed += settle(&graph, &mut cells, &mut found, 0.25, 0.0);
    let spent = *found
        .get(cell(3, 5), 0)
        .expect("its water is still falling");
    assert_eq!(spent.spent, Some(0.25));
    assert_eq!(spent.flying().0, 0.25);
    assert!(spent.aloft > 0.0);
    assert!(none_flies(&cells), "nothing more goes over");
    landed += settle(&graph, &mut cells, &mut found, 1.0, 0.0);
    assert!(found.is_empty(), "the last of it is down");
    assert!((landed - 3.0 * 0.5).abs() < 1.0e-6, "{landed}");
}

#[test]
fn a_fall_found_again_while_spent_is_the_same_fall() {
    let (graph, mut cells, mut found) = poured(0.0);
    pour_for(&graph, &mut cells, &mut found, 3.0, 0.0);
    pour(&mut cells, 3, 5, 0.0);
    settle(&graph, &mut cells, &mut found, 0.1, 0.0);
    let aloft = found.aloft();
    pour(&mut cells, 3, 5, 1.0);
    settle(&graph, &mut cells, &mut found, 0.0, 0.0);
    let fall = found.get(cell(3, 5), 0).unwrap();
    assert!(fall.spent.is_none() && fall.age > 3.0);
    assert_eq!(found.aloft(), aloft);
}

#[test]
fn a_fall_is_the_same_fall_once_an_edit_has_laid_its_chunk_out_again() {
    let (mut graph, mut cells, mut found) = poured(0.0);
    pour_for(&graph, &mut cells, &mut found, 3.0, 0.0);
    // Held to by its margin: the water below stands too near its lip
    // for a new fall to be found there.
    for i in 4..CHUNK_COLUMNS {
        for k in 0..CHUNK_COLUMNS {
            *cells.depth_mut(cell(i, k)) = 4.3;
        }
    }
    found.find(&graph, &mut cells, None, 1.0 / 60.0);
    let before = *found.get(cell(3, 5), 0).expect("it pours on");
    assert!(before.aloft > 0.0);

    let carried = undermine(&mut graph, &mut cells);
    let lost = found.rename(&graph, &mut cells, &carried.renames);
    found.find(&graph, &mut cells, None, 0.0);
    let from = carried.renames.now(cell(3, 5)).unwrap();
    assert_ne!(from, cell(3, 5), "its cell has another name");
    let after = *found.get(from, 0).expect("it still pours");
    assert!(after.spent.is_none());
    assert_eq!((lost, after.age), (0.0, before.age));
    assert_eq!(after.aloft, before.aloft, "none of its water is down");
    assert_eq!(found.len(), 1);
}

#[test]
fn landing_water_pushes_the_water_it_lands_in_the_way_it_flies() {
    let (graph, mut cells, mut found) = poured(1.5);
    pour_for(&graph, &mut cells, &mut found, 2.0, 1.5);
    let fall = *found.get(cell(3, 5), 0).unwrap();
    let into = footprint(&graph, &cells, &fall);
    assert_eq!(cells.pushes.len(), into.len());
    for push in &cells.pushes {
        assert_eq!(cells.face(push.face).axis, Axis::X);
        let from = cells.owner(push.face);
        assert!(into.contains(&from), "the far face of a cell it lands in");
    }
    // 1 m²/s at 2 m/s over cells half a metre long, half of it kept.
    let whole: f32 = cells.pushes.iter().map(|push| push.rate).sum();
    assert!((whole - CARRIED * 1.0 * 2.0 / COLUMN_SIZE).abs() < 1.0e-4);
}

#[test]
fn a_chunk_falling_asleep_gives_up_its_flights() {
    let (graph, mut cells) = cliff();
    *cells.depth_mut(cell(3, 5)) = 0.5;
    pour(&mut cells, 3, 5, 1.0);
    let mut found = Falls::default();
    found.find(&graph, &mut cells, None, 0.0);
    cells.activity[0].awake = false;
    found.find(&graph, &mut cells, None, 0.0);
    assert!(found.iter().all(|fall| fall.spent.is_some()));
    assert!(none_flies(&cells));
}
