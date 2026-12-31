//! The open sea: the water joined to the sea beyond the map's edge by deep
//! water all the way, which stands at its level whatever runs into it.
//!
//! What a level's springs pour out crosses the sea to the map's edge, slower
//! than can be seen, and by the rule for ponds (`activity`) would keep all of
//! it awake. So the open sea sleeps where it runs slowly at its own level, and
//! asleep it is the sea beyond the edge brought nearer: it holds that level,
//! and what the chunks awake beside it carry into it or out of it is let out
//! to the sea, or in from it.

use crate::water::geometry::SpanIndex;

use super::activity::CALM_DISCHARGE;
use super::cells::{FieldCells, CELL_AREA};
use super::faces::{FaceRef, SeaBoundary};

/// How far under sea level both floors at a face lie for the open sea to
/// reach across it from one chunk into the next, m.
const REACHES_OVER: f64 = 0.5;

/// How deep a cell of the open sea stands at sea level for it to hold that
/// level, m. Shallower, on a beach, water runs as it does on land.
const DEEP: f64 = 0.3;

/// How slowly the open sea runs to be let sleep, m/s, and how near its level
/// it stands, m.
const CALM_SPEED: f64 = 0.02;
const CALM_RISE: f64 = 2.0e-3;

/// How fast water runs into the open sea asleep, or out of it, to wake it,
/// m/s, and how far from sea level it stands beside it, m.
const WAKE_SPEED: f64 = 0.04;
const WAKE_RISE: f64 = 5.0e-3;

/// Note in each chunk's ground whether it is open sea (`ChunkGround::sea`):
/// those the `sea` beyond the map's edge comes into, and on from one to the
/// next.
pub(super) fn chart(cells: &mut FieldCells, sea: Option<SeaBoundary>) {
    let Some(level) = sea.map(|sea| sea.level as f64) else {
        return;
    };
    let under = |at: SpanIndex| cells.bed(at) as f64 <= level - REACHES_OVER;
    let joins = |at: FaceRef| {
        let face = cells.face(at);
        face.roof as f64 > level && under(cells.owner(at)) && under(face.b)
    };
    let mut open: Vec<bool> = (cells.ground.iter())
        .map(|ground| ground.boundary.iter().any(|face| face.outside.is_some()))
        .collect();
    let mut joined: Vec<(usize, usize)> = Vec::new();
    for (slot, ground) in cells.ground.iter().enumerate() {
        let inbound = ground.inbound.iter().map(|inbound| inbound.face);
        joined.extend(
            inbound
                .filter(|&at| joins(at))
                .map(|at| (at.slot as usize, slot)),
        );
    }
    joined.dedup();
    let mut grew = true;
    while grew {
        grew = false;
        for &(a, b) in &joined {
            if open[a] != open[b] {
                (open[a], open[b], grew) = (true, true, true);
            }
        }
    }
    for (ground, open) in cells.ground.iter_mut().zip(open) {
        ground.sea = open.then_some(level);
    }
}

/// How deep a cell stands at sea level, m, if it is deep water of the open
/// sea.
fn depth_at_sea(cells: &FieldCells, at: SpanIndex) -> Option<f64> {
    let level = cells.ground[at.slot as usize].sea?;
    let depth = level - cells.bed(at) as f64;
    (depth >= DEEP && cells.ceiling(at) as f64 > level).then_some(depth)
}

/// Every cell of chunk `slot` that is deep water of the open sea, and how
/// deep it stands at sea level.
fn deep_cells(cells: &FieldCells, slot: usize) -> impl Iterator<Item = (SpanIndex, f64)> + '_ {
    let every = (0..cells.ground[slot].len()).map(move |flat| SpanIndex {
        slot: slot as u32,
        flat: flat as u32,
    });
    every.filter_map(|at| Some((at, depth_at_sea(cells, at)?)))
}

/// Whether chunk `slot` is open sea as good as still: standing at its level,
/// near enough, and running slowly, and any other water in it calm.
pub(super) fn is_calm(cells: &FieldCells, slot: usize) -> bool {
    let ground = &cells.ground[slot];
    let level =
        || (deep_cells(cells, slot)).all(|(at, deep)| (cells.depth(at) - deep).abs() < CALM_RISE);
    let slow = |q: f32, deep: Option<f64>| match deep {
        Some(deep) => (q.abs() as f64) < CALM_SPEED * deep,
        None => q.abs() < CALM_DISCHARGE,
    };
    let across = |at: FaceRef| {
        let sides = [cells.owner(at), cells.face(at).b].map(|side| depth_at_sea(cells, side));
        slow(cells.q(at), sides[0].zip(sides[1]).map(|(a, b)| a.min(b)))
    };
    let mut edge = ground.boundary.iter().zip(&cells.flow[slot].out);
    ground.sea.is_some()
        && level()
        && cells.faces_round(slot).all(across)
        && edge.all(|(face, &out)| {
            let cell = SpanIndex {
                slot: slot as u32,
                flat: face.cell,
            };
            slow(out, depth_at_sea(cells, cell))
        })
}

/// Lay the open sea in chunk `slot` at its level. Returns the volume that
/// takes out of it, m³.
pub(super) fn lay(cells: &mut FieldCells, slot: usize) -> f64 {
    let deep: Vec<(SpanIndex, f64)> = deep_cells(cells, slot).collect();
    set_depths(cells, deep)
}

/// Whether the water awake beside chunk `slot`, whose open sea holds its level
/// asleep, does more than it can be left to swallow.
pub(super) fn is_roused(cells: &FieldCells, slot: usize) -> bool {
    let mut beside = cells.behind(slot).chain(cells.beyond(slot));
    let shares_a_face = beside.any(|slot| cells.awake(slot));
    shares_a_face
        && cells.faces_round(slot).any(|at| {
            let (a, b) = (cells.owner(at), cells.face(at).b);
            let (here, there) = if a.slot as usize == slot {
                (a, b)
            } else {
                (b, a)
            };
            if !cells.awake(there.slot as usize) {
                return false;
            }
            let Some(deep) = depth_at_sea(cells, here) else {
                return false;
            };
            let off = depth_at_sea(cells, there).map(|deep| (cells.depth(there) - deep).abs());
            cells.q(at).abs() as f64 > WAKE_SPEED * deep || off.is_some_and(|off| off > WAKE_RISE)
        })
}

/// Put the open sea in chunk `slot`, asleep, back at the depths its cells
/// stood `before` the flows over its faces: what runs into it has gone out to
/// sea. Returns the volume that has, m³.
pub(super) fn hold(cells: &mut FieldCells, slot: usize, before: &[f64]) -> f64 {
    let deep = deep_cells(cells, slot).map(|(at, _)| (at, before[at.flat as usize]));
    let deep: Vec<(SpanIndex, f64)> = deep.collect();
    set_depths(cells, deep)
}

/// Stand cells at the depths given. Returns the volume that takes out of
/// them, m³.
fn set_depths(cells: &mut FieldCells, depths: Vec<(SpanIndex, f64)>) -> f64 {
    let over = depths.into_iter().map(|(at, depth)| {
        let stood = std::mem::replace(cells.depth_mut(at), depth);
        (stood - depth) * CELL_AREA
    });
    over.sum()
}

#[cfg(test)]
mod tests {
    use std::cell::Cell;

    use super::*;
    use crate::water::field::testing::{chunks_of, open, run};
    use crate::water::geometry::{Column, SpanGraph, CHUNK_COLUMNS};

    const SEA: SeaBoundary = SeaBoundary {
        level: 2.0,
        open: [true; 4],
    };

    /// Columns along a side of five chunks.
    const SIDE: i32 = 5 * CHUNK_COLUMNS;

    /// Five by five chunks of open sea 4 m deep, but where `land` gives the
    /// ground's height, filled to sea level.
    fn sea_round(land: impl Fn(i32, i32) -> Option<f32>) -> (SpanGraph, FieldCells) {
        let (graph, mut cells) = chunks_of(5, 5, Some(SEA), |i, k| {
            vec![open(land(i, k).unwrap_or(-2.0))]
        });
        for (i, k) in (0..SIDE).flat_map(|i| (0..SIDE).map(move |k| (i, k))) {
            if land(i, k).is_none() {
                let at = cells.index(&graph, Column::new(i, k), 0).unwrap();
                *cells.depth_mut(at) = 4.0;
            }
        }
        (graph, cells)
    }

    /// How far the water of the open sea stands from its level at most, m.
    fn off_level(cells: &FieldCells) -> f64 {
        (0..cells.len())
            .flat_map(|slot| deep_cells(cells, slot))
            .map(|(at, deep)| (cells.depth(at) - deep).abs())
            .fold(0.0, f64::max)
    }

    #[test]
    fn a_springs_water_runs_into_the_sea_and_most_of_it_sleeps() {
        let (graph, mut cells) = sea_round(|_, _| None);
        let spring = cells.index(&graph, Column::new(40, 40), 0).unwrap();
        let (held, poured) = (cells.volume(), Cell::new(0.0));
        let ran = run(&mut cells, 60.0, |cells, dt| {
            cells.pour_into(&[spring], 0.5 * dt as f64);
            poured.set(poured.get() + 0.5 * dt as f64);
        });
        let awake: Vec<usize> = cells.awake_slots().collect();
        assert!(
            awake.contains(&12) && awake.len() < 10,
            "only the sea round the spring is awake, {awake:?}"
        );
        assert!(off_level(&cells) < 0.02, "{} m", off_level(&cells));
        let error = held + poured.get() - ran.sunk - cells.volume();
        assert!(error.abs() < 1.0e-6, "{error} m³ astray");
    }

    #[test]
    fn a_wave_wakes_the_sea_it_comes_to_and_goes_out_of_it() {
        let (graph, mut cells) = sea_round(|_, _| None);
        run(&mut cells, 3.0, |_, _| {});
        assert!(cells.awake_slots().next().is_none(), "the sea sleeps");
        for (i, k) in (38..42).flat_map(|i| (38..42).map(move |k| (i, k))) {
            let at = cells.index(&graph, Column::new(i, k), 0).unwrap();
            *cells.depth_mut(at) += 2.0;
        }
        let held = cells.volume();
        let ran = run(&mut cells, 60.0, |_, _| {});
        assert!(ran.woke.iter().all(|&woke| woke > 0), "{:?}", ran.woke);
        assert!(cells.awake_slots().next().is_none(), "and sleeps again");
        assert_eq!(off_level(&cells), 0.0);
        let error = held - ran.sunk - cells.volume();
        assert!(error.abs() < 1.0e-6, "{error} m³ astray");
    }

    #[test]
    fn a_dry_pit_and_a_pond_beside_the_sea_keep_what_they_hold() {
        // On an island in the middle chunk: a pit down below sea level, and a
        // pond a metre above it.
        let within =
            |i: i32, k: i32, from: i32| (from..from + 5).contains(&i) && (36..44).contains(&k);
        let (graph, mut cells) = sea_round(|i, k| match (i, k) {
            _ if within(i, k, 33) => Some(-3.0),
            _ if within(i, k, 40) => Some(2.0),
            (32..=46, 34..=46) => Some(5.0),
            _ => None,
        });
        let at = |i: i32| cells.index(&graph, Column::new(i, 40), 0).unwrap();
        let (pit, pond) = (at(35), at(42));
        for (i, k) in (40..45).flat_map(|i| (36..44).map(move |k| (i, k))) {
            let at = cells.index(&graph, Column::new(i, k), 0).unwrap();
            *cells.depth_mut(at) = 1.0;
        }
        run(&mut cells, 10.0, |_, _| {});
        assert!(cells.awake_slots().next().is_none(), "all of it sleeps");
        assert_eq!(cells.depth(pit), 0.0);
        assert!((cells.depth(pond) - 1.0).abs() < 1.0e-9);
    }
}
