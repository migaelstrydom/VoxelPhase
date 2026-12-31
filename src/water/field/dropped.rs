//! Water a blast has let through the floor under it, on its way down.
//!
//! Where a blast breaks through a pond's floor into a cave, the pond's water
//! over the hole has nothing under it but the cave's floor, metres down. It
//! falls there: until it has had time to, it is in the air, and none of it is
//! in any cell. The body itself is not drawn. What is seen coming down is the
//! falls off the hole's edges (`falls`), whose arcs start from the top of the
//! water, so the body is brought down from when its top lands: any sooner, and
//! there would be water on the cave's floor before any is seen to reach it.

use rustc_hash::FxHashSet;

use crate::water::falling::fall_time;
use crate::water::geometry::{SpanGraph, SpanIndex};

use super::cells::{FieldCells, CELL_AREA};
use super::falls::set_down;
use super::remap::Renames;

/// The least water falls to be in the air on its way, m. Over less, as into a
/// cave full of water, it is down before the water round it closes in.
const LEAST_DROP: f32 = 1.0;

/// The water of a cell that has lost its floor.
#[derive(Debug, Clone, Copy)]
pub struct Loosed {
    /// The cell below, whose span took in the one it stood in.
    pub into: SpanIndex,
    /// The floor it stood on, m.
    pub bed: f32,
    /// How deep it stood, m.
    pub depth: f64,
}

/// One cell's water, falling as a body.
#[derive(Debug, Clone, Copy)]
struct Drop {
    into: SpanIndex,
    /// What is still in the air, m³.
    aloft: f64,
    /// How long it has been falling, s.
    age: f32,
    /// How long it takes to begin to come down, and until all of it is, s.
    lands: (f32, f32),
}

/// All the water falling so.
#[derive(Debug, Clone, Default)]
pub struct Dropped {
    drops: Vec<Drop>,
}

impl Dropped {
    /// Let `loosed` fall into the cells below, as their water stands now.
    /// Returns those it is in the air over: water deeper than it has to fall
    /// is on the floor below before its top has left the pond, one body from
    /// there to the surface, and stands there at once.
    pub fn let_go(&mut self, cells: &mut FieldCells, loosed: &[Loosed]) -> FxHashSet<SpanIndex> {
        let mut holes = FxHashSet::default();
        for water in loosed {
            let drop = water.bed - cells.surface(water.into) as f32;
            if drop < LEAST_DROP.max(water.depth as f32) {
                *cells.depth_mut(water.into) += water.depth;
                continue;
            }
            // It takes as long to come down as it would from its underside
            // on.
            let top = fall_time(drop + water.depth as f32);
            self.drops.push(Drop {
                into: water.into,
                aloft: water.depth * CELL_AREA,
                age: 0.0,
                lands: (top, 2.0 * top - fall_time(drop)),
            });
            holes.insert(water.into);
        }
        holes
    }

    /// The water in the air, m³.
    pub fn aloft(&self) -> f64 {
        self.drops.iter().map(|drop| drop.aloft).sum()
    }

    /// Follow an edit that laid chunks out again. Returns the volume whose
    /// ground is gone from under it, which falls out of the world, m³.
    pub fn rename(&mut self, renames: &Renames) -> f64 {
        let mut lost = 0.0;
        self.drops.retain_mut(|drop| match renames.now(drop.into) {
            Some(into) => {
                drop.into = into;
                true
            }
            None => {
                lost += drop.aloft;
                false
            }
        });
        lost
    }

    /// Fall for `dt` seconds, and bring down what has got there, evenly over
    /// the time it takes to land. What there is no room for under a roof
    /// waits until the end of that, and then backs up.
    pub fn bring_down(&mut self, graph: &SpanGraph, cells: &mut FieldCells, dt: f32) {
        self.drops.retain_mut(|drop| {
            let left = drop.lands.1 - drop.age.max(drop.lands.0);
            drop.age += dt;
            let landing = drop.age - drop.lands.0;
            cells.wake(drop.into.slot as usize);
            if landing <= 0.0 {
                return true;
            }
            if drop.age >= drop.lands.1 {
                set_down(graph, cells, &[drop.into], drop.aloft);
                return false;
            }
            let due = drop.aloft * (landing.min(dt) / left) as f64;
            drop.aloft -= due - cells.pour_into(&[drop.into], due);
            true
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::water::field::falls::{set_off, Falls};
    use crate::water::field::remap::{carry, Carried};
    use crate::water::field::solver::FieldSolver;
    use crate::water::field::testing::{open, roofed, stacked};
    use crate::water::geometry::{
        Column, RemapEntry, Span, SpanChunk, SpanRemap, COLUMNS_PER_CHUNK,
    };

    /// The pond's floor over the cave's, m, and how deep the pond stands.
    const FLOOR: f32 = 6.0;
    const DEPTH: f64 = 2.0;

    /// The column whose floor is broken.
    const HOLE: Column = Column { i: 5, k: 5 };

    /// A pond over a cave holding water `flooded` deep, whose floor an edit
    /// has just broken through at `HOLE`, and what came of it.
    fn broken_through(flooded: f64) -> (SpanGraph, FieldCells, Carried) {
        edited(flooded, &[open(0.0)])
    }

    /// The same pond, where the edit has left `HOLE` with the spans `left`, both
    /// of its old ones in the lowest.
    fn edited(flooded: f64, left: &[Span]) -> (SpanGraph, FieldCells, Carried) {
        let (mut graph, mut cells) = stacked(|_, _| vec![roofed(0.0, FLOOR - 1.0), open(FLOOR)]);
        for span in graph.all_refs().collect::<Vec<_>>() {
            let at = cells.index(&graph, span.column, span.ordinal).unwrap();
            *cells.depth_mut(at) = [flooded, DEPTH][span.ordinal as usize];
        }
        let chunk = HOLE.chunk();
        let old = graph.spans(HOLE).to_vec();
        let columns: Vec<_> = (0..COLUMNS_PER_CHUNK)
            .map(|local| match chunk.column(local) {
                HOLE => left.to_vec(),
                column => graph.spans(column).to_vec(),
            })
            .collect();
        graph.replace_chunk(chunk, SpanChunk::from_columns(&columns, 2));
        let entry = |ordinal: u8| RemapEntry {
            column: HOLE,
            old_ordinal: ordinal,
            old: old[ordinal as usize],
            new_ordinal: Some(0),
            rests: ordinal == 0,
        };
        let remap = SpanRemap {
            columns: vec![HOLE],
            entries: vec![entry(0), entry(1)],
            chunks: vec![chunk],
        };
        let carried = carry(&mut cells, &graph, &remap, None);
        (graph, cells, carried)
    }

    #[test]
    fn water_let_through_a_floor_is_down_once_it_has_had_time_to_fall() {
        let (graph, mut cells, carried) = broken_through(0.0);
        let below = cells.index(&graph, HOLE, 0).unwrap();
        let mut dropped = Dropped::default();
        dropped.let_go(&mut cells, &carried.loosed);
        let held = cells.volume() + dropped.aloft();
        assert_eq!(dropped.aloft(), DEPTH * CELL_AREA);
        let first = fall_time(FLOOR + DEPTH as f32);
        let last = 2.0 * first - fall_time(FLOOR);
        let dt = 1.0 / 60.0;
        let mut time = 0.0;
        while time < last + dt {
            dropped.bring_down(&graph, &mut cells, dt);
            time += dt;
            let down = cells.depth(below);
            if time < first - dt {
                assert_eq!(down, 0.0, "{time} s after the blast");
            } else if time > first + dt && time < last - dt {
                assert!(down > 0.0 && down < DEPTH, "{down} m at {time} s");
            }
            let holds = cells.volume() + dropped.aloft();
            assert!((holds - held).abs() < 1.0e-9);
        }
        assert!((cells.depth(below) - DEPTH).abs() < 1.0e-9);
        assert_eq!(dropped.aloft(), 0.0);
    }

    #[test]
    fn water_let_into_a_full_cave_is_down_at_once() {
        let full = FLOOR as f64 - 0.5;
        let (graph, mut cells, carried) = broken_through(full);
        let mut dropped = Dropped::default();
        dropped.let_go(&mut cells, &carried.loosed);
        let below = cells.index(&graph, HOLE, 0).unwrap();
        assert_eq!((dropped.aloft(), cells.depth(below)), (0.0, full + DEPTH));
    }

    #[test]
    fn water_deeper_than_it_has_to_fall_is_down_at_once() {
        let flooded = FLOOR as f64 - 0.5 * DEPTH;
        assert!(FLOOR as f64 - flooded >= LEAST_DROP as f64);
        let (graph, mut cells, carried) = broken_through(flooded);
        let mut dropped = Dropped::default();
        assert!(dropped.let_go(&mut cells, &carried.loosed).is_empty());
        let below = cells.index(&graph, HOLE, 0).unwrap();
        let held = (dropped.aloft(), cells.depth(below));
        assert_eq!(held, (0.0, flooded + DEPTH));
    }

    #[test]
    fn water_over_a_sheet_an_edit_leaves_stays_over_it() {
        let (roof, floor) = (FLOOR - 0.5, FLOOR - 0.3);
        let (graph, cells, carried) = edited(roof as f64, &[roofed(0.0, roof), open(floor)]);
        assert!(carried.loosed.is_empty());
        let above = cells.index(&graph, HOLE, 1).unwrap();
        assert!((cells.depth(above) - DEPTH).abs() < 1.0e-6);
    }

    #[test]
    fn what_pours_over_a_new_hole_s_edges_flies_from_the_first_step() {
        let (graph, mut cells, carried) = broken_through(0.0);
        let mut falls = Falls::default();
        let holes = Dropped::default().let_go(&mut cells, &carried.loosed);
        set_off(&mut cells, &carried.laid, &holes);
        falls.find(&graph, &mut cells, None, 0.0);
        let dt = 1.0 / 60.0;
        let stepped = FieldSolver::default().step(&mut cells, dt);
        falls.find(&graph, &mut cells, Some(&stepped.brinks), dt);
        let below = cells.index(&graph, HOLE, 0).unwrap();
        assert_eq!(cells.depth(below), 0.0);
        assert!(falls.aloft() > 0.0);
    }
}
