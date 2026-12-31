//! Falling water coming down: into the cells it lands in, which it pushes the
//! way it flies.

use smallvec::SmallVec;

use crate::water::field::cells::{FieldCells, CELL_AREA};
use crate::water::field::faces::{face_between, FaceRef, Push};
use crate::water::field::foam::landing_power;
use crate::water::geometry::{SpanGraph, SpanIndex, Step, COLUMN_SIZE};

use super::arc::{behind, cell_under, footprint};
use super::fall::Fall;
use super::falls::Falls;
use super::room::{make_room, Roofed};

/// Share of the level momentum it lands with that falling water gives the
/// water it lands in: the rest goes in the plunge.
pub(super) const CARRIED: f32 = 0.5;

/// Slowest a fall's water moves along an axis as it lands for it to push
/// the water there along it, m/s, and the fastest it drives that water.
const PUSHING_SPEED: f32 = 0.2;
const PUSHED_SPEED: f32 = 1.0;

/// How many cells a spent fall's last water looks through for room, out from
/// where it lands, and how deep it lies in each before it looks further, m. In
/// a flooded cave that is as far as its nearest open water.
const SPILL_REACH: usize = 256;
pub(super) const BACKED_UP: f64 = 0.1;

impl Falls {
    /// Bring down what each fall's water is due over `dt` seconds (`due`),
    /// into the cells it lands in, and have each pouring fall whose water
    /// is landing push the water there the way it flies. What those cells
    /// have no room for under their roofs stays in the air while the fall
    /// pours, and each face is told how much more may follow it there
    /// (`Flight::room`); a spent fall's backs up to where there is room
    /// (`back_up`) as it comes due, or all of it would be left to come down in
    /// the fall's last step. Returns the volume that came down outside the
    /// world, m³.
    pub(super) fn bring_down(&mut self, graph: &SpanGraph, cells: &mut FieldCells, dt: f32) -> f64 {
        let mut lost = 0.0;
        self.landings.clear();
        let mut roofed: Vec<Roofed> = Vec::new();
        for (list, edges) in self.chunks.iter_mut().zip(&self.edges) {
            for (fall, edge) in list.iter_mut().zip(edges) {
                if fall.spent.is_some() {
                    fall.into = fall.into.and_then(|_| cell_under(graph, cells, fall));
                }
                let into = footprint(graph, cells, fall);
                let due = fall.due(dt);
                if into.is_empty() {
                    fall.aloft -= due;
                    lost += due;
                } else {
                    let left = match fall.spent {
                        None => cells.pour_into(&into, due),
                        Some(_) => back_up(graph, cells, &into, due).0,
                    };
                    fall.aloft -= due - left;
                }
                if fall.lands() && !into.is_empty() {
                    let speed = fall.velocity.norm();
                    let height = fall.lip.y - fall.landing.y;
                    let power = landing_power(fall.pour, speed, height) / into.len() as f32;
                    self.landings.extend(into.iter().map(|&cell| (cell, power)));
                }
                if fall.flies() && fall.lands() && fall.landing == fall.foot {
                    push(graph, cells, fall, &into);
                }
                // A drowned jet throws nothing into the air to land.
                let all_roofed = into.iter().all(|&cell| cells.ceiling(cell).is_finite());
                if !into.is_empty() && all_roofed && !fall.drowned {
                    // A spent fall sends no more: it asks only for what it
                    // still has in the air.
                    let pouring = fall.pour as f64 * COLUMN_SIZE as f64;
                    let steady = match fall.spent {
                        None => pouring * fall.coming_down() as f64,
                        Some(_) => 0.0,
                    };
                    roofed.push(Roofed {
                        behind: behind(graph, cells, fall),
                        flight: edge.flight(),
                        aloft: fall.aloft,
                        need: fall.aloft.max(steady),
                        into,
                    });
                }
            }
        }
        make_room(graph, cells, &roofed);
        lost
    }
}

/// Bring down at once all the water `fall` still has in the air. Returns
/// what came down outside the world, m³.
pub(super) fn end(graph: &SpanGraph, cells: &mut FieldCells, fall: &Fall) -> f64 {
    let into = fall.into.and_then(|_| cell_under(graph, cells, fall));
    let into = footprint(graph, cells, &Fall { into, ..*fall });
    set_down(graph, cells, &into, fall.aloft)
}

/// Bring the last `volume` m³ of a fall down into the cells `into`, with
/// no fall left to hold in the air what there is no room for (`back_up`):
/// that is shared out over the cells it looked through, and only where none
/// of them has room does it stand in `into` over their roofs, until the
/// solver has carried it off. Returns what came down outside the world: all
/// of it where there are no cells.
pub(in crate::water::field) fn set_down(
    graph: &SpanGraph,
    cells: &mut FieldCells,
    into: &[SpanIndex],
    volume: f64,
) -> f64 {
    if into.is_empty() {
        return volume.max(0.0);
    }
    let (left, reached) = back_up(graph, cells, into, volume);
    let left = cells.pour_into(&reached[into.len()..], left);
    if left > 0.0 {
        let over = left / into.len() as f64 / CELL_AREA;
        for &cell in into {
            *cells.depth_mut(cell) += over;
        }
    }
    0.0
}

/// Bring `volume` m³ down into the cells `into`. What they have no room for
/// backs up into the nearest cells joined to them that have room, ring by
/// ring, as a sheet no deeper than `BACKED_UP` in each: poured whole into the
/// first open cell it reached, it would stand there as a column metres high.
/// Returns what found no room, m³, and the cells looked through, `into`
/// first.
fn back_up(
    graph: &SpanGraph,
    cells: &mut FieldCells,
    into: &[SpanIndex],
    volume: f64,
) -> (f64, SmallVec<[SpanIndex; 32]>) {
    let mut left = cells.pour_into(into, volume);
    let mut reached: SmallVec<[SpanIndex; 32]> = into.iter().copied().collect();
    let mut ring = 0..reached.len();
    while left > 0.0 && !ring.is_empty() && reached.len() < SPILL_REACH {
        let outer = reached.len();
        for at in ring {
            for beside in graph.orthogonal_neighbours(cells.span(reached[at])) {
                let Some(beside) = graph.index_of(beside.span) else {
                    continue;
                };
                if !reached.contains(&beside) {
                    reached.push(beside);
                }
            }
        }
        ring = outer..reached.len();
        left = cells.pour_up_to(&reached[ring.clone()], left, BACKED_UP);
    }
    (left, reached)
}

/// Have `fall`'s water push the water it lands in the way it flies: on each
/// axis it moves along, the face of each cell it lands in on the side it
/// is headed for takes a share of the momentum it lands with, until its
/// water runs at a share of the speed the fall lands at.
fn push(graph: &SpanGraph, cells: &mut FieldCells, fall: &Fall, into: &[SpanIndex]) {
    if into.is_empty() {
        return;
    }
    let share = CARRIED * fall.pour / (into.len() as f32 * COLUMN_SIZE);
    for &cell in into {
        for (speed, step) in [
            (fall.velocity.x, Step { di: 1, dk: 0 }),
            (fall.velocity.y, Step { di: 0, dk: 1 }),
        ] {
            if speed.abs() < PUSHING_SPEED {
                continue;
            }
            let ahead = if speed > 0.0 {
                step
            } else {
                Step {
                    di: -step.di,
                    dk: -step.dk,
                }
            };
            if let Some(face) = face_towards(graph, cells, cell, ahead) {
                cells.pushes.push(Push {
                    face,
                    rate: share * speed,
                    speed: (CARRIED * speed).clamp(-PUSHED_SPEED, PUSHED_SPEED),
                });
            }
        }
    }
}

/// The face between `cell` and the cell joined to it across `step`, if
/// there is one.
fn face_towards(
    graph: &SpanGraph,
    cells: &FieldCells,
    cell: SpanIndex,
    step: Step,
) -> Option<FaceRef> {
    let beside = graph.joined(cells.span(cell), step).into_iter().next()?;
    let other = cells.index(graph, beside.span.column, beside.span.ordinal)?;
    face_between(cells, cell, other)
}
