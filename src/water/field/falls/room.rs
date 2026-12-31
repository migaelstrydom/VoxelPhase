//! The room under a roof that falls landing there share.

use rustc_hash::FxHashMap;
use smallvec::SmallVec;

use crate::water::field::cells::{FieldCells, CELL_AREA};
use crate::water::geometry::{SpanGraph, SpanIndex};

/// Most cells under roofs counted as where falls' water spreads to from
/// where it lands (`Bodies`).
const BODY_REACH: usize = 512;

/// How many times what the falls landing under roofs ask for (`Roofed::need`)
/// the room found for them is looked for: where there is that much, each
/// one's share holds what it has in the air and as much again.
const ROOM_TO_SPARE: f64 = 2.0;

/// A fall that comes down under roofs, as its landing's room is shared out.
pub(super) struct Roofed {
    /// The cell it leaves, and those its arc flies through on its way
    /// down: its water does not spread back into them, which the water
    /// behind it fills as soon as it stops.
    pub(super) behind: SmallVec<[SpanIndex; 8]>,
    /// Its face's flight, while it pours: the slot of its chunk, and its place
    /// in `ChunkFlow::flights` there.
    pub(super) flight: Option<(u32, u32)>,
    /// The water it has in the air, m³.
    pub(super) aloft: f64,
    /// The room it asks of where it lands, m³: the water it has in the
    /// air, or, while it pours, as much as it holds there pouring as it
    /// pours now, if more.
    pub(super) need: f64,
    /// The cells it lands in, every one under a roof.
    pub(super) into: SmallVec<[SpanIndex; 4]>,
}

/// The room under roofs that falls' water spreads through from where it
/// lands, m³, and what the falls landing there ask of it.
struct Body {
    room: f64,
    need: f64,
}

/// The bodies found so far, and which of them each of their cells is in.
#[derive(Default)]
struct Bodies {
    all: Vec<Body>,
    of: FxHashMap<SpanIndex, usize>,
}

/// Tell each pouring fall's flight that comes down under roofs how much
/// more of its water has room to: its share of the room in the body of
/// roofed cells it lands in (`Bodies`), which the falls landing there share
/// as they ask for it, less what it already has in the air. A cave that
/// carries off what lands in it has room to spare for every one of them;
/// one filling up holds them back.
pub(super) fn make_room(graph: &SpanGraph, cells: &mut FieldCells, roofed: &[Roofed]) {
    if roofed.is_empty() {
        return;
    }
    let need: f64 = roofed.iter().map(|fall| fall.need).sum();
    let enough = ROOM_TO_SPARE * need;
    let leaving: SmallVec<[SpanIndex; 16]> = (roofed.iter())
        .flat_map(|fall| fall.behind.iter().copied())
        .collect();
    let mut bodies = Bodies::default();
    let mut joins = Vec::with_capacity(roofed.len());
    for fall in roofed {
        let body = bodies.landed_in(graph, cells, &fall.into, &leaving, enough);
        bodies.all[body].need += fall.need;
        joins.push(body);
    }
    for (fall, body) in roofed.iter().zip(joins) {
        let (Some((slot, flight)), body) = (fall.flight, &bodies.all[body]) else {
            continue;
        };
        if body.room.is_finite() && body.need > 0.0 {
            let share = body.room * fall.need / body.need;
            let flight = &mut cells.flow[slot as usize].flights[flight as usize];
            flight.room = (share - fall.aloft).max(0.0);
        }
    }
}

impl Bodies {
    /// The body that water landing in the roofed cells `into` spreads through:
    /// those, and the roofed cells with room joined to them, but for the
    /// cells falls leave and fly through (`leaving`). One already found, where
    /// they reach it.
    ///
    /// Its room is counted until it covers `enough` or `BODY_REACH` cells have
    /// been taken in; it is without end where they open onto a cell under
    /// the sky, up which the water can rise. Counted only where it lands,
    /// the room would choke a fall into a cave: a second's water in the air is
    /// more than the few cells it lands in hold, while the cave round them
    /// carries it off as it lands.
    fn landed_in(
        &mut self,
        graph: &SpanGraph,
        cells: &FieldCells,
        into: &[SpanIndex],
        leaving: &[SpanIndex],
        enough: f64,
    ) -> usize {
        if let Some(&body) = into.iter().find_map(|cell| self.of.get(cell)) {
            return body;
        }
        let body = self.all.len();
        self.of.extend(into.iter().map(|&cell| (cell, body)));
        let mut reached = into.to_vec();
        let mut room = 0.0;
        let mut at = 0;
        'spreading: while at < reached.len() {
            let cell = reached[at];
            at += 1;
            room += cells.room(cell).max(0.0) * CELL_AREA;
            if room >= enough || reached.len() >= BODY_REACH {
                continue;
            }
            for beside in graph.orthogonal_neighbours(cells.span(cell)) {
                let Some(beside) = graph.index_of(beside.span) else {
                    continue;
                };
                if leaving.contains(&beside) {
                    continue;
                }
                match self.of.get(&beside) {
                    Some(&other) if other != body => {
                        self.of.extend(reached.iter().map(|&cell| (cell, other)));
                        return other;
                    }
                    Some(_) => continue,
                    None => {}
                }
                if !cells.ceiling(beside).is_finite() {
                    room = f64::INFINITY;
                    break 'spreading;
                }
                if !cells.full(beside) {
                    self.of.insert(beside, body);
                    reached.push(beside);
                }
            }
        }
        self.all.push(Body { room, need: 0.0 });
        body
    }
}
