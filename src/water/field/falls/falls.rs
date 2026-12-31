//! Every fall in the field: found where water goes over an edge, held on to
//! from step to step, and followed down.

use crate::water::field::cells::FieldCells;
use crate::water::field::faces::{FaceRef, Flight};
use crate::water::field::remap::Renames;
use crate::water::geometry::{SpanGraph, SpanIndex};

use super::arc::follow;
use super::coming_down::end;
use super::edge::{direction_of, Edge};
use super::fall::Fall;
use super::leaving::{driving_head, met, off_edge, over, Brink, JetLines, MIN_POUR};
use super::rows::EVENINGS;

/// Least step between two cells' surfaces that water can fall or burst
/// across, m: under both `falls`' step and a jet's clearance.
const LEAST_STEP: f64 = 0.25;

/// The least step a fall found the step before is still found across, m. The
/// water at a brink rocks from one step to the next, by a hand's depth where a
/// torrent bursts out into the water heaped at its mouth, and judged each
/// time against one line, a fall near it would be drawn one way and the other
/// on alternate frames. Jets hold to theirs as well (`JetLines`).
const HELD_STEP: f64 = 0.1;

/// How long a fall is kept on as it was while the water over its face,
/// still pouring its way, no longer meets the lines it is judged by, s.
/// Where a torrent bursts out the water surges and ebbs by more than any
/// margin from one step to the next, and a fall lost and found again over
/// a few frames would be drawn flickering.
pub(super) const GRACE: f32 = 0.15;

/// How quickly a fall found again takes up the discharge its face carries
/// now, from what it carried, s: the time over which it closes all but a
/// third of the difference. The discharge over a torrent's lip rocks by a
/// few hundredths from one step to the next, and a jet's thickness and the
/// height of its top, taken from it, would shimmer.
const POUR_EASE: f32 = 0.05;

/// Every fall in the field, by the cell it leaves: those pouring, and those
/// spent whose last water is still coming down.
#[derive(Debug, Clone, Default)]
pub struct Falls {
    /// Per chunk slot: the falls leaving its cells, by cell and direction.
    pub(super) chunks: Vec<Vec<Fall>>,
    /// Per chunk slot, for each of its falls: what it falls over.
    pub(super) edges: Vec<Vec<Edge>>,
    /// Each cell water came down in when the falls were last found, and
    /// the power it landed there with, per metre of its fall's lip, m³/s³.
    pub(super) landings: Vec<(SpanIndex, f32)>,
}

impl Falls {
    /// The fall from cell `from` over its edge in `direction` (an index
    /// into `ORTHOGONAL`), if its water falls there.
    pub fn get(&self, from: SpanIndex, direction: usize) -> Option<&Fall> {
        let list = self.chunks.get(from.slot as usize)?;
        let key = (from.flat, direction as u8);
        list.binary_search_by_key(&key, |f| (f.from.flat, f.direction))
            .ok()
            .map(|at| &list[at])
    }

    /// The falls leaving the cells of chunk `slot`, by cell and direction.
    pub fn of_slot(&self, slot: usize) -> &[Fall] {
        self.chunks.get(slot).map_or(&[], Vec::as_slice)
    }

    /// Every fall.
    pub fn iter(&self) -> impl Iterator<Item = &Fall> + '_ {
        self.chunks.iter().flatten()
    }

    /// The water in the air, m³.
    pub fn aloft(&self) -> f64 {
        self.iter().map(|fall| fall.aloft).sum()
    }

    /// Each cell water came down in when the falls were last found, and
    /// the power it landed there with, per metre of its fall's lip, m³/s³.
    pub fn landings(&self) -> &[(SpanIndex, f32)] {
        &self.landings
    }

    pub fn len(&self) -> usize {
        self.chunks.iter().map(Vec::len).sum()
    }

    pub fn is_empty(&self) -> bool {
        self.chunks.iter().all(Vec::is_empty)
    }

    /// Follow an edit that laid chunks out again: each fall is over the same
    /// edge it was, its cells and its face by their names now. The last of
    /// one whose cell is gone comes down at once. Returns the volume that
    /// came down outside the world, m³.
    pub(in crate::water::field) fn rename(
        &mut self,
        graph: &SpanGraph,
        cells: &mut FieldCells,
        renames: &Renames,
    ) -> f64 {
        self.take_flights(cells);
        let mut lost = 0.0;
        for (list, edges) in self.chunks.iter_mut().zip(&mut self.edges) {
            let mut named = Vec::with_capacity(list.len());
            for (mut fall, edge) in list.drain(..).zip(edges.drain(..)) {
                match renames.now(fall.from) {
                    Some(from) => {
                        fall.from = from;
                        named.push((fall, edge.renamed(cells, from, renames)));
                    }
                    None => lost += end(graph, cells, &fall),
                }
            }
            named.sort_unstable_by_key(|(fall, _)| (fall.from.flat, fall.direction));
            (*list, *edges) = named.into_iter().unzip();
        }
        lost
    }

    /// Find every fall again as the water stands `dt` seconds on, give each
    /// face its flight, and bring down the water that is due. Returns the
    /// volume that came down outside the world, m³. Only an awake chunk's
    /// faces carry water, and every flight is found afresh, so none outlives
    /// the cells it names.
    ///
    /// Each fall's velocity is first taken from its own water, then evened
    /// out along its lip with the falls it runs on into: a cell's velocity
    /// at a brink is the mean of a few faces, and thrown each its own way
    /// the falls of one lip would cross in the air. Only then is each
    /// followed down.
    ///
    /// A fall found where one was before is that fall, older, with the
    /// water it had in the air, and is held to by a margin (`HELD_STEP`,
    /// `JetLines`). One whose face still pours its way, though the water no
    /// longer meets the lines a fall is judged by, is kept on as it was for
    /// a moment (`GRACE`). One no longer found is spent, and kept while its
    /// water is still coming down.
    ///
    /// Falls that fly at each other across a gap meet there (`meet`), and
    /// a fall landing under roofs sends no more into the air than the body
    /// of cells it lands in has room for (`make_room`).
    ///
    /// `brinks` are the faces to look at: those the solver found a step
    /// across as it last stepped. None looks at every awake chunk's faces,
    /// as after an edit, when the solver has not seen the ground as it is.
    pub(in crate::water::field) fn find(
        &mut self,
        graph: &SpanGraph,
        cells: &mut FieldCells,
        brinks: Option<&[FaceRef]>,
        dt: f32,
    ) -> f64 {
        let count = cells.len();
        self.take_flights(cells);
        cells.pushes.clear();
        let mut found: Vec<Vec<(Fall, Edge)>> = vec![Vec::new(); count];
        let every: Vec<FaceRef>;
        let brinks = match brinks {
            Some(brinks) => brinks,
            None => {
                every = (cells.awake_slots())
                    .flat_map(|slot| cells.faces(slot))
                    .collect();
                &every
            }
        };
        // The faces of the falls found the step before are looked at again
        // whatever the solver saw across them, so each is held to by a
        // margin (`HELD_STEP`).
        let held = self.held_faces();
        for &at in brinks.iter().chain(&held) {
            let Some((fall, edge)) = self.over_face(graph, cells, at, dt) else {
                continue;
            };
            // Two spans across one edge: the cell's water falls to one.
            let list = &mut found[fall.from.slot as usize];
            let same = |f: &Fall| f.from == fall.from && f.direction == fall.direction;
            match list.iter_mut().find(|(f, _)| same(f)) {
                Some(held) if held.0.pour >= fall.pour => {}
                Some(held) => *held = (fall, edge),
                None => list.push((fall, edge)),
            }
        }
        self.keep_lapsed(cells, &mut found, dt);
        for slot in cells.awake_slots() {
            let list = &mut found[slot];
            let boundary = cells.ground[slot].boundary.iter();
            for (edge, &q) in boundary.zip(&cells.flow[slot].out) {
                let from = SpanIndex {
                    slot: slot as u32,
                    flat: edge.cell,
                };
                let direction = direction_of(edge.axis, edge.outward);
                list.extend(off_edge(cells, from, direction, q, edge.outside));
            }
        }
        self.chunks.resize_with(count, Vec::new);
        self.edges.resize_with(count, Vec::new);
        let mut lost = 0.0;
        for (slot, mut list) in found.into_iter().enumerate() {
            let key = |(fall, _): &(Fall, Edge)| (fall.from.flat, fall.direction);
            list.sort_unstable_by_key(key);
            list.dedup_by_key(|held| key(held));
            let before = std::mem::take(&mut self.chunks[slot]);
            lost += carry_on(graph, cells, before, &mut list, dt);
            list.sort_unstable_by_key(key);
            (self.chunks[slot], self.edges[slot]) = list.into_iter().unzip();
        }
        // How low each fall's water may lie as it leaves: the floor of the
        // hole a jet fills, the underside of one that does not, the bed
        // under water going over a lip.
        let floors: Vec<Vec<f32>> = (self.chunks.iter())
            .map(|list| list.iter().map(|fall| fall.roof() - fall.opening).collect())
            .collect();
        for _ in 0..EVENINGS {
            self.even_out(graph, cells, &floors);
        }
        self.land(graph, cells, dt);
        lost + self.bring_down(graph, cells, dt)
    }

    /// The fall over face `at`, if its water falls there, `dt` seconds after the
    /// falls were last found: as it leaves its lip, not yet followed down.
    fn over_face(
        &self,
        graph: &SpanGraph,
        cells: &FieldCells,
        at: FaceRef,
        dt: f32,
    ) -> Option<(Fall, Edge)> {
        if !cells.awake(at.slot as usize) {
            return None;
        }
        let (face, owner, q) = (cells.face(at), cells.owner(at), cells.q(at));
        if q.abs() < MIN_POUR {
            return None;
        }
        let (upper, lower, sign) = if q > 0.0 {
            (owner, face.b, 1.0)
        } else {
            (face.b, owner, -1.0)
        };
        let direction = direction_of(face.axis, sign);
        let was = (self.get(upper, direction as usize)).filter(|fall| fall.spent.is_none());
        // Water falls only where it pours between surfaces a step apart. A
        // jet found the step before is judged by its lines alone: the step
        // out of a hole run full is the height its top stands clear.
        let step = cells.surface(owner) - cells.surface(face.b);
        let least = match was {
            Some(was) if was.driven => 0.0,
            Some(_) => HELD_STEP,
            None => LEAST_STEP,
        };
        // Nor does it fall into water pressed against a roof, which has no
        // surface to fall to: the two are one body, run full.
        if step.abs() < least || cells.full(lower) {
            return None;
        }
        let head = driving_head(cells, upper, face, q > 0.0);
        let pour = match was {
            Some(was) => {
                let take = 1.0 - (-dt / POUR_EASE).exp();
                was.pour + (q.abs() - was.pour) * take
            }
            None => q.abs(),
        };
        let lines = JetLines::after(was);
        let brink = Brink {
            upper,
            lower,
            direction,
            floor: face.floor,
        };
        let mut fall = over(graph, cells, &brink, pour, head, lines)?;
        if fall.driven && !fall.drowned {
            if let Some(level) = met(graph, cells, &fall, lower, lines.flies) {
                if fall.roof() - level < lines.seen {
                    return None;
                }
                fall.drowned = true;
            }
        }
        let edge = Edge::Face {
            slot: at.slot,
            index: at.index,
            below: lower,
            flight: None,
        };
        Some((fall, edge))
    }

    /// Keep on, as it was, each pouring fall found the step before and not
    /// found again, while the water over its face still pours its way into
    /// a cell with room for it, for no longer than `GRACE` in all.
    fn keep_lapsed(&self, cells: &FieldCells, found: &mut [Vec<(Fall, Edge)>], dt: f32) {
        for (list, edges) in self.chunks.iter().zip(&self.edges) {
            for (fall, edge) in list.iter().zip(edges) {
                let Edge::Face {
                    slot, index, below, ..
                } = *edge
                else {
                    continue;
                };
                let lapsed = fall.lapsed + dt;
                if fall.spent.is_some() || lapsed > GRACE {
                    continue;
                }
                let again = &mut found[fall.from.slot as usize];
                if again
                    .iter()
                    .any(|(f, _)| f.from == fall.from && f.direction == fall.direction)
                {
                    continue;
                }
                let at = FaceRef { slot, index };
                let ends = (cells.owner(at), cells.face(at).b);
                let pouring = if ends == (fall.from, below) {
                    cells.q(at)
                } else if ends == (below, fall.from) {
                    -cells.q(at)
                } else {
                    continue;
                };
                let awake = cells.awake(slot as usize);
                if !awake || pouring < MIN_POUR || cells.full(below) {
                    continue;
                }
                let edge = Edge::Face {
                    slot,
                    index,
                    below,
                    flight: None,
                };
                let fall = Fall {
                    pour: pouring,
                    age: 0.0,
                    lapsed,
                    aloft: 0.0,
                    ..*fall
                };
                again.push((fall, edge));
            }
        }
    }

    /// The faces of the pouring falls found the step before.
    fn held_faces(&self) -> Vec<FaceRef> {
        (self.chunks.iter().zip(&self.edges))
            .flat_map(|(list, edges)| list.iter().zip(edges))
            .filter(|(fall, _)| fall.spent.is_none())
            .filter_map(|(_, edge)| match *edge {
                Edge::Face { slot, index, .. } => Some(FaceRef { slot, index }),
                Edge::Map { .. } | Edge::Spent => None,
            })
            .collect()
    }

    /// Take what each fall's face has sent into the air since the falls
    /// were last found, and end last time's flights. A face laid again
    /// since has none.
    fn take_flights(&mut self, cells: &mut FieldCells) {
        for (list, edges) in self.chunks.iter_mut().zip(&mut self.edges) {
            for (fall, edge) in list.iter_mut().zip(edges) {
                let Edge::Face { slot, flight, .. } = edge else {
                    continue;
                };
                if let Some(flight) = flight.take() {
                    fall.aloft += cells.flow[*slot as usize].flights[flight as usize].aloft;
                }
            }
        }
        for flow in &mut cells.flow {
            for flight in flow.flights.drain(..) {
                if let Some(mark) = flow.flight.get_mut(flight.face as usize) {
                    *mark = None;
                }
            }
        }
    }

    /// Follow every pouring fall down from its lip to where it lands, `dt`
    /// seconds after it was last followed, bring together those that fly
    /// at each other (`meet`), and give the face each goes over its flight.
    fn land(&mut self, graph: &SpanGraph, cells: &mut FieldCells, dt: f32) {
        for (list, edges) in self.chunks.iter_mut().zip(&self.edges) {
            for (fall, edge) in list.iter_mut().zip(edges) {
                follow(graph, cells, fall, edge);
            }
        }
        self.meet(graph, cells);
        for (list, edges) in self.chunks.iter_mut().zip(&mut self.edges) {
            for (fall, edge) in list.iter_mut().zip(edges) {
                if matches!(edge, Edge::Spent) {
                    continue;
                }
                fall.settling = fall.flight_time().max(fall.settling - dt);
                let Edge::Face {
                    slot,
                    index,
                    flight,
                    ..
                } = edge
                else {
                    continue;
                };
                // A drowned jet's water goes over its face as over any
                // other: none of it flies.
                if fall.drowned {
                    continue;
                }
                let at = FaceRef {
                    slot: *slot,
                    index: *index,
                };
                let from_owner = fall.from == cells.owner(at);
                let flow = &mut cells.flow[*slot as usize];
                *flight = Some(flow.flights.len() as u32);
                flow.flight[*index as usize] = *flight;
                flow.flights.push(Flight {
                    face: *index,
                    from_owner,
                    aloft: 0.0,
                    room: f64::INFINITY,
                });
            }
        }
    }
}

/// Carry the falls of a chunk, as they were `before`, on into those `found`
/// there now (in order of cell and direction), `dt` seconds later. One
/// found again is the same fall, older, with the water it had in the air.
/// One not found is spent: it is added to `found` while its water is still
/// coming down, and otherwise what it had left is brought down at once.
/// Returns the volume that came down outside the world, m³.
fn carry_on(
    graph: &SpanGraph,
    cells: &mut FieldCells,
    before: Vec<Fall>,
    found: &mut Vec<(Fall, Edge)>,
    dt: f32,
) -> f64 {
    let mut lost = 0.0;
    let count = found.len();
    let mut waiting = vec![false; count];
    let mut spent = Vec::new();
    for old in before {
        let key = (old.from.flat, old.direction);
        let again = found[..count]
            .binary_search_by_key(&key, |(f, _)| (f.from.flat, f.direction))
            .ok();
        // A jet found drowned with water it threw still in the air is not
        // seen so yet: that water comes down first, where it was going,
        // as a spent fall's does.
        let thrown = |i: usize| found[i].0.drowned && !old.drowned && old.aloft > 0.0;
        match again {
            Some(i) if !thrown(i) => {
                let now = &mut found[i].0;
                now.age = old.age + dt;
                now.settling = old.settling;
                now.aloft += old.aloft;
            }
            drowned => {
                let ghost = Fall {
                    age: old.age + dt,
                    spent: Some(old.spent.unwrap_or(0.0) + dt),
                    ..old
                };
                if ghost.spent >= Some(ghost.coming_down()) {
                    lost += end(graph, cells, &ghost);
                } else {
                    spent.push((ghost, Edge::Spent));
                    if let Some(i) = drowned {
                        waiting[i] = true;
                    }
                }
            }
        }
    }
    let mut waiting = waiting.into_iter();
    found.retain(|_| !waiting.next().unwrap_or(false));
    found.extend(spent);
    lost
}
