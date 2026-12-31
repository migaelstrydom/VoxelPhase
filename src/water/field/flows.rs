//! What the faces carry over a substep, as each chunk gathers it: all the
//! water that comes into its cells or leaves them, over its own faces, those
//! that reach into it from the chunks beside it, and the map's edge.
//!
//! A face on a border is seen from both sides, once by each chunk, so that a
//! pass over the chunks writes nothing but each one's own cells. A chunk
//! always meets its flows in one order, that of the chunks and the faces in
//! them, so a cell's sum is the same to the last bit whoever works it out.

use crate::water::geometry::{SpanIndex, COLUMN_SIZE};

use super::cells::FieldCells;
use super::faces::{FaceRef, Flight};

/// What takes the water a face moves.
#[derive(Debug, Clone, Copy)]
pub(super) enum Taker {
    /// The cell across the face.
    Across(SpanIndex),
    /// The air, while it falls: the flight of its owner's chunk by that index.
    Air(u32),
}

/// Water moving over a face.
#[derive(Debug, Clone, Copy)]
pub(super) struct Flow {
    pub face: FaceRef,
    pub giver: SpanIndex,
    pub taker: Taker,
    /// What the face's discharge would move, m³.
    pub volume: f64,
}

/// The flows of a substep of `dt` seconds.
#[derive(Clone, Copy)]
pub(super) struct Flows<'a> {
    pub cells: &'a FieldCells,
    /// Per slot: whether the chunk's faces are stepped. No water moves over
    /// those that are not, whatever they are marked with.
    pub stepped: &'a [bool],
    pub dt: f32,
}

impl<'a> Flows<'a> {
    /// What a discharge moves over a face, m³.
    pub fn volume(&self, q: f32) -> f64 {
        (q * COLUMN_SIZE * self.dt) as f64
    }

    /// The flow over a face, if any water moves over it.
    #[inline]
    pub fn over(&self, at: FaceRef) -> Option<Flow> {
        let (slot, index) = (at.slot as usize, at.index as usize);
        let flow = &self.cells.flow[slot];
        let volume = self.volume(flow.q[index]);
        if volume == 0.0 {
            return None;
        }
        let forward = volume > 0.0;
        let face = &self.cells.ground[slot].faces[index];
        let owner = SpanIndex {
            slot: at.slot,
            flat: face.a,
        };
        let (giver, across) = if forward {
            (owner, face.b)
        } else {
            (face.b, owner)
        };
        let falls = flow.flight[index]
            .filter(|&flight| flow.flights[flight as usize].from_owner == forward);
        Some(Flow {
            face: at,
            giver,
            taker: falls.map_or(Taker::Across(across), Taker::Air),
            volume: volume.abs(),
        })
    }

    /// Every flow over the faces round the cells of chunk `slot`.
    #[inline]
    pub fn round(&self, slot: usize, mut visit: impl FnMut(Flow)) {
        for inbound in &self.cells.ground[slot].inbound {
            if !self.stepped[inbound.face.slot as usize] {
                continue;
            }
            if let Some(flow) = self.over(inbound.face) {
                visit(flow);
            }
        }
        if self.stepped[slot] {
            self.own(slot, visit);
        }
    }

    /// Every flow over the faces chunk `slot` owns.
    #[inline]
    pub fn own(&self, slot: usize, mut visit: impl FnMut(Flow)) {
        for at in self.cells.faces(slot) {
            if let Some(flow) = self.over(at) {
                visit(flow);
            }
        }
    }

    /// What passes the map's edge from each boundary face of chunk `slot`: the
    /// cell it is of, and the volume, m³, positive outwards.
    pub fn past_edge(&self, slot: usize) -> impl Iterator<Item = (usize, f64)> + 'a {
        let flows = *self;
        let boundary = self.cells.ground[slot].boundary.iter();
        (boundary.zip(&self.cells.flow[slot].out))
            .filter(move |_| flows.stepped[slot])
            .map(move |(face, &q)| (face.cell as usize, flows.volume(q)))
            .filter(|&(_, volume)| volume != 0.0)
    }

    /// The flight a flow into the air takes.
    pub fn flight(&self, flow: &Flow, index: u32) -> &'a Flight {
        &self.cells.flow[flow.face.slot as usize].flights[index as usize]
    }
}

/// The share of the `given` m³ a face sends into the air that its flight has
/// room for where its fall lands.
pub(super) fn flown(flight: &Flight, given: f64) -> f64 {
    let left = (flight.room - flight.aloft).max(0.0);
    if given > left {
        left / given
    } else {
        1.0
    }
}
