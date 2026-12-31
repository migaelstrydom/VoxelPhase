//! Falls that fly at each other across the gap they fall into.

use nalgebra::{Point3, Vector2};

use crate::water::field::cells::FieldCells;
use crate::water::geometry::{SpanGraph, SpanIndex, Step};

use super::arc::follow;
use super::edge::Edge;
use super::fall::Fall;
use super::falls::Falls;

/// Most columns out across the gap it falls into that a fall looks for one
/// flying back at it (`Falls::meet`).
const MEET_REACH: i32 = 16;

impl Falls {
    /// Bring together the falls that fly at each other across a gap, as
    /// water pouring into a hole off all its sides does, or into a ditch
    /// off both its banks. Two such streams meet in the air and come down
    /// together from there, neither carried on past the other: each is
    /// slowed to come down no further out than where they meet, a point
    /// across the gap that splits it as their level momenta do. Flown on
    /// through each other, they would cross and land beyond the far side:
    /// out under its roof, where the gap is a hole down into a cave.
    pub(super) fn meet(&mut self, graph: &SpanGraph, cells: &FieldCells) {
        // How far out along its edge's facing a fall meets the world, and
        // its arc flown free comes down; and the level momentum it carries
        // out that way per metre of its lip.
        let out = |fall: &Fall, to: Point3<f32>| {
            Vector2::new(to.x - fall.lip.x, to.z - fall.lip.z)
                .dot(&fall.face())
                .max(0.0)
        };
        let thrust = |fall: &Fall| fall.pour * fall.velocity.dot(&fall.face()).max(0.0);
        let mut slowed = Vec::new();
        for (slot, (list, edges)) in self.chunks.iter().zip(&self.edges).enumerate() {
            for (index, (fall, edge)) in list.iter().zip(edges).enumerate() {
                let Edge::Face { below, .. } = *edge else {
                    continue;
                };
                if !fall.flies() {
                    continue;
                }
                let Some(other) = self.facing(graph, cells, fall, below) else {
                    continue;
                };
                let across = other.lip - fall.lip;
                let gap = Vector2::new(across.x, across.z).dot(&fall.face());
                let (own, theirs) = (out(fall, fall.landing), out(other, other.landing));
                if gap <= 0.0 || own + theirs <= gap {
                    continue;
                }
                let (push, against) = (thrust(fall), thrust(other));
                let share = if push + against > 0.0 {
                    push / (push + against)
                } else {
                    0.5
                };
                let meets = (share * gap).clamp(gap - theirs, own);
                let free = out(fall, fall.foot);
                if meets < own && free > 0.0 {
                    slowed.push((slot, index, meets / free));
                }
            }
        }
        for (slot, index, by) in slowed {
            let edge = self.edges[slot][index];
            let fall = &mut self.chunks[slot][index];
            fall.velocity *= by;
            follow(graph, cells, fall, &edge);
        }
    }

    /// The fall that flies back at `fall` across the gap it falls into,
    /// `below` being the cell across its edge: the nearest along its row
    /// going over the opposite edge of its cell, out to `MEET_REACH`
    /// columns.
    fn facing(
        &self,
        graph: &SpanGraph,
        cells: &FieldCells,
        fall: &Fall,
        below: SpanIndex,
    ) -> Option<&Fall> {
        let step = fall.step();
        let back = Step {
            di: -step.di,
            dk: -step.dk,
        }
        .direction();
        let start = cells.span(below).column;
        for n in 1..=MEET_REACH {
            let column = start.offset(step.di * n, step.dk * n);
            if !graph.contains_column(column) {
                return None;
            }
            let found = (0..graph.spans(column).len())
                .filter_map(|ordinal| cells.index(graph, column, ordinal as u8))
                .find_map(|cell| self.get(cell, back).filter(|other| other.flies()));
            if found.is_some() {
                return found;
            }
        }
        None
    }
}
