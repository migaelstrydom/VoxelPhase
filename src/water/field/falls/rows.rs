//! Falls side by side, whose lips run on into each other: one curtain, evened
//! out along its length.

use nalgebra::Vector2;

use crate::water::falling::{along_edge, edge_ends};
use crate::water::field::cells::FieldCells;
use crate::water::geometry::{SpanGraph, SpanIndex, Step};

use super::fall::Fall;
use super::falls::Falls;

/// How many times each fall's velocity is evened out along its lip.
pub(super) const EVENINGS: usize = 2;

impl Falls {
    /// The fall whose lip runs on from `fall`'s at its end `end`, and which of
    /// that fall's ends meets it there (`beside`).
    pub(super) fn beside(
        &self,
        graph: &SpanGraph,
        cells: &FieldCells,
        fall: &Fall,
        end: usize,
    ) -> Option<(&Fall, usize)> {
        beside(graph, cells, fall, end, |from, direction| {
            self.get(from, direction)
        })
    }

    /// Even each fall's velocity out with those of the falls its lip runs
    /// on into: half its own, a quarter each of theirs, its own again where
    /// its lip ends. Jets side by side even out how thick they are and how
    /// high their tops stand as well, and how high they fill their holes
    /// at the mouth, which only ever comes up to the jets' beside: each
    /// hole's water is driven its own way, by the flow law or as a column
    /// run full, and drawn each at its own height a row of them is a row of
    /// teeth. None sinks below its `floors`, the floor of its hole: round a
    /// corner, a jet's neighbour may come out of a hole a metre lower. A
    /// spent fall's water is already in the air, and keeps what it left
    /// with; and one kept on for a moment (`GRACE`) was evened out when last
    /// it was found, and would sink a little further each step.
    pub(super) fn even_out(&mut self, graph: &SpanGraph, cells: &FieldCells, floors: &[Vec<f32>]) {
        let evened: Vec<Vec<(Vector2<f32>, [f32; 3])>> = self
            .chunks
            .iter()
            .map(|list| {
                list.iter()
                    .map(|fall| {
                        let shape = |fall: &Fall| [fall.lip.y, fall.depth, fall.roof()];
                        let own = (fall.velocity, shape(fall));
                        if fall.spent.is_some() || fall.lapsed > 0.0 {
                            return own;
                        }
                        let beside = |end: usize| match self.beside(graph, cells, fall, end) {
                            Some((other, _)) if fall.driven && other.driven => {
                                (other.velocity, shape(other))
                            }
                            Some((other, _)) => (other.velocity, own.1),
                            None => own,
                        };
                        let (a, b) = (beside(0), beside(1));
                        (
                            0.5 * own.0 + 0.25 * (a.0 + b.0),
                            std::array::from_fn(|i| 0.5 * own.1[i] + 0.25 * (a.1[i] + b.1[i])),
                        )
                    })
                    .collect()
            })
            .collect();
        for ((list, evened), floors) in self.chunks.iter_mut().zip(evened).zip(floors) {
            for ((fall, (velocity, [top, depth, roof])), floor) in
                list.iter_mut().zip(evened).zip(floors)
            {
                // The top of its body at the mouth comes up to its
                // neighbours', and never down from the roof of its own hole.
                let roof = roof.max(fall.roof());
                let top = top.max(floor + depth);
                fall.velocity = velocity;
                fall.lip.y = top;
                fall.depth = depth;
                fall.opening = depth + 2.0 * (roof - top).max(0.0);
            }
        }
    }
}

/// The fall whose lip runs on from `fall`'s at its end `end` (`edge_ends`),
/// and which of that fall's ends meets it there: the two are one curtain.
/// None where the fall ends, and where more lips meet at that corner than two
/// falls can share. A pouring fall and a spent one are not one curtain: the
/// spent one is on its way down. Nor are a jet that flies and one drowned at
/// its hole's mouth. `get` finds the fall from a cell over its edge in a
/// direction.
pub fn beside<'a>(
    graph: &SpanGraph,
    cells: &FieldCells,
    fall: &Fall,
    end: usize,
    get: impl Fn(SpanIndex, usize) -> Option<&'a Fall>,
) -> Option<(&'a Fall, usize)> {
    let (other, meets) = next_round(graph, cells, fall, end, &get)?;
    let (back, _) = next_round(graph, cells, other, meets, &get)?;
    let mutual = back.from == fall.from && back.direction == fall.direction;
    let alike = other.spent.is_some() == fall.spent.is_some() && other.drowned == fall.drowned;
    (mutual && alike).then_some((other, meets))
}

/// The fall `fall`'s lip would run on into at its end `end`, and that
/// fall's end there, whether or not that fall would run on into this
/// one: straight on, where the water beside it goes over the same way;
/// else round an outer corner, where its own water goes over the edge
/// beside this one; else round an inner corner, where the water across
/// the corner falls into the same column.
fn next_round<'a>(
    graph: &SpanGraph,
    cells: &FieldCells,
    fall: &Fall,
    end: usize,
    get: &impl Fn(SpanIndex, usize) -> Option<&'a Fall>,
) -> Option<(&'a Fall, usize)> {
    let step = fall.step();
    let along = along_edge(step, edge_ends(step)[end]);
    let back = Step {
        di: -along.di,
        dk: -along.dk,
    };
    let own = cells.span(fall.from);
    for beside in graph.joined(own, along) {
        let cell = cells.index(graph, beside.span.column, beside.span.ordinal);
        if let Some(next) = cell.and_then(|c| get(c, fall.direction as usize)) {
            return Some((next, end_towards(step, back)));
        }
    }
    if let Some(next) = get(fall.from, along.direction()) {
        return Some((next, end_towards(along, step)));
    }
    let across = own.column.offset(step.di + along.di, step.dk + along.dk);
    if !graph.contains_column(across) {
        return None;
    }
    let inward = Step {
        di: -step.di,
        dk: -step.dk,
    };
    (0..graph.spans(across).len())
        .filter_map(|ordinal| cells.index(graph, across, ordinal as u8))
        .find_map(|cell| get(cell, back.direction()))
        .map(|next| (next, end_towards(back, inward)))
}

/// Which end (`edge_ends`) of the edge across `step` lies towards `along`.
fn end_towards(step: Step, along: Step) -> usize {
    edge_ends(step)
        .iter()
        .position(|&sides| along_edge(step, sides) == along)
        .expect("an edge has an end each way along it")
}
