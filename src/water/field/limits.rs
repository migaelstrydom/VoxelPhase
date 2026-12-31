//! What holds a substep's flows back: no cell gives more water than it holds,
//! and none takes more than it has room for under its ceiling. Water does not
//! flow under pressure: a full cave stays full and no fuller.
//!
//! ```text
//!   demand   what a cell is asked for   ──▶ give   the share it can give
//!   offered  what givers can give it    ──▶ take   the share it has room for
//!   a flow moves   volume · give of its giver · take of its taker
//! ```
//!
//! A full cell has room only for what it passes on, and what it passes on is
//! cut where the cell beyond is full too, or where it falls with no room to
//! land (`Flight::room`), so the shares are fitted again wherever one was cut,
//! each time against what the cells beyond were last found to take.

use crate::water::geometry::SpanIndex;

use super::cells::{FieldCells, CELL_AREA};
use super::flows::{flown, Flow, Flows, Taker};

/// The most times a substep fits the cells' inflows again after cutting
/// one. Each carries the cut one cell further back along a run of full
/// cells.
const REFITS: usize = 16;

/// The least cut worth fitting again for, m³, and the least a cell must be
/// passing on to count on it for room: a centimetre's depth over a cell.
/// Water held at rest against a full cave is cut by less every substep. A
/// cell left that much over its roof has that much less room the next.
pub(super) const CUT_VOLUME: f64 = 0.01 * CELL_AREA;

/// The shares of every cell's flows that move, by chunk and then by cell.
#[derive(Debug, Default)]
pub(super) struct Limits {
    /// Volume asked of the cell this substep, m³.
    demand: Vec<Vec<f64>>,
    /// Volume offered to the cell this substep, as the givers can give it, m³.
    offered: Vec<Vec<f64>>,
    /// The share of its asked outflow the cell can give.
    give: Vec<Vec<f64>>,
    /// The share of its offered inflow it has room for.
    take: Vec<Vec<f64>>,
    /// The chunks with a cell whose share of its inflow was just cut, or
    /// whose water was held back from falling.
    cut: Vec<usize>,
    /// The chunks whose cells' shares are being fitted again.
    round: Vec<usize>,
}

impl Limits {
    /// Make room for the shares of the chunks `touched`.
    pub fn lay_out(&mut self, cells: &FieldCells, touched: &[usize]) {
        for buffer in [
            &mut self.demand,
            &mut self.offered,
            &mut self.give,
            &mut self.take,
        ] {
            buffer.resize_with(cells.len(), Vec::new);
            for &slot in touched {
                buffer[slot].resize(cells.ground[slot].len(), 0.0);
            }
        }
    }

    /// Fit the shares to what `flows` ask of the cells of the chunks
    /// `touched` and offer them.
    pub fn fit(&mut self, flows: Flows, touched: &[usize]) {
        let cells = flows.cells;
        for &slot in touched {
            let demand = &mut self.demand[slot];
            demand.fill(0.0);
            flows.round(slot, |flow| {
                if flow.giver.slot as usize == slot {
                    demand[flow.giver.flat as usize] += flow.volume;
                }
            });
            for (cell, volume) in flows.past_edge(slot).filter(|&(_, volume)| volume > 0.0) {
                demand[cell] += volume;
            }
            let held = &cells.water[slot].depth;
            for ((give, &asked), depth) in self.give[slot].iter_mut().zip(&*demand).zip(held) {
                let held = depth * CELL_AREA;
                *give = if asked > held { held / asked } else { 1.0 };
            }
        }
        self.cut.clear();
        for &slot in touched {
            let offered = &mut self.offered[slot];
            let (give, cut) = (&self.give, &mut self.cut);
            offered.fill(0.0);
            flows.round(slot, |flow| {
                let given = flow.volume * share(give, flow.giver);
                match flow.taker {
                    Taker::Across(taker) if taker.slot as usize == slot => {
                        offered[taker.flat as usize] += given;
                    }
                    Taker::Air(flight) if flow.giver.slot as usize == slot => {
                        let flight = flows.flight(&flow, flight);
                        if given * (1.0 - flown(flight, given)) > CUT_VOLUME {
                            cut.push(slot);
                        }
                    }
                    Taker::Across(_) | Taker::Air(_) => {}
                }
            });
            for (cell, volume) in flows.past_edge(slot).filter(|&(_, volume)| volume < 0.0) {
                offered[cell] -= volume;
            }
        }
        let mut leaning = false;
        for &slot in touched {
            leaning |= self.fit_takes(cells, slot, false);
        }
        if leaning {
            self.refit(flows, touched);
        }
    }

    /// Fit the share of its offered inflow each cell of chunk `slot` takes to
    /// the room it has under its ceiling, counting what `demand` says it
    /// passes on, and note the chunk in `cut` if a share fell by `CUT_VOLUME`
    /// or more. `again` fits them no higher than they were last fitted.
    /// Returns whether any cell has room for its inflow only by passing on
    /// that much.
    fn fit_takes(&mut self, cells: &FieldCells, slot: usize, again: bool) -> bool {
        let (ground, depth) = (&cells.ground[slot], &cells.water[slot].depth);
        let (mut leaning, mut cut) = (false, false);
        for (i, take) in self.take[slot].iter_mut().enumerate() {
            let offered = self.offered[slot][i];
            let empty = (ground.headroom(i) - depth[i]) * CELL_AREA;
            if offered <= empty {
                if !again {
                    *take = 1.0;
                }
                continue;
            }
            let passed = self.demand[slot][i] * self.give[slot][i];
            let had = if again { *take } else { 1.0 };
            let fits = if offered > empty + passed {
                ((empty + passed) / offered).max(0.0)
            } else {
                1.0
            };
            leaning |= passed > CUT_VOLUME;
            cut |= (had - fits) * offered > CUT_VOLUME;
            *take = fits.min(had);
        }
        if cut {
            self.cut.push(slot);
        }
        leaning
    }

    /// Fit again the shares of the cells that give to those just cut, by
    /// what they pass on now, until no share falls. Only the chunks round a
    /// cut are looked at: a cell that gives to one in a cut chunk is in that
    /// chunk or one of the four beside it.
    fn refit(&mut self, flows: Flows, touched: &[usize]) {
        let cells = flows.cells;
        let width = cells.width().max(1) as usize;
        let mut round = std::mem::take(&mut self.round);
        for _ in 0..REFITS {
            if self.cut.is_empty() {
                break;
            }
            round.clear();
            for slot in self.cut.drain(..) {
                let x = slot % width;
                let beside = [
                    Some(slot),
                    (x > 0).then(|| slot - 1),
                    (x + 1 < width).then_some(slot + 1),
                    slot.checked_sub(width),
                    Some(slot + width),
                ];
                let is_touched = |s: &usize| touched.binary_search(s).is_ok();
                round.extend(beside.into_iter().flatten().filter(is_touched));
            }
            round.sort_unstable();
            round.dedup();
            for &slot in &round {
                let demand = &mut self.demand[slot];
                let (give, take) = (&self.give[slot], &self.take);
                demand.fill(0.0);
                flows.round(slot, |flow| {
                    if flow.giver.slot as usize != slot {
                        return;
                    }
                    let giver = flow.giver.flat as usize;
                    let taken = match flow.taker {
                        Taker::Across(taker) => share(take, taker),
                        Taker::Air(flight) => {
                            flown(flows.flight(&flow, flight), flow.volume * give[giver])
                        }
                    };
                    demand[giver] += flow.volume * taken;
                });
                for (cell, volume) in flows.past_edge(slot).filter(|&(_, volume)| volume > 0.0) {
                    demand[cell] += volume;
                }
            }
            for &slot in &round {
                self.fit_takes(cells, slot, true);
            }
        }
        self.round = round;
    }

    /// How much of a flow moves, m³.
    #[inline]
    pub fn moved(&self, flows: &Flows, flow: &Flow) -> f64 {
        let give = share(&self.give, flow.giver);
        match flow.taker {
            Taker::Across(taker) => flow.volume * (give * share(&self.take, taker)),
            Taker::Air(flight) => {
                let given = flow.volume * give;
                given * flown(flows.flight(flow, flight), given)
            }
        }
    }

    /// The share that moves of what passes the map's edge from a cell of chunk
    /// `slot`, or, `inwards`, into it.
    pub fn past_edge(&self, slot: usize, cell: usize, inwards: bool) -> f64 {
        let shares = if inwards { &self.take } else { &self.give };
        shares[slot][cell]
    }
}

fn share(shares: &[Vec<f64>], at: SpanIndex) -> f64 {
    shares[at.slot as usize][at.flat as usize]
}
