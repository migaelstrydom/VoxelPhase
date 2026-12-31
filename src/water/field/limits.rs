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
use super::faces::FaceRef;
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
///
/// Most chunks need none worked out: in deep water no cell is asked for what
/// it holds, and under open sky every cell has room.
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
    /// Per chunk: whether every cell can give all it is asked for, and
    /// whether every cell has room for all it is offered. Its shares are then
    /// not worked out.
    gives_all: Vec<bool>,
    takes_all: Vec<bool>,
    /// Per stepped chunk: the most any of its own faces carries, m²/s.
    fastest: Vec<f32>,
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
        self.gives_all.resize(cells.len(), false);
        self.takes_all.clear();
        (self.takes_all).extend(cells.ground.iter().map(|ground| !ground.roofed));
        self.fastest.resize(cells.len(), 0.0);
    }

    /// Fit the shares to what `flows` ask of the cells of the chunks
    /// `touched` and offer them.
    pub fn fit(&mut self, flows: Flows, touched: &[usize]) {
        let cells = flows.cells;
        self.find_deep(&flows, touched);
        for &slot in touched {
            if self.gives_all[slot] {
                continue;
            }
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
        self.hold_back_falls(&flows, touched);
        let mut leaning = false;
        for &slot in touched {
            if self.takes_all[slot] {
                continue;
            }
            let mut offered = std::mem::take(&mut self.offered[slot]);
            offered.fill(0.0);
            flows.round(slot, |flow| {
                if let Taker::Across(taker) = flow.taker {
                    if taker.slot as usize == slot {
                        offered[taker.flat as usize] += flow.volume * self.give(flow.giver);
                    }
                }
            });
            for (cell, volume) in flows.past_edge(slot).filter(|&(_, volume)| volume < 0.0) {
                offered[cell] -= volume;
            }
            self.offered[slot] = offered;
            leaning |= self.fit_takes(cells, slot, false);
        }
        if leaning {
            self.refit(flows, touched);
        }
    }

    /// Find the chunks whose every cell holds more than its faces could ask
    /// of it, each carrying as much as the fastest face round the chunk. One
    /// under a roof is never left out: what its cells pass on is room for
    /// what they take.
    fn find_deep(&mut self, flows: &Flows, touched: &[usize]) {
        let cells = flows.cells;
        for &slot in touched {
            let flow = &cells.flow[slot];
            self.fastest[slot] = if flows.stepped[slot] {
                (flow.q.iter().chain(&flow.out)).fold(0.0, |most, q| q.abs().max(most))
            } else {
                0.0
            };
        }
        let width = cells.width().max(1) as usize;
        for &slot in touched {
            let ground = &cells.ground[slot];
            self.gives_all[slot] = !ground.roofed && {
                let behind = [
                    (slot % width > 0).then(|| slot - 1),
                    slot.checked_sub(width),
                ];
                let fastest = (behind.into_iter().flatten())
                    .filter(|&owner| flows.stepped[owner])
                    .map(|owner| self.fastest[owner])
                    .fold(self.fastest[slot], f32::max);
                // A little over, for what the sum of them rounds to.
                let asked = 1.001 * flows.volume(fastest) * ground.crowd as f64;
                let depths = &cells.water[slot].depth;
                asked == 0.0 || depths.iter().all(|&depth| depth * CELL_AREA > asked)
            };
        }
    }

    /// Note the chunks whose water a fall has no room to bring down.
    fn hold_back_falls(&mut self, flows: &Flows, touched: &[usize]) {
        for &slot in touched.iter().filter(|&&slot| flows.stepped[slot]) {
            for flight in &flows.cells.flow[slot].flights {
                let at = FaceRef {
                    slot: slot as u32,
                    index: flight.face,
                };
                let Some(flow) = flows.over(at) else {
                    continue;
                };
                if let Taker::Air(_) = flow.taker {
                    let given = flow.volume * self.give(flow.giver);
                    if given * (1.0 - flown(flight, given)) > CUT_VOLUME {
                        self.cut.push(flow.giver.slot as usize);
                    }
                }
            }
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
                // Only a cell under a roof counts on what it passes on.
                let counts = |s: &usize| touched.binary_search(s).is_ok() && !self.takes_all[*s];
                round.extend(beside.into_iter().flatten().filter(counts));
            }
            round.sort_unstable();
            round.dedup();
            for &slot in &round {
                let mut demand = std::mem::take(&mut self.demand[slot]);
                demand.fill(0.0);
                flows.round(slot, |flow| {
                    if flow.giver.slot as usize != slot {
                        return;
                    }
                    let taken = match flow.taker {
                        Taker::Across(taker) => self.take(taker),
                        Taker::Air(flight) => {
                            let given = flow.volume * self.give(flow.giver);
                            flown(flows.flight(&flow, flight), given)
                        }
                    };
                    demand[flow.giver.flat as usize] += flow.volume * taken;
                });
                for (cell, volume) in flows.past_edge(slot).filter(|&(_, volume)| volume > 0.0) {
                    demand[cell] += volume;
                }
                self.demand[slot] = demand;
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
        let give = self.give(flow.giver);
        match flow.taker {
            Taker::Across(taker) => flow.volume * (give * self.take(taker)),
            Taker::Air(flight) => {
                let given = flow.volume * give;
                given * flown(flows.flight(flow, flight), given)
            }
        }
    }

    /// The share that moves of what passes the map's edge from a cell of chunk
    /// `slot`, or, `inwards`, into it.
    pub fn past_edge(&self, slot: usize, cell: usize, inwards: bool) -> f64 {
        let at = SpanIndex {
            slot: slot as u32,
            flat: cell as u32,
        };
        if inwards {
            self.take(at)
        } else {
            self.give(at)
        }
    }

    /// The share of what it is asked for that a cell can give.
    #[inline]
    fn give(&self, at: SpanIndex) -> f64 {
        let slot = at.slot as usize;
        if self.gives_all[slot] {
            1.0
        } else {
            self.give[slot][at.flat as usize]
        }
    }

    /// The share of what it is offered that a cell has room for.
    #[inline]
    fn take(&self, at: SpanIndex) -> f64 {
        let slot = at.slot as usize;
        if self.takes_all[slot] {
            1.0
        } else {
            self.take[slot][at.flat as usize]
        }
    }
}
