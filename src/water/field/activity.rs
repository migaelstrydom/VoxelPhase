//! Which chunks the solver steps. Water that has stopped moving sleeps, and
//! wakes once it has risen or sunk from where it went to sleep, whatever
//! brought that about.
//!
//! A chunk asleep runs only the faces it shares with a chunk awake, so the
//! cells along that border keep level with the water beside them while the
//! rest stay as they are. No other face of it carries anything, but where a
//! conduit runs on into it from a chunk awake. That ends in it, being too
//! short to pass it by, and so moves its level.
//!
//! The open sea has a rule of its own, by which it sleeps sooner, and holds its
//! level asleep (`open_sea`).

use super::cells::FieldCells;
use super::open_sea;

/// Fastest a face may carry water in or round a chunk that counts as calm,
/// m²/s: at a metre's depth, a millimetre a second.
pub(super) const CALM_DISCHARGE: f32 = 1.0e-3;

/// Seconds a chunk stays calm before it sleeps.
const SLEEP_AFTER: f32 = 2.0;

/// How far the water in any cell of a sleeping chunk may rise or sink before
/// it wakes, m: more than what a calm chunk's last ripples come to, or it
/// would sleep and wake without end, and less than can be seen.
const WAKE_DRIFT: f64 = 2.0e-3;

/// Whether the solver steps a chunk.
#[derive(Debug, Clone, Default)]
pub struct Activity {
    pub awake: bool,
    /// Seconds the chunk has been calm, towards sleeping.
    calm_for: f32,
    /// How deep each of its cells stood as it went to sleep, m.
    slept_at: Vec<f64>,
    /// Whether the open sea in it holds its level, asleep.
    pub holds_sea: bool,
}

impl Activity {
    /// A chunk asleep, its cells `depth` m deep.
    pub fn asleep(depth: &[f64]) -> Self {
        Self {
            awake: false,
            calm_for: 0.0,
            slept_at: depth.to_vec(),
            holds_sea: false,
        }
    }

    pub fn wake(&mut self) {
        self.awake = true;
        self.calm_for = 0.0;
        self.holds_sea = false;
    }

    /// Whether a chunk asleep has water, now `depth` m deep, that has risen or
    /// sunk enough to wake it.
    fn has_drifted(&self, depth: &[f64]) -> bool {
        let mut cells = self.slept_at.iter().zip(depth);
        cells.any(|(slept, now)| (now - slept).abs() > WAKE_DRIFT)
    }
}

/// Wake the chunks whose water has drifted while they slept, and put to sleep
/// those that have been calm for long enough. Returns the volume let out to
/// the sea where it was laid at its level, m³.
pub(super) fn settle(cells: &mut FieldCells, dt: f32) -> f64 {
    let (mut slept, mut sunk) = (Vec::new(), 0.0);
    for slot in 0..cells.len() {
        let activity = &cells.activity[slot];
        if !activity.awake {
            let roused = activity.holds_sea && open_sea::is_roused(cells, slot);
            if roused || activity.has_drifted(&cells.water[slot].depth) {
                cells.wake(slot);
            }
            continue;
        }
        let holds_sea = open_sea::is_calm(cells, slot);
        let calm = holds_sea || is_calm(cells, slot);
        let calm_for = if calm { activity.calm_for + dt } else { 0.0 };
        cells.activity[slot].calm_for = calm_for;
        if calm_for >= SLEEP_AFTER {
            slept.push((slot, holds_sea));
        }
    }
    for &(slot, holds_sea) in &slept {
        if holds_sea {
            sunk += open_sea::lay(cells, slot);
        }
        cells.activity[slot] = Activity {
            holds_sea,
            ..Activity::asleep(&cells.water[slot].depth)
        };
    }
    for (slot, _) in slept {
        still(cells, slot);
    }
    sunk
}

/// Whether nothing runs faster than `CALM_DISCHARGE` over the faces round
/// chunk `slot`, or over the map's edge there.
fn is_calm(cells: &FieldCells, slot: usize) -> bool {
    let calm = |q: f32| q.abs() < CALM_DISCHARGE;
    cells.faces_round(slot).all(|at| calm(cells.q(at)))
        && cells.flow[slot].out.iter().all(|&out| calm(out))
}

/// Stop the water of a chunk gone to sleep, on every face but those that run
/// on.
fn still(cells: &mut FieldCells, slot: usize) {
    let quiet: Vec<_> = (cells.faces_round(slot))
        .filter(|&at| !cells.runs(at))
        .collect();
    for at in quiet {
        *cells.q_mut(at) = 0.0;
    }
    cells.flow[slot].out.fill(0.0);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::water::field::testing::{chunks_of, open, roofed, run, RIM};
    use crate::water::geometry::{Column, SpanIndex, CHUNK_COLUMNS};

    /// Columns along x over three chunks.
    const LENGTH: i32 = 3 * CHUNK_COLUMNS;

    /// Whether column (i, k) is on the rim of three chunks in a row.
    fn on_rim(i: i32, k: i32) -> bool {
        i == 0 || k == 0 || i == LENGTH - 1 || k == CHUNK_COLUMNS - 1
    }

    fn all_asleep(cells: &FieldCells) -> bool {
        cells.awake_slots().next().is_none()
    }

    /// Nothing stands on a face that does not run.
    fn assert_still_where_asleep(cells: &FieldCells) {
        for at in (0..cells.len()).flat_map(|slot| cells.faces(slot)) {
            assert!(cells.runs(at) || cells.q(at) == 0.0, "{at:?}");
        }
    }

    #[test]
    fn sleeping_water_sinks_with_its_neighbour_whichever_end_is_drained() {
        for drained in [0, 2] {
            let (_, mut cells) = chunks_of(3, 1, None, |i, k| {
                vec![open(if on_rim(i, k) { RIM } else { 0.0 })]
            });
            for slot in 0..3 {
                for flat in 0..cells.ground[slot].len() {
                    if cells.ground[slot].bed[flat] < RIM {
                        cells.water[slot].depth[flat] = 1.0;
                    }
                }
            }
            run(&mut cells, 3.0, |_, _| {});
            assert!(all_asleep(&cells), "still water sleeps");
            // Three tenths of a millimetre a second, for 100 s.
            let woke = run(&mut cells, 100.0, |cells, dt| {
                for depth in &mut cells.water[drained].depth {
                    *depth = (*depth - 0.3e-3 * dt as f64).max(0.0);
                }
            })
            .woke;
            let levels = (cells.water.iter().flat_map(|water| &water.depth))
                .copied()
                .filter(|&depth| depth > 0.0);
            let (low, high) = levels.fold((f64::INFINITY, 0.0f64), |(low, high), level| {
                (low.min(level), high.max(level))
            });
            assert!(high < 0.995, "the water has sunk, to {high}");
            assert!(
                high - low < 3.0 * WAKE_DRIFT,
                "drained at {drained}, it stands from {low} to {high} m"
            );
            assert!(
                woke.iter().all(|&times| times <= 12),
                "each woke about as often as it sank by the bar, {woke:?}"
            );
            assert_still_where_asleep(&cells);
        }
    }

    /// The cells that are not up on high ground.
    fn low_cells(cells: &FieldCells) -> Vec<SpanIndex> {
        let every = (0..cells.len()).flat_map(|slot| {
            (0..cells.ground[slot].len()).map(move |flat| SpanIndex {
                slot: slot as u32,
                flat: flat as u32,
            })
        });
        every.filter(|&at| cells.bed(at) < RIM).collect()
    }

    #[test]
    fn a_tunnel_carries_water_into_a_chunk_asleep_and_wakes_it() {
        // Two ponds a metre deep either side of a hill over the border of the
        // first two chunks, joined by a tunnel full of water.
        let hill = |i: i32| (CHUNK_COLUMNS - 6..CHUNK_COLUMNS + 6).contains(&i);
        let (graph, mut cells) = chunks_of(3, 1, None, |i, k| {
            if !on_rim(i, k) && hill(i) && k == 5 {
                vec![roofed(0.0, 0.5), open(RIM)]
            } else {
                vec![open(if on_rim(i, k) || hill(i) { RIM } else { 0.0 })]
            }
        });
        for at in low_cells(&cells) {
            *cells.depth_mut(at) = cells.room(at).min(1.0);
        }
        run(&mut cells, 3.0, |_, _| {});
        assert!(all_asleep(&cells), "still water sleeps");
        for at in low_cells(&cells) {
            if at.slot == 0 && cells.ceiling(at).is_infinite() {
                *cells.depth_mut(at) += 0.3;
            }
        }
        let held = cells.volume();
        let woke = run(&mut cells, 2.0, |_, _| {}).woke;
        assert!(woke[1] > 0 && !cells.conduits.is_empty(), "{woke:?}");
        run(&mut cells, 200.0, |_, _| {});
        let level = |i: i32| {
            let at = cells.index(&graph, Column::new(i, 5), 0).unwrap();
            cells.surface(at)
        };
        let (near, far) = (level(5), level(LENGTH - 6));
        assert!(
            (near - far).abs() < 3.0 * WAKE_DRIFT,
            "the ponds have levelled out, {near} and {far} m"
        );
        assert!((cells.volume() - held).abs() < 1.0e-9 * held);
        assert_still_where_asleep(&cells);
    }
}
