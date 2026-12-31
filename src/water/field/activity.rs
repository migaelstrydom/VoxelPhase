//! Which chunks the solver steps: water that has stopped moving sleeps, and
//! any flow into it, an edit or a source wakes it again.

use super::cells::FieldCells;

/// Fastest a face may carry water in a chunk that counts as calm, m²/s: at a
/// metre's depth, a millimetre a second.
pub(super) const CALM_DISCHARGE: f32 = 1.0e-3;

/// Seconds a chunk stays calm before it sleeps.
const SLEEP_AFTER: f32 = 2.0;

/// Whether the solver steps a chunk.
#[derive(Debug, Clone, Copy, Default)]
pub struct Activity {
    pub awake: bool,
    /// Seconds the chunk has been calm, towards sleeping.
    calm_for: f32,
}

impl Activity {
    pub fn wake(&mut self) {
        *self = Self {
            awake: true,
            calm_for: 0.0,
        };
    }
}

/// Count calm time for every awake chunk, and put to sleep those calm for
/// long enough. Returns the number of chunks still awake.
pub(super) fn settle(cells: &mut FieldCells, dt: f32) -> usize {
    let mut awake = 0;
    let mut slept = Vec::new();
    for (slot, activity) in cells.activity.iter_mut().enumerate() {
        if !activity.awake {
            continue;
        }
        let flow = &mut cells.flow[slot];
        let fastest = (flow.q.iter().chain(&flow.out))
            .map(|q| q.abs())
            .fold(0.0f32, f32::max);
        if fastest < CALM_DISCHARGE {
            activity.calm_for += dt;
        } else {
            activity.calm_for = 0.0;
        }
        if activity.calm_for >= SLEEP_AFTER {
            activity.awake = false;
            flow.q.fill(0.0);
            flow.out.fill(0.0);
            slept.push(slot);
        } else {
            awake += 1;
        }
    }
    // Nothing steps a face between two chunks asleep, so it carries nothing.
    for slot in slept {
        for inbound in &cells.ground[slot].inbound {
            let (owner, index) = (inbound.face.slot as usize, inbound.face.index as usize);
            if !cells.activity[owner].awake {
                cells.flow[owner].q[index] = 0.0;
            }
        }
    }
    awake
}
