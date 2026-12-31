//! Which chunks the solver steps: water that has stopped moving sleeps, and
//! any flow into it, an edit or a source wakes it again.

use super::cells::FieldCells;
use super::faces::{face_owners, Face};

/// Fastest a face may carry water in a chunk that counts as calm, m²/s: at a
/// metre's depth, a millimetre a second.
pub(super) const CALM_DISCHARGE: f32 = 1.0e-3;

/// Seconds a chunk stays calm before it sleeps.
const SLEEP_AFTER: f32 = 2.0;

/// Count calm time for every awake chunk, and put to sleep those calm for
/// long enough. Returns the number of chunks still awake.
pub fn settle(cells: &mut FieldCells, dt: f32) -> usize {
    let mut awake = 0;
    let mut slept = Vec::new();
    for (slot, chunk) in cells.chunks.iter_mut().enumerate() {
        if !chunk.awake {
            continue;
        }
        let fastest = chunk
            .faces
            .iter()
            .map(|f| f.q.abs())
            .chain(chunk.boundary.iter().map(|f| f.q.abs()))
            .fold(0.0f32, f32::max);
        if fastest < CALM_DISCHARGE {
            chunk.calm_for += dt;
        } else {
            chunk.calm_for = 0.0;
        }
        if chunk.calm_for >= SLEEP_AFTER {
            chunk.awake = false;
            chunk.faces.iter_mut().for_each(|f| f.q = 0.0);
            chunk.boundary.iter_mut().for_each(|f| f.q = 0.0);
            slept.push(slot);
        } else {
            awake += 1;
        }
    }
    // Nothing steps a face between two chunks asleep, so it carries nothing.
    for slot in slept {
        for owner in face_owners(cells.chunks[slot].coord) {
            let Some(owner) = cells.slot_of(owner) else {
                continue;
            };
            if cells.chunks[owner].awake {
                continue;
            }
            let into = |face: &&mut Face| face.b.slot as usize == slot;
            for face in cells.chunks[owner].faces.iter_mut().filter(into) {
                face.q = 0.0;
            }
        }
    }
    awake
}
