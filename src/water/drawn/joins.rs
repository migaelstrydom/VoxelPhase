//! Where the drawn surface runs on from one cell into the next.

use crate::water::falling::falls;
use crate::water::field::{Axis, Face, Fall, WaterField};
use crate::water::geometry::SpanIndex;

use super::cell::{has_room, DRY};

/// Least flow between two cells, m²/s, whose water is one surface however
/// steeply it runs, unless the field has it fall: with less, a step the
/// water would fall down parts them.
const RUNS: f32 = 5.0e-3;

/// How far water may stand over the roof of the water beside it and be one
/// surface with it, m: that much the rock hides.
const OVER_ROOF: f64 = 0.2;

/// Whether the drawn surface runs on between the two cells of `face`, a face
/// of the chunk in `slot`: unless water falls from one into the other; one
/// stands well over the other's roof; or next to nothing runs between them,
/// down a step it would fall over.
pub(super) fn runs_on(field: &WaterField, slot: usize, face: &Face) -> bool {
    let cells = field.cells();
    let (a, b) = (
        SpanIndex {
            slot: slot as u32,
            flat: face.a,
        },
        face.b,
    );
    let open = |at| cells.depth(at) > DRY && has_room(cells, at);
    if !open(a) || !open(b) {
        return true;
    }
    // Which way the face looks, as an index into `ORTHOGONAL`; back is two on.
    let forward = match face.axis {
        Axis::X => 0,
        Axis::Z => 1,
    };
    let flies = |from: SpanIndex, direction: usize| {
        let fall = field.fall(from, direction);
        fall.is_some_and(Fall::flies)
    };
    if flies(a, forward) || flies(b, forward + 2) {
        return false;
    }
    let (la, lb) = (cells.surface(a), cells.surface(b));
    let (upper, lower, high, low) = if la >= lb {
        (a, b, la, lb)
    } else {
        (b, a, lb, la)
    };
    if high > cells.ceiling(lower) as f64 + OVER_ROOF {
        return false;
    }
    face.q.abs() >= RUNS || !falls(high, cells.bed(upper) as f64, low)
}
