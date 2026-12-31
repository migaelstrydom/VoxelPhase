//! Where the drawn surface runs on from one cell into the next.

use crate::water::falling::falls;
use crate::water::field::{Axis, FaceRef, Fall, WaterField};
use crate::water::geometry::SpanIndex;

use super::cell::{has_room, DRY};

/// Least flow between two cells, m²/s, whose water is one surface however
/// steeply it runs, unless the field has it fall: with less, a step the
/// water would fall down parts them.
const RUNS: f32 = 5.0e-3;

/// How far water may stand over the roof of the water beside it and be one
/// surface with it, m: that much the rock hides.
const OVER_ROOF: f64 = 0.2;

/// Whether the drawn surface runs on between the two cells of a face: it does
/// unless water falls from one into the other, one stands well over the
/// other's roof, or next to nothing runs between them, down a step it would
/// fall over.
pub(super) fn runs_on(field: &WaterField, face: FaceRef) -> bool {
    let cells = field.cells();
    let (a, b) = (cells.owner(face), cells.face(face).b);
    let open = |at| cells.depth(at) > DRY && has_room(cells, at);
    if !open(a) || !open(b) {
        return true;
    }
    // Which way the face looks, as an index into `ORTHOGONAL`; back is two on.
    let forward = match cells.face(face).axis {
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
    cells.q(face).abs() >= RUNS || !falls(high, cells.bed(upper) as f64, low)
}
