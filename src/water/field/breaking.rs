//! Breaking: water standing steeper than water can stand falls in on itself.
//!
//! The flow law turns the slope of a surface into speed and loses none of
//! its energy on the way: a wave run up a wall comes back as high as it
//! went, and a heap thrown up where a torrent lands sheds itself as a wave.
//! Real water that steep breaks. Where the surface steps more than
//! `STEEPEST` across a face, in one body of open water deep on both sides,
//! part of what stands over that slope goes to the lower side at once and
//! gains no speed by it: the energy a breaking wave loses to its own
//! turbulence.

use rustc_hash::FxHashMap;

use super::cells::FieldCells;
use super::faces::FaceRef;
use crate::water::geometry::{SpanIndex, COLUMN_SIZE};

/// The steepest a surface stands across a face, as a slope.
const STEEPEST: f64 = 0.6;

/// The share of what stands over that slope that comes down in a step.
const SHARE: f64 = 0.5;

/// The least depth on the lower side for the two to be one body of water
/// with a wave on it, m: shallower, the higher water is a front running out
/// over a floor, which the flow law carries.
const DEEP: f64 = 0.3;

/// Two cells with water standing too steep across the face between them.
struct Steep {
    high: SpanIndex,
    low: SpanIndex,
    /// What stands over the steepest slope, m.
    over: f64,
}

/// Bring down the water standing too steep across each of `brinks`, the
/// faces the solver found a step across, all at once: what comes down over one
/// is worked out from how the water stood, whatever comes down over the rest.
/// A cell that gives over several faces, or takes over several, gives and
/// takes as much less over each, so that no heap comes down into a hollow.
pub(super) fn settle(cells: &mut FieldCells, brinks: &[FaceRef]) {
    let steep: Vec<Steep> = (brinks.iter())
        .filter_map(|&at| standing_steep(cells, at))
        .collect();
    let (mut giving, mut taking) = (FxHashMap::default(), FxHashMap::default());
    for Steep { high, low, .. } in &steep {
        *giving.entry(*high).or_insert(0u32) += 1;
        *taking.entry(*low).or_insert(0u32) += 1;
    }
    for Steep { high, low, over } in steep {
        // With so many faces to one cell, `down` over each closes the step
        // there by one share more than their number.
        let faces = giving[&high].max(taking[&low]);
        let down = SHARE * over / (1 + faces) as f64;
        *cells.depth_mut(high) -= down;
        *cells.depth_mut(low) += down;
    }
}

/// The two cells of a face, if one body of open water stands too steep across
/// it.
fn standing_steep(cells: &FieldCells, at: FaceRef) -> Option<Steep> {
    let (face, flow) = (cells.face(at), &cells.flow[at.slot as usize]);
    let index = at.index as usize;
    if flow.flight[index].is_some() || flow.conduit[index].is_some() || face.roof.is_finite() {
        return None;
    }
    let (a, b) = (cells.owner(at), face.b);
    let (high, low) = if cells.surface(a) >= cells.surface(b) {
        (a, b)
    } else {
        (b, a)
    };
    // One body of water: the lower side is deep, and stands over the higher
    // side's floor. Over a ledge, the higher water falls.
    if cells.depth(low) < DEEP || cells.bed(high) as f64 >= cells.surface(low) {
        return None;
    }
    let over = cells.surface(high) - cells.surface(low) - STEEPEST * COLUMN_SIZE as f64;
    (over > 0.0).then_some(Steep { high, low, over })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::water::field::testing::{cell, chunk_of, every_face, open};
    use crate::water::geometry::CHUNK_COLUMNS;

    fn fill(cells: &mut FieldCells, depth: impl Fn(i32, i32) -> f64) {
        for k in 0..CHUNK_COLUMNS {
            for i in 0..CHUNK_COLUMNS {
                *cells.depth_mut(cell(i, k)) = depth(i, k);
            }
        }
    }

    #[test]
    fn a_heap_in_deep_water_comes_down_and_gains_no_speed() {
        let (_, mut cells) = chunk_of(|_, _| open(0.0));
        fill(&mut cells, |i, k| if (i, k) == (5, 5) { 5.0 } else { 2.0 });
        let before = cells.volume();
        let faces = every_face(&cells);
        settle(&mut cells, &faces);
        let heap = cells.depth(cell(5, 5));
        assert!(heap < 4.0 && heap > 2.0, "{heap}");
        let round = [cell(4, 5), cell(6, 5), cell(5, 4), cell(5, 6)];
        let level = cells.depth(round[0]);
        assert!(level > 2.0 && level < heap, "{level} beside {heap}");
        assert!(round.iter().all(|&beside| cells.depth(beside) == level));
        assert!((cells.volume() - before).abs() < 1.0e-9);
        assert!(cells.flow[0].q.iter().all(|&q| q == 0.0));
        // What is left stands no steeper than water can, in the end.
        for _ in 0..200 {
            settle(&mut cells, &faces);
        }
        let steps = [cell(4, 5), cell(6, 5), cell(5, 4), cell(5, 6)]
            .map(|beside| cells.depth(cell(5, 5)) - cells.depth(beside));
        let steepest = STEEPEST * COLUMN_SIZE as f64;
        assert!(
            steps.iter().all(|&step| step <= steepest + 1.0e-3),
            "{steps:?}"
        );
    }

    #[test]
    fn water_comes_down_the_same_whichever_face_is_looked_at_first() {
        let broken = |order: fn(&mut Vec<FaceRef>)| {
            let (_, mut cells) = chunk_of(|_, _| open(0.0));
            fill(&mut cells, |i, k| 2.0 + ((7 * i + 5 * k) % 11) as f64 * 0.3);
            let mut faces = every_face(&cells);
            order(&mut faces);
            settle(&mut cells, &faces);
            cells.water[0].depth.clone()
        };
        let (forth, back) = (broken(|_| {}), broken(|faces| faces.reverse()));
        let apart = (forth.iter().zip(&back)).map(|(a, b)| (a - b).abs());
        assert!(apart.fold(0.0, f64::max) < 1.0e-12);
    }

    #[test]
    fn water_on_a_ledge_and_a_front_on_a_film_are_left_to_the_flow_law() {
        // Half a metre of water on a ledge 4 m over a pool 2 m deep.
        let (_, mut cells) = chunk_of(|i, _| open(if i < 4 { 4.0 } else { 0.0 }));
        fill(&mut cells, |i, _| if i < 4 { 0.5 } else { 2.0 });
        let before = cells.water[0].depth.clone();
        let faces = every_face(&cells);
        settle(&mut cells, &faces);
        assert_eq!(cells.water[0].depth, before, "it falls");
        // Two metres of water running out over a film.
        let (_, mut cells) = chunk_of(|_, _| open(0.0));
        fill(&mut cells, |i, _| if i < 4 { 2.0 } else { 0.1 });
        let before = cells.water[0].depth.clone();
        let faces = every_face(&cells);
        settle(&mut cells, &faces);
        assert_eq!(cells.water[0].depth, before, "it runs");
    }
}
