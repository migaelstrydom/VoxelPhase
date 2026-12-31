//! One cell's water as it is drawn: whether it has a surface, and where.

use nalgebra::Vector2;

use crate::water::field::{FieldCells, WaterField};
use crate::water::geometry::{Span, SpanGraph, SpanIndex, Step, ORTHOGONAL};

/// Depth from which a cell is drawn, and below which one that is drawn no
/// longer is, m: water at the line between them would come and go.
const WET: f64 = 2.0e-3;
pub(super) const DRY: f64 = 1.0e-3;

/// Least room a cell must leave under its ceiling to have a surface, m.
const ROOF_GAP: f64 = 0.01;

/// How far below a column's bed a neighbour's water must stand, and how thin
/// the water on that bed must be, for the column to be drawn as the
/// neighbour's, m: where a riser crosses the column, with that water standing
/// in it, as far above the floor on its side.
const PERCH: f64 = 0.1;

/// Elsewhere, as on a ledge or a bank, only what is left when the rest has run
/// off is taken for the neighbour's: a film no deeper than this, m, that runs
/// no more than so, m²/s, beside water at least so deep, m.
const FILM: f64 = 0.01;
const RUNS: f32 = 5.0e-3;
const DEEP: f64 = 0.03;

/// Least change in depth that is drawn, m.
pub(super) const DEPTH_SEEN: f32 = 1.0e-3;

/// The same, as a share of the water's depth, where that is more, and at
/// most, m: deep water simmers by millimetres wherever anything runs into
/// it, and its level a few millimetres out cannot be seen, while reading its
/// whole surface again every frame for them is most of what drawing a
/// level's rivers costs. A reservoir running out is still seen to go down
/// smoothly against its dam. A shore's thin water keeps `DEPTH_SEEN`, where
/// a millimetre moves the waterline, and so does a border's.
const DEPTH_SEEN_SHARE: f32 = 2.0e-3;
const MOST_UNSEEN: f32 = 5.0e-3;

/// The least change in a cell's flow that is drawn, m/s, and as a share of
/// it where that is more.
const FLOW_SEEN: f32 = 0.05;
const FLOW_SEEN_SHARE: f32 = 0.05;

/// The least change in a cell's foam that is drawn. The last of it going is
/// seen however little it was.
const FOAM_SEEN: f32 = 0.05;

/// One cell's water, as it is drawn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DrawnCell {
    /// Where its surface lies, m; none for a cell with none to draw.
    pub surface: Option<f32>,
    pub depth: f32,
    /// Whether its water fills it to its roof, as in a hole run full or one it
    /// bursts out of. It has no surface, and open water beside it comes up
    /// against its roof as against rock.
    pub full: bool,
    /// Depth-averaged velocity, m/s, x and z.
    pub flow: Vector2<f32>,
    /// Foam, as the field has it (`ChunkWater::foam`).
    pub foam: f32,
}

impl DrawnCell {
    /// Cell `at` of `field`, drawn before or not as `was` says.
    ///
    /// It has a surface if it is deep enough, does not fill its hole and is
    /// not perched. A cell without one stands to the water beside it as dry
    /// ground does.
    pub(super) fn of(field: &WaterField, at: SpanIndex, was: bool) -> Self {
        let cells = field.cells();
        let depth = cells.depth(at);
        let wet = depth > if was { DRY } else { WET };
        let full = wet && (!has_room(cells, at) || bursts(field, at));
        let surface = wet && !full && !perched(cells, field.graph(), at);
        Self {
            surface: surface.then(|| cells.surface(at) as f32),
            depth: depth as f32,
            full,
            flow: cells.velocity(at),
            foam: cells.foam(at),
        }
    }

    /// Whether `now` would be drawn as this is, to within `seen` of its
    /// depth, m.
    pub(super) fn alike(&self, now: &Self, seen: f32) -> bool {
        let flow = FLOW_SEEN.max(FLOW_SEEN_SHARE * self.flow.norm());
        self.shapes_alike(now)
            && (self.depth - now.depth).abs() <= seen
            && (self.flow - now.flow).norm() <= flow
            && (self.foam - now.foam).abs() <= FOAM_SEEN
            && (self.foam > 0.0) == (now.foam > 0.0)
    }

    /// Whether what is laid over it and beside it is the same as over `now`.
    pub(super) fn shapes_alike(&self, now: &Self) -> bool {
        self.surface.is_some() == now.surface.is_some() && self.full == now.full
    }

    /// The least change in its depth that is drawn, away from a border.
    pub(super) fn depth_seen(&self) -> f32 {
        (DEPTH_SEEN_SHARE * self.depth).clamp(DEPTH_SEEN, MOST_UNSEEN)
    }
}

/// Whether a cell leaves room for a surface under its ceiling.
pub(super) fn has_room(cells: &FieldCells, at: SpanIndex) -> bool {
    cells.surface(at) < cells.ceiling(at) as f64 - ROOF_GAP
}

/// Whether a cell's water bursts out of it as a jet that fills its hole: the
/// jet comes from the middle of the hole, under where a surface would lie.
fn bursts(field: &WaterField, at: SpanIndex) -> bool {
    if !field.cells().ceiling(at).is_finite() {
        return false;
    }
    let falls = field.falls().of_slot(at.slot as usize);
    let first = falls.partition_point(|fall| fall.from.flat < at.flat);
    (falls[first..].iter())
        .take_while(|fall| fall.from.flat == at.flat)
        .any(|fall| fall.driven && fall.fills)
}

/// Whether a cell holds only a film, perched on its bed over the water beside
/// it. The column is then drawn as the neighbour's water, on to the rock as its
/// shore, since one square over the column would tilt the neighbour's surface
/// up to the film's.
fn perched(cells: &FieldCells, graph: &SpanGraph, at: SpanIndex) -> bool {
    let (bed, depth) = (cells.bed(at) as f64, cells.depth(at));
    if depth >= PERCH {
        return false;
    }
    let span = cells.span(at);
    let Some(&ground) = graph.try_span(span) else {
        return false;
    };
    // A terrace's riser crosses the column, its upper tread the wider.
    let on_riser = ground.floor_min as f64 + 2.0 * PERCH <= bed;
    let left_behind = depth < FILM && cells.velocity(at).norm() * (depth as f32) < RUNS;
    if !on_riser && !left_behind {
        return false;
    }
    ORTHOGONAL.iter().any(|&step| {
        let floor = floor_beside(&ground, step) as f64;
        let joined = graph.joined(span, step);
        let mut beside =
            (joined.iter()).filter_map(|n| cells.index(graph, n.span.column, n.span.ordinal));
        beside.any(|c| {
            let (level, deep) = (cells.surface(c), cells.depth(c));
            let open = deep > WET && has_room(cells, c);
            let stands_in = on_riser && level > floor + PERCH;
            open && level < bed - PERCH && (stands_in || (left_behind && deep > DEEP))
        })
    })
}

/// The floor along the whole of a column's side in the direction of `step`:
/// that of the higher of its two quarters there.
fn floor_beside(ground: &Span, step: Step) -> f32 {
    // Each quarter is at x + 2·z, each 1 on the column's + side.
    let (first, along) = match (step.di, step.dk) {
        (1, _) => (1, 2),
        (-1, _) => (0, 2),
        (_, 1) => (2, 1),
        _ => (0, 1),
    };
    ground.quarters[first].max(ground.quarters[first + along])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::water::field::testing::{basin, cell, open, stand};

    /// Whether water `film` deep at the brink of a ledge 1 m high is perched
    /// there over water `deep` at its foot.
    fn is_perched(film: f64, deep: f64) -> bool {
        let (graph, mut cells) = basin(false, |i, _| open(if i < 8 { 1.0 } else { 0.0 }));
        let brink = cell(7, 5);
        stand(&mut cells, brink, film);
        stand(&mut cells, cell(8, 5), deep);
        perched(&cells, &graph, brink)
    }

    #[test]
    fn a_film_left_on_a_ledge_is_no_part_of_the_deep_water_under_it() {
        assert!(is_perched(0.003, 0.5));
        assert!(!is_perched(0.02, 0.5), "more than what is left there");
        assert!(!is_perched(0.003, 0.02), "a film under it too");
        assert!(!is_perched(0.003, 0.95), "water all but level with it");
    }

    #[test]
    fn deep_water_is_drawn_anew_by_a_share_of_its_depth_and_thin_water_by_a_millimetre() {
        let standing = |depth: f32| DrawnCell {
            surface: Some(depth),
            depth,
            full: false,
            flow: Vector2::zeros(),
            foam: 0.0,
        };
        let anew = |was: f32, now: f32| {
            let was = standing(was);
            !was.alike(&standing(now), was.depth_seen())
        };
        assert!(!anew(2.0, 2.003), "under two parts in a thousand of it");
        assert!(anew(2.0, 2.005));
        assert!(anew(0.2, 0.2015), "seen at the waterline");
        assert!(anew(20.0, 20.006), "half a centimetre, however deep");
    }
}
