//! One cell's water as it is drawn: whether it has a surface, and where.

use nalgebra::Vector2;

use crate::water::field::{FieldCells, WaterField};
use crate::water::geometry::{Span, SpanIndex, Step, ORTHOGONAL};

/// Depth from which a cell is drawn, and below which one that is drawn no
/// longer is, m: water at the line between them would come and go.
const WET: f64 = 2.0e-3;
pub(super) const DRY: f64 = 1.0e-3;

/// Least room a cell must leave under its ceiling to have a surface, m.
const ROOF_GAP: f64 = 0.01;

/// How far a neighbour's water must stand into a column, above the floor on
/// its side and below the column's bed, and how thin the water on that bed must
/// be, for the column to be drawn as the neighbour's, m.
const PERCH: f64 = 0.1;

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
    /// Foam, as the field has it (`FieldChunk::foam`).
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
        let surface = wet && !full && !perched(field, at);
        Self {
            surface: surface.then(|| cells.surface(at) as f32),
            depth: depth as f32,
            full,
            flow: field.velocity(at),
            foam: field.foam(at),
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

/// Whether a cell holds only a film perched on its bed while a neighbour's
/// water stands in the column below it, as where a terrace's riser crosses a
/// column whose upper tread is the wider: the column is then the neighbour's
/// water, drawn on to the riser as its shore, since one square over the
/// column would tilt the neighbour's surface up to the film's in front of
/// the riser.
fn perched(field: &WaterField, at: SpanIndex) -> bool {
    let (cells, graph) = (field.cells(), field.graph());
    let bed = cells.bed(at) as f64;
    if cells.depth(at) >= PERCH {
        return false;
    }
    let span = cells.span(at);
    let Some(&ground) = graph.try_span(span) else {
        return false;
    };
    if ground.floor_min as f64 + 2.0 * PERCH > bed {
        return false;
    }
    ORTHOGONAL.iter().any(|&step| {
        let floor = floor_beside(&ground, step) as f64;
        graph.joined(span, step).iter().any(|n| {
            cells
                .index(graph, n.span.column, n.span.ordinal)
                .is_some_and(|c| {
                    let s = cells.surface(c);
                    let open = cells.depth(c) > WET && has_room(cells, c);
                    open && s > floor + PERCH && s < bed - PERCH
                })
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
