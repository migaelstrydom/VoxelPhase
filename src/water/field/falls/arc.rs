//! Where a fall's arc goes: followed column by column down to the water or the
//! ground it meets.

use nalgebra::{Point3, Vector2};
use smallvec::SmallVec;

use crate::water::falling::{fall_time, off_map};
use crate::water::field::cells::FieldCells;
use crate::water::geometry::{Column, SpanGraph, SpanIndex, COLUMN_SIZE};
use crate::water::GRAVITY;

use super::edge::Edge;
use super::fall::Fall;

/// How far past its edge an arc starts, m: inside the column it falls into.
const NUDGE: f32 = 1.0e-3;

/// Most columns an arc is followed across before it is taken to have left
/// the world.
const MAX_COLUMNS: usize = 96;

/// How far under the roof of the cell it comes out into an arc starts, at
/// the highest, m.
const UNDER_ROOF: f32 = 0.01;

/// Follow `fall`'s arc from its lip over what it falls over, `edge`, to
/// where it comes down. A spent fall keeps the arc it had.
pub(super) fn follow(graph: &SpanGraph, cells: &FieldCells, fall: &mut Fall, edge: &Edge) {
    match *edge {
        Edge::Face { below, .. } => {
            let landed = land(
                graph,
                cells,
                fall.lip,
                fall.velocity,
                fall.face(),
                below,
                MAX_COLUMNS,
            );
            fall.foot = landed.foot;
            fall.landing = landed.at;
            fall.into = landed.into;
            fall.into_void = landed.void;
        }
        Edge::Map { level, void } => {
            let out = fall.velocity * fall_time(fall.lip.y - level);
            fall.foot = Point3::new(fall.lip.x + out.x, level, fall.lip.z + out.y);
            fall.landing = fall.foot;
            fall.into_void = void;
        }
        Edge::Spent => {}
    }
}

/// Where an arc comes down.
pub(super) struct Landed {
    /// The end of the arc flown free, down to the water it lands in.
    pub(super) foot: Point3<f32>,
    /// Where it meets the world.
    at: Point3<f32>,
    /// The cell that takes its water; none where it leaves the world.
    pub(super) into: Option<SpanIndex>,
    /// Whether it leaves the world into the void: out over a column with
    /// no ground under it, or under the world's underside. Its foot is then
    /// `VOID_DROP` under its lip, where it has broken up in the air.
    void: bool,
}

/// Where water leaving `lip` level at `velocity`, over an edge facing
/// `face`, comes down.
///
/// The arc is followed across the columns it passes over. In each it is
/// either still in the air over that column's water, or comes down in it,
/// or has met the side of ground that stands higher than it flies, or of
/// water pressed against a roof: then it runs down that wall into the
/// column it came from, and its arc is drawn on into the wall, which hides
/// the rest of it. An arc that meets a wall
/// before it has left its lip falls into `below`, the cell across its edge.
/// One that flies out over a column with no ground under it, or under the
/// world's underside, falls into the void. One still in the air after
/// `columns` columns is taken to leave the world.
pub(super) fn land(
    graph: &SpanGraph,
    cells: &FieldCells,
    lip: Point3<f32>,
    velocity: Vector2<f32>,
    face: Vector2<f32>,
    below: SpanIndex,
    columns: usize,
) -> Landed {
    // A jet's top, evened with the jets beside it, may stand at or over
    // the roof of the cell it comes out into, and a height in the roof is
    // answered with the ground over it: a wall met at once.
    let lip = Point3::new(lip.x, lip.y.min(cells.ceiling(below) - UNDER_ROOF), lip.z);
    let start = Vector2::new(lip.x, lip.z) + face * NUDGE;
    let height = |t: f32| lip.y - 0.5 * GRAVITY * t * t;
    let at = |t: f32, y: f32| {
        let p = start + velocity * t;
        Point3::new(p.x, y, p.y)
    };
    let gone = |t: f32| Landed {
        foot: at(t, height(t)),
        at: at(t, height(t)),
        into: None,
        void: false,
    };
    let into_void = || {
        let level = off_map(lip.y as f64, None) as f32;
        let foot = at(fall_time(lip.y - level), level);
        Landed {
            foot,
            at: foot,
            into: None,
            void: true,
        }
    };

    let mut column = Column::containing(start.x, start.y);
    // The time the arc crosses the next column boundary on each axis, and
    // how long it takes to cross a column.
    let crossing = |position: f32, index: i32, speed: f32| {
        if speed > 0.0 {
            ((index + 1) as f32 * COLUMN_SIZE - position) / speed
        } else if speed < 0.0 {
            (index as f32 * COLUMN_SIZE - position) / speed
        } else {
            f32::INFINITY
        }
    };
    let mut next = Vector2::new(
        crossing(start.x, column.i, velocity.x),
        crossing(start.y, column.k, velocity.y),
    );
    let across = Vector2::new(
        COLUMN_SIZE / velocity.x.abs().max(1.0e-9),
        COLUMN_SIZE / velocity.y.abs().max(1.0e-9),
    );

    let mut entered = 0.0f32;
    // The cell the arc last flew over, and its water's level.
    let mut flown: Option<(SpanIndex, f32)> = None;
    for _ in 0..columns {
        let entering = height(entered);
        if !graph.contains_column(column) {
            return gone(entered);
        }
        let Some(cell) = graph
            .span_at(column, entering)
            .and_then(|span| cells.index(graph, column, span.ordinal))
        else {
            return into_void();
        };
        let level = (cells.surface(cell) as f32).min(cells.ceiling(cell));
        // The side of higher ground, or of water pressed against a roof,
        // which has no surface to come down on.
        if entering < cells.bed(cell) || (entering < level && cells.full(cell)) {
            return match flown {
                Some((cell, level)) => Landed {
                    foot: at(fall_time(lip.y - level).max(entered), level.min(entering)),
                    at: at(entered, entering),
                    into: Some(cell),
                    void: false,
                },
                None => {
                    let level = (cells.surface(below) as f32).min(lip.y);
                    Landed {
                        foot: at(0.0, level),
                        at: at(0.0, level),
                        into: Some(below),
                        void: false,
                    }
                }
            };
        }
        let leaving = next.x.min(next.y);
        if height(leaving) <= level {
            // Water standing higher than the arc enters the column at takes
            // it there, at the height it comes in.
            let foot = at(
                fall_time(lip.y - level).clamp(entered, leaving),
                level.min(entering),
            );
            return Landed {
                foot,
                at: foot,
                into: Some(cell),
                void: false,
            };
        }
        flown = Some((cell, level));
        entered = leaving;
        if next.x <= next.y {
            column = column.offset(velocity.x.signum() as i32, 0);
            next.x += across.x;
        } else {
            column = column.offset(0, velocity.y.signum() as i32);
            next.y += across.y;
        }
    }
    gone(entered)
}

/// How far above the level its water lands at a cell's floor may stand for
/// the cell to take a share of it, m: a thick stream spreads over the water
/// it comes down in, not up a bank beside it.
pub(in crate::water::field) const FOOTPRINT_RISE: f32 = 0.1;

/// Most cells a stream comes down over.
const LONGEST_FOOTPRINT: usize = 8;

/// The cells a fall's water comes down in, once its arc has been followed:
/// the cell its top lands in, and those along its track back to where its
/// underside lands, a thickness's fall sooner. A thick stream lands over
/// metres of ground; poured into one cell, it would stand there as a
/// column of water. Empty where it leaves the world.
pub(super) fn footprint(
    graph: &SpanGraph,
    cells: &FieldCells,
    fall: &Fall,
) -> SmallVec<[SpanIndex; 4]> {
    let Some(landed) = fall.into else {
        return SmallVec::new();
    };
    let mut into: SmallVec<[SpanIndex; 4]> = smallvec::smallvec![landed];
    let level = fall.foot.y;
    let lip = Vector2::new(fall.lip.x, fall.lip.z);
    let speed = fall.velocity.norm();
    let far = (Vector2::new(fall.landing.x, fall.landing.z) - lip).norm();
    let near = (speed * fall_time(fall.lip.y - fall.depth - level)).min(far);
    let pace = 0.5 * COLUMN_SIZE;
    let paces = (((far - near) / pace).ceil() as usize).min(2 * LONGEST_FOOTPRINT);
    if speed <= 0.0 || paces == 0 {
        return into;
    }
    let along = fall.velocity / speed;
    for k in 0..paces {
        let at = lip + along * (near + (k as f32 + 0.5) * (far - near) / paces as f32);
        let column = Column::containing(at.x, at.y);
        if !graph.contains_column(column) {
            continue;
        }
        let cell = graph
            .span_at(column, level)
            .and_then(|span| cells.index(graph, column, span.ordinal));
        if let Some(cell) = cell {
            let open = cells.bed(cell) <= level + FOOTPRINT_RISE;
            if open && !into.contains(&cell) && into.len() < LONGEST_FOOTPRINT {
                into.push(cell);
            }
        }
    }
    into
}

/// The cell `fall` leaves, and the cells its arc flies through from its lip
/// to where it meets the world, sampled every half column.
pub(super) fn behind(
    graph: &SpanGraph,
    cells: &FieldCells,
    fall: &Fall,
) -> SmallVec<[SpanIndex; 8]> {
    let mut behind: SmallVec<[SpanIndex; 8]> = smallvec::smallvec![fall.from];
    let lip = Vector2::new(fall.lip.x, fall.lip.z);
    let speed = fall.velocity.norm();
    let far = (Vector2::new(fall.landing.x, fall.landing.z) - lip).norm();
    if speed <= 0.0 {
        return behind;
    }
    let paces = ((far / (0.5 * COLUMN_SIZE)).ceil() as usize).min(MAX_COLUMNS);
    let along = fall.velocity / speed;
    for k in 0..paces {
        let out = (k as f32 + 0.5) * far / paces as f32;
        let at = lip + along * (out + NUDGE);
        let height = fall.lip.y - 0.5 * GRAVITY * (out / speed).powi(2);
        let column = Column::containing(at.x, at.y);
        if !graph.contains_column(column) {
            continue;
        }
        let cell = graph
            .span_at(column, height)
            .and_then(|span| cells.index(graph, column, span.ordinal));
        if let Some(cell) = cell.filter(|cell| !behind.contains(cell)) {
            behind.push(cell);
        }
    }
    behind
}

/// The cell under where a spent fall's water lands, as the ground stands
/// now: the cells it was found landing in may have been laid out again
/// since. Where it struck a wall, the column it came down the side of; and
/// where the ground now stands over the place it landed, the column it
/// came from.
pub(super) fn cell_under(graph: &SpanGraph, cells: &FieldCells, fall: &Fall) -> Option<SpanIndex> {
    let level = Vector2::new(fall.landing.x, fall.landing.z);
    let along = fall.velocity.try_normalize(1.0e-6).unwrap_or(fall.face());
    let struck = fall.landing != fall.foot;
    let ahead = if struck { -NUDGE } else { NUDGE };
    [ahead, -ahead].into_iter().find_map(|nudge| {
        let at = level + along * nudge;
        let column = Column::containing(at.x, at.y);
        if !graph.contains_column(column) {
            return None;
        }
        // A height inside the ground is in no span, and the graph answers
        // with the one over it: water does not land up there.
        let span = graph.span_at(column, fall.landing.y)?;
        let cell = cells.index(graph, column, span.ordinal)?;
        (cells.bed(cell) <= fall.landing.y + FOOTPRINT_RISE).then_some(cell)
    })
}
