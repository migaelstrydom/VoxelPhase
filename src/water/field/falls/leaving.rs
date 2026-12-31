//! How water leaves the edge it goes over: off the top of itself, or out of a
//! hole as a jet.

use nalgebra::{Point3, Vector2};
use rustc_hash::FxHashSet;

use crate::water::falling::{edge_ends, falls, launch, ledge_reach, off_map};
use crate::water::field::cells::{FieldCells, FULL_SLACK};
use crate::water::field::faces::Face;
use crate::water::field::field::WET_DEPTH;
use crate::water::geometry::{Column, SpanGraph, SpanIndex, COLUMN_SIZE, ORTHOGONAL};
use crate::water::GRAVITY;

use super::arc::land;
use super::edge::Edge;
use super::fall::Fall;

/// Least flow over an edge, per metre of it, that is a fall, m²/s.
pub(super) const MIN_POUR: f32 = 0.005;

/// How far past its clearance a jet's top must pass, and the water behind it
/// fall from its hole's roof, for one found the step before to be judged
/// otherwise, m (`JetLines`).
const HELD_CLEARANCE: f32 = 0.2;
const HELD_FILL: f64 = 0.1;

/// Least depth a face's discharge is divided by for the speed its water
/// leaves at, m, so a film's trickle is not launched as a torrent.
const MEASURED_DEPTH: f64 = 0.02;

/// Most cells back along its axis a roofed cell is followed to the open
/// water driving it.
const LONGEST_CONDUIT: usize = 8;

/// Least head, m, the open water behind a hole must stand over the hole's
/// roof to drive its water out as a jet.
const PRESSED_HEAD: f32 = 0.05;

/// Least height, m, the top of a jet must stand over the water or ground
/// outside for the hole's water to burst out as one, and the least opening
/// that does. A hole half drowned by the water it has let out still throws
/// the top of its jet out over it.
const JET_CLEARANCE: f32 = 0.25;
const JET_OPENING: f32 = 0.1;

/// Share of the speed its head would give it that a jet leaves at: what the
/// hole's edges leave of it.
pub(super) const JET_SPEED_SHARE: f32 = 0.95;

/// Set water at rest going, by the least that is a fall, over every edge it
/// `falls` from into the cells `holes`, which an edit has just opened under
/// it; `slots` are the chunks whose faces it laid. A fall is found by the
/// water pouring over it, and what a face moves before its fall is found goes
/// straight to the foot of it. Not over any other edge the edit laid: a
/// crater beside deep water fills as fast as that runs in, which slows it,
/// and none of it flies.
pub(in crate::water::field) fn set_off(
    cells: &mut FieldCells,
    slots: &[usize],
    holes: &FxHashSet<SpanIndex>,
) {
    if holes.is_empty() {
        return;
    }
    for &slot in slots {
        let faces: Vec<_> = cells.faces(slot).collect();
        for at in faces {
            if cells.q(at).abs() >= MIN_POUR {
                continue;
            }
            let ends = (cells.owner(at), cells.face(at).b);
            let falls = |upper: SpanIndex, lower: SpanIndex| {
                let (level, bed) = (cells.surface(upper), cells.bed(upper) as f64);
                holes.contains(&lower)
                    && cells.depth(upper) > WET_DEPTH
                    && falls(level, bed, cells.surface(lower))
            };
            if falls(ends.0, ends.1) {
                *cells.q_mut(at) = MIN_POUR;
            } else if falls(ends.1, ends.0) {
                *cells.q_mut(at) = -MIN_POUR;
            }
        }
    }
}

/// The middle of the edge of `column` facing `face`, x and z.
fn edge_middle(column: Column, face: Vector2<f32>) -> Vector2<f32> {
    let (cx, cz) = column.centre();
    Vector2::new(cx, cz) + face * (0.5 * COLUMN_SIZE)
}

/// The surface of the open water driving the water of cell `upper` out
/// over `face` (from its owner, or to it), if any stands over the opening.
/// Under open sky that is `upper`'s own, where it stands over the face's
/// roof: the opening is a slot down in its side. Under a roof it is the
/// first cell under open sky back along the face's axis, through cells
/// that are roofed, if its water stands over `upper`'s roof.
pub(super) fn driving_head(
    cells: &FieldCells,
    upper: SpanIndex,
    face: &Face,
    from_owner: bool,
) -> Option<f32> {
    let roof = cells.ceiling(upper);
    if !roof.is_finite() {
        let head = cells.level_at(upper, face) as f32;
        return (head > face.roof + PRESSED_HEAD).then_some(head);
    }
    let mut link = if from_owner { face.behind } else { face.ahead };
    for _ in 0..LONGEST_CONDUIT {
        let back = link?;
        let behind = cells.face(back);
        let (cell, further) = if from_owner {
            (cells.owner(back), behind.behind)
        } else {
            (behind.b, behind.ahead)
        };
        if !cells.ceiling(cell).is_finite() {
            let head = cells.level_at(cell, behind) as f32;
            return (head > roof + PRESSED_HEAD).then_some(head);
        }
        link = further;
    }
    None
}

/// The lines a jet is judged by: fixed for a new one, and for one found
/// the step before moved each way from what it was by a margin, so that it
/// holds to it.
#[derive(Debug, Clone, Copy)]
pub(super) struct JetLines {
    /// How far its top must stand over the water outside for it to fly, m.
    pub(super) flies: f32,
    /// How far its top, or the top of the hole it fills, must stand over
    /// the water outside for it to be seen at all, m.
    pub(super) seen: f32,
    /// How near its opening's roof the water behind must stand for it to
    /// fill its hole at the mouth, m.
    fills: f64,
}

impl JetLines {
    /// The lines for a jet that was `was` the step before.
    pub(super) fn after(was: Option<&Fall>) -> Self {
        match was.filter(|was| was.driven) {
            None => Self {
                flies: JET_CLEARANCE,
                seen: JET_CLEARANCE,
                fills: FULL_SLACK,
            },
            Some(was) => Self {
                flies: if was.drowned {
                    JET_CLEARANCE + HELD_CLEARANCE
                } else {
                    JET_CLEARANCE - HELD_CLEARANCE
                },
                seen: JET_CLEARANCE - HELD_CLEARANCE,
                fills: if was.fills { HELD_FILL } else { FULL_SLACK },
            },
        }
    }
}

/// An edge water may go over.
pub(super) struct Brink {
    /// The cell it goes from, and the one across the edge.
    pub(super) upper: SpanIndex,
    pub(super) lower: SpanIndex,
    /// The way the edge faces: an index into `ORTHOGONAL`.
    pub(super) direction: u8,
    /// Bottom of the opening there (`Face::floor`).
    pub(super) floor: f32,
}

/// How water leaves a lip.
struct Leaving {
    /// The top of the water as it leaves.
    top: f32,
    /// How thick it is.
    depth: f32,
    /// How tall the opening it leaves by is.
    opening: f32,
    /// Whether it fills its hole at the mouth (`Fall::fills`).
    fills: bool,
    /// Its level velocity.
    velocity: Vector2<f32>,
    /// Whether open water behind it drives it out.
    driven: bool,
    /// Whether it comes out under the water outside (`Fall::drowned`).
    drowned: bool,
}

impl Leaving {
    /// Water `depth` deep running over a lip at `velocity`, its top at `top`.
    fn over_a_lip(top: f32, depth: f32, velocity: Vector2<f32>) -> Self {
        Self {
            top,
            depth,
            opening: depth,
            fills: false,
            velocity,
            driven: false,
            drowned: false,
        }
    }

    /// The fall of water leaving so from cell `from` over its edge in
    /// `direction`, `pour` m²/s of it: its lip over `middle`, x and z, its
    /// ledge running on by `reach`, and not yet followed down.
    fn fall(
        self,
        from: SpanIndex,
        direction: u8,
        middle: Vector2<f32>,
        reach: [f32; 2],
        pour: f32,
    ) -> Fall {
        let lip = Point3::new(middle.x, self.top, middle.y);
        Fall {
            from,
            direction,
            lip,
            reach,
            velocity: self.velocity,
            depth: self.depth,
            opening: self.opening,
            fills: self.fills,
            pour,
            driven: self.driven,
            drowned: self.drowned,
            foot: lip,
            landing: lip,
            into: None,
            into_void: false,
            age: 0.0,
            lapsed: 0.0,
            spent: None,
            aloft: 0.0,
            settling: 0.0,
        }
    }
}

/// How water leaves over `brink`, facing `face`, carrying `pour` m²/s, if it
/// falls there.
///
/// Driven by open water standing at `head` over its roof, it is a jet out
/// of the opening between the two cells: from the opening's middle, at the
/// speed its head gives it there, as thick as carries its flow at that
/// speed. Its top need only come out clear of what lies outside. Otherwise it
/// goes over as it runs: off the top of its own water, or of as much of it
/// as the opening lets through, where that `falls`. Where it does neither,
/// but fills a hole whose top stands clear, it is a jet drowned
/// (`Fall::drowned`).
fn leaving(
    cells: &FieldCells,
    brink: &Brink,
    face: Vector2<f32>,
    pour: f32,
    head: Option<f32>,
    lines: JetLines,
) -> Option<Leaving> {
    let &Brink {
        upper,
        lower,
        floor,
        ..
    } = brink;
    if cells.depth(upper) <= WET_DEPTH {
        return None;
    }
    let roof = cells.ceiling(upper).min(cells.ceiling(lower)) as f64;
    // It leaves over its cell's bed, or as deep through a dip in it.
    let ledge = cells.bed(upper).min(floor) as f64;
    let depth = cells.depth(upper).min(roof - ledge);
    let level = ledge + depth;
    if depth <= WET_DEPTH {
        return None;
    }
    let below = cells.surface(lower);
    let running = pour / depth.max(MEASURED_DEPTH) as f32;
    let jet = head.and_then(|head| {
        let opening = level as f32 - floor;
        let middle = floor + 0.5 * opening;
        let driven = JET_SPEED_SHARE * (2.0 * GRAVITY * (head - middle).max(0.0)).sqrt();
        let speed = driven.max(running);
        let thickness = (pour / speed).min(opening);
        let top = middle + 0.5 * thickness;
        // Where the water behind it stands against the opening's roof it
        // fills the hole to its mouth, however thin it flies: it is seen
        // there, drowned, for as long as the top of the hole stands clear
        // of the water outside, though its own top does not.
        let pressed = level >= roof - lines.fills;
        let clear = |top: f32, by: f32| top - below as f32 >= by;
        let seen = clear(top, lines.seen) || (pressed && clear(floor + opening, lines.seen));
        (opening >= JET_OPENING && seen).then(|| Leaving {
            top,
            depth: thickness,
            opening: if pressed { opening } else { thickness },
            fills: pressed,
            velocity: launch(face, speed, Vector2::zeros()),
            driven: true,
            drowned: !clear(top, lines.flies),
        })
    });
    if jet.as_ref().is_some_and(|jet| !jet.drowned) {
        return jet;
    }
    let flow = cells.velocity(upper);
    let over = falls(level, ledge, below)
        .then(|| Leaving::over_a_lip(level as f32, depth as f32, launch(face, running, flow)));
    over.or(jet)
}

/// The fall over `brink`, carrying `pour` m²/s, if its water falls there: as
/// it leaves its lip, not yet followed down. `head` is the open water driving
/// it, if any (`driving_head`); `lines` what a jet is judged by.
pub(super) fn over(
    graph: &SpanGraph,
    cells: &FieldCells,
    brink: &Brink,
    pour: f32,
    head: Option<f32>,
    lines: JetLines,
) -> Option<Fall> {
    let &Brink {
        upper,
        lower,
        direction,
        ..
    } = brink;
    let step = ORTHOGONAL[direction as usize];
    let face = Vector2::new(step.di as f32, step.dk as f32);
    let leaving = leaving(cells, brink, face, pour, head, lines)?;
    // Where the column below carries the ledge on, the water leaves where
    // the ledge really ends.
    let lower_span = graph.span(cells.span(lower));
    let ledge = 0.5 * (cells.bed(upper) + lower_span.bed);
    let reach = edge_ends(step).map(|sides| ledge_reach(step, sides, &lower_span.quarters, ledge));
    let out = 0.5 * (reach[0] + reach[1]) * COLUMN_SIZE;
    let middle = edge_middle(cells.span(upper).column, face) + face * out;
    Some(leaving.fall(upper, direction, middle, reach, pour))
}

/// The fall from cell `from` off the map's edge in `direction`, carrying
/// `pour` m²/s to the water `outside` (the void, where there is none), if
/// its water falls there: as it leaves its lip, not yet followed down.
pub(super) fn off_edge(
    cells: &FieldCells,
    from: SpanIndex,
    direction: u8,
    pour: f32,
    outside: Option<f32>,
) -> Option<(Fall, Edge)> {
    let depth = cells.depth(from);
    let level = cells.surface(from);
    let below = off_map(level, outside.map(f64::from));
    if pour < MIN_POUR || depth <= WET_DEPTH || !falls(level, cells.bed(from) as f64, below) {
        return None;
    }
    let step = ORTHOGONAL[direction as usize];
    let face = Vector2::new(step.di as f32, step.dk as f32);
    let speed = pour / depth.max(MEASURED_DEPTH) as f32;
    let velocity = launch(face, speed, cells.velocity(from));
    let leaving = Leaving::over_a_lip(level as f32, depth as f32, velocity);
    let middle = edge_middle(cells.span(from).column, face);
    Some((
        leaving.fall(from, direction, middle, [0.0; 2], pour),
        Edge::Map {
            level: below as f32,
            void: outside.is_none(),
        },
    ))
}

/// How many columns out from its hole a jet is followed to see whether it
/// comes out into the air.
const DROWNED_REACH: usize = 6;

/// The level of the water outside that the jet `fall`, bursting towards
/// the cell `below`, meets before its top has dropped `clearance`: water
/// heaped at the hole's mouth, or a pool risen to it. It is then no jet
/// flying but the hole's water running on into the water outside, which
/// its head must push aside. None for a jet that comes out into the air.
pub(super) fn met(
    graph: &SpanGraph,
    cells: &FieldCells,
    fall: &Fall,
    below: SpanIndex,
    clearance: f32,
) -> Option<f32> {
    let landed = land(
        graph,
        cells,
        fall.lip,
        fall.velocity,
        fall.face(),
        below,
        DROWNED_REACH,
    );
    let into = landed.into?;
    (fall.lip.y - landed.foot.y < clearance).then(|| cells.surface(into) as f32)
}
