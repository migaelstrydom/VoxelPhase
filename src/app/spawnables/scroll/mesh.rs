//! The scroll's shapes: the open sheet, the two rolls it is wound on, the
//! gilt knobs on their rods, and the figure laid in gold on the sheet, as
//! the sheet is meshed at each detail.
//!
//! ```text
//!        knob ●            ● knob
//!          ┌──┐ ╭────────╮ ┌─┐
//!          │  │ │ script │ │ │      the sheet bows back between
//!     roll │  │ │ figure │ │ │ roll the rolls, its front facing +z;
//!          │  │ │ script │ │ │      the rolls stand upright, as a
//!          └──┘ ╰────────╯ └─┘      reader holds them
//!        knob ●            ● knob
//! ```
//!
//! The model is about the sheet's middle, up `+y`.

use std::f32::consts::TAU;
use std::sync::Arc;

use nalgebra::{Vector2, Vector3};

use super::figure::Figure;
use super::texture::VERSO_SPAN;
use crate::app::spawnables::shared::gilt::{GOLD, GOLD_BEAD};
use crate::model::{Detail, Mesh};
use crate::rendering::colour::Colour;
use crate::sculpture::{Part, Slot, Spot, Tint};
use crate::shape::{ByDetail, Ellipsoid, Ovoid, Shape, Sheet, Sweep};

/// The open sheet, from one roll to the other and from edge to edge, m.
pub const SHEET_WIDTH: f32 = 0.5;
pub const SHEET_HEIGHT: f32 = 0.36;

/// The square the figure is drawn in, m, in the sheet's middle.
pub const FIGURE_SIZE: f32 = 0.26;

/// How far the sheet's middle stands back from its ends, m: enough that it
/// reads as a sheet held open, not a board.
const BOW: f32 = 0.033;

/// The sheet's thickness, m: far more than papyrus, so its edge is seen.
const THICKNESS: f32 = 0.0012;

/// Columns of the sheet's mesh across it: smooth along its bow.
const SHEET_COLUMNS: u32 = 32;

/// The rolls' radii, m: more of the book is wound on the left.
const LEFT_ROLL: f32 = 0.05;
const RIGHT_ROLL: f32 = 0.039;

/// Sides round a roll.
const ROLL_SIDES: u32 = 48;

/// One turn of the sheet on a roll, as seen at its end, m: thicker than
/// papyrus, so the spiral is seen, but fine enough not to be a log's rings.
const LAYER: f32 = 0.0028;

/// How dark the gap between two turns is at its deepest, as a share of the
/// papyrus.
const LAYER_GAP: f32 = 0.22;

/// Rings of the roll's end to a turn of the spiral, so the gap between
/// turns is drawn and not lost between two rings.
const RINGS_PER_LAYER: f32 = 4.0;

/// The rod each roll is wound on: its radius, m, where it shows in the end
/// of the roll.
const ROD_RADIUS: f32 = 0.0065;

/// A knob on each end of each rod, turned: its profile, as how far out from
/// the end of the roll, m, and the radius there. A collar over the end of
/// the roll, a neck, a bulb and a point.
const KNOB: [(f32, f32); 9] = [
    (-0.001, 0.013),
    (0.003, 0.013),
    (0.005, 0.0068),
    (0.01, 0.007),
    (0.018, 0.012),
    (0.026, 0.0112),
    (0.033, 0.0064),
    (0.039, 0.0039),
    (0.042, 0.0),
];

/// The gold figure: the radius of its lines, how far their middles stand
/// off the sheet, m, and the dot at each point it names, flattened to the
/// sheet; none reaches through to the verso.
const LINE_RADIUS: f32 = 0.0017;
const LINE_LIFT: f32 = 0.0008;
const DOT_RADIUS: f32 = 0.0045;
const DOT_DEPTH: f32 = 0.0016;

/// Sides round a line of the figure, and segments round a dot, at the
/// finest; and the fewest each is made with at its coarsest.
const LINE_SIDES: u32 = 6;
const LEAST_LINE_SIDES: u32 = 4;
const DOT_SEGMENTS: u32 = 16;
const LEAST_DOT_SEGMENTS: u32 = 8;

/// The figure seen through the sheet from behind: thinner, and barely
/// standing off the verso, as the gold's light through backlit papyrus.
const THROUGH_RADIUS: f32 = 0.0011;
const THROUGH_LIFT: f32 = 0.0002;

/// The sillybos, the title tag hung from the end of a Greek roll: its
/// size, m, how far below the top of the left roll it hangs, the cord's
/// radius, and its dye (multiplying the papyrus): vermilion, the one spot
/// of the garden's colour on a thing of reason.
const TAG_WIDTH: f32 = 0.034;
const TAG_HEIGHT: f32 = 0.07;
const TAG_DROP: f32 = 0.016;
const TAG_CORD: f32 = 0.0011;
const TAG_DYE: Vector3<f32> = Vector3::new(0.9, 0.16, 0.07);
const CORD_COLOUR: Vector3<f32> = Vector3::new(0.32, 0.1, 0.05);

/// Which way the tag hangs from the roll's axis: out to the left and a
/// little forward, so it is seen from the front.
const TAG_OUT: Vector3<f32> = Vector3::new(-0.94, 0.0, 0.34);

/// Where the sheet is at `x` across it and `y` up it from its middle, m,
/// and which way its front faces.
pub fn sheet_at(x: f32, y: f32) -> (Vector3<f32>, Vector3<f32>) {
    let across = 2.0 * x / SHEET_WIDTH;
    let z = -BOW * (1.0 - across * across);
    let slope = 4.0 * BOW * across / SHEET_WIDTH;
    (
        Vector3::new(x, y, z),
        Vector3::new(-slope, 0.0, 1.0).normalize(),
    )
}

/// The rolls: where each one's axis stands, and its radius. Each meets the
/// sheet's end along the sheet, so the sheet runs on round it unbroken.
pub fn rolls() -> [(Vector3<f32>, f32); 2] {
    let roll = |x: f32, radius: f32| {
        let (end, front) = sheet_at(x, 0.0);
        (end - front * radius, radius)
    };
    [
        roll(-0.5 * SHEET_WIDTH, LEFT_ROLL),
        roll(0.5 * SHEET_WIDTH, RIGHT_ROLL),
    ]
}

/// The fewest columns the sheet is cut into at its coarsest: two would
/// fold it into a V. What a figure is laid on follows the sheet as meshed.
const LEAST_SHEET_COLUMNS: u32 = 4;

/// Where `x` across the sheet lies between its columns at a detail: the
/// two columns' `x` either side of it and how far between them it is.
fn between_columns(x: f32, columns: u32) -> (f32, f32, f32) {
    let share = ((x / SHEET_WIDTH + 0.5) * columns as f32).clamp(0.0, columns as f32);
    let column = share.floor().min(columns as f32 - 1.0);
    let at = |c: f32| (c / columns as f32 - 0.5) * SHEET_WIDTH;
    (at(column), at(column + 1.0), share - column)
}

/// Where the sheet as meshed in `columns` is at `x` across it and `y` up
/// it, and which way its front faces there: between two columns it runs
/// straight.
fn meshed_sheet_at(x: f32, y: f32, columns: u32) -> (Vector3<f32>, Vector3<f32>) {
    let (left, right, share) = between_columns(x, columns);
    let ((a, front_a), (b, front_b)) = (sheet_at(left, y), sheet_at(right, y));
    (a.lerp(&b, share), front_a.lerp(&front_b, share).normalize())
}

/// Columns of the sheet's mesh at `detail`: halved each step coarser,
/// never fewer than [`LEAST_SHEET_COLUMNS`].
fn sheet_columns(detail: Detail) -> u32 {
    detail.count(SHEET_COLUMNS, LEAST_SHEET_COLUMNS)
}

/// The first detail at which the sheet is cut into as few columns as it
/// will be.
fn coarsest_sheet() -> Detail {
    let mut detail = Detail::FINEST;
    while sheet_columns(detail) > LEAST_SHEET_COLUMNS {
        detail = detail.coarser();
    }
    detail
}

/// One of the paper's sheets, as `sheet` makes it in so many columns,
/// made at each detail in the columns the sheet has there.
fn paper(sheet: impl Fn(u32) -> Sheet + Send + Sync + 'static) -> ByDetail {
    ByDetail::new(coarsest_sheet(), move |detail| {
        sheet(sheet_columns(detail)).mesh()
    })
}

/// `x` across the sheet from its middle at `u` 0 to 1 from its left end.
fn across(u: f32) -> f32 {
    (u - 0.5) * SHEET_WIDTH
}

/// The sheet's front, the recto, its texture spanning it once: `u` from
/// left to right, `v` from top to bottom.
pub fn recto() -> ByDetail {
    paper(|columns| {
        Sheet::new(columns, 1, |at| {
            sheet_at(across(at.x), (0.5 - at.y) * SHEET_HEIGHT)
        })
    })
}

/// The back of the open sheet, from right to left as it is seen from
/// behind, in the verso's texture.
fn verso_back() -> ByDetail {
    paper(|columns| {
        Sheet::new(columns, 1, |at| {
            let (pos, front) = sheet_at(-across(at.x), (0.5 - at.y) * SHEET_HEIGHT);
            (pos - front * THICKNESS, -front)
        })
        .uv_scale(Vector2::new(SHEET_WIDTH, SHEET_HEIGHT) / VERSO_SPAN)
    })
}

/// The sheet's cut edge along its top (`up` +1) or bottom (-1), from its
/// front back through its thickness.
fn sheet_edge(up: f32) -> ByDetail {
    let y = 0.5 * SHEET_HEIGHT * up;
    paper(move |columns| {
        Sheet::new(columns, 1, move |at| {
            let (pos, front) = sheet_at(across(at.x), y);
            (pos - front * THICKNESS * at.y, Vector3::y() * up)
        })
        .uv_scale(Vector2::new(SHEET_WIDTH, THICKNESS) / VERSO_SPAN)
    })
}

/// The side of a roll about `axis` of `radius`: the verso, wound round,
/// a whole number of times.
fn roll_side(axis: Vector3<f32>, radius: f32) -> Sheet {
    let wraps = (TAU * radius / VERSO_SPAN).round().max(1.0);
    Sheet::new(ROLL_SIDES, 1, move |at| {
        let a = TAU * at.x;
        let out = Vector3::new(a.cos(), 0.0, a.sin());
        let y = (at.y - 0.5) * SHEET_HEIGHT;
        (axis + out * radius + Vector3::y() * y, out)
    })
    .uv_scale(Vector2::new(wraps, -SHEET_HEIGHT / VERSO_SPAN))
}

/// The end of a roll about `axis` of `radius`, `up` (+1) or down (-1):
/// the sheet's edge wound from the rod (`v` 0) out to the roll's side, in
/// rings fine enough to carry the spiral ([`Spiral`]). Made at its finest
/// at every detail: its rings are what carry the spiral.
fn roll_end(axis: Vector3<f32>, radius: f32, up: f32) -> ByDetail {
    let normal = Vector3::y() * up;
    let level = axis + normal * 0.5 * SHEET_HEIGHT;
    let rings = (((radius - ROD_RADIUS) / LAYER) * RINGS_PER_LAYER).ceil() as u32;
    let end = Sheet::new(ROLL_SIDES, rings, move |at| {
        let r = ROD_RADIUS + (radius - ROD_RADIUS) * at.y;
        let a = TAU * at.x;
        (level + Vector3::new(a.cos(), 0.0, a.sin()) * r, normal)
    })
    .uv_scale(Vector2::new(TAU * radius, radius - ROD_RADIUS) / VERSO_SPAN);
    ByDetail::new(Detail::FINEST, move |_| end.mesh())
}

/// The gap between two turns of the sheet in the end of a roll, shadowed
/// where one turn lies on the next. Marks only the rolls' ends.
pub struct Spiral;

impl Tint for Spiral {
    fn mark(&self, spot: &Spot) -> (Vector3<f32>, f32) {
        let end =
            spot.normal.y.abs() > 0.99 && (spot.pos.y.abs() - 0.5 * SHEET_HEIGHT).abs() < 1e-4;
        if !end {
            return (Vector3::repeat(1.0), 0.0);
        }
        for (axis, radius) in rolls() {
            let offset = spot.pos - axis;
            let r = offset.x.hypot(offset.z);
            if r < ROD_RADIUS - 1e-5 || r > radius - 1e-5 {
                continue;
            }
            let a = offset.z.atan2(offset.x).rem_euclid(TAU);
            let turn = ((radius - r) / LAYER + a / TAU).fract();
            let gap = (1.0 - (turn - 0.5).abs() / 0.25).clamp(0.0, 1.0);
            return (Vector3::repeat(1.0 - LAYER_GAP * gap), 1.0);
        }
        (Vector3::repeat(1.0), 0.0)
    }
}

/// The sillybos: a tag of papyrus dyed vermilion, hung from the end of the
/// roll about `axis` of `radius`, down its outside: its face (`inset` 0,
/// facing out) or its back (`inset` the sheet's thickness, facing in).
fn sillybos_face(axis: Vector3<f32>, radius: f32, inset: f32) -> Sheet {
    let out = TAG_OUT.normalize();
    let across = Vector3::y().cross(&out);
    let top = tag_top(axis, radius);
    let normal = if inset == 0.0 { out } else { -out };
    Sheet::new(1, 1, move |at| {
        let pos = top + across * ((2.0 * at.x - 1.0) * 0.5 * TAG_WIDTH)
            - Vector3::y() * (at.y * TAG_HEIGHT)
            - out * inset;
        (pos, normal)
    })
    .uv_scale(Vector2::new(2.0 * TAG_WIDTH, TAG_HEIGHT) / VERSO_SPAN)
    .colour(Colour::new(TAG_DYE.x, TAG_DYE.y, TAG_DYE.z, 1.0))
}

/// The middle of the top of the sillybos hung from the roll about `axis`
/// of `radius`.
fn tag_top(axis: Vector3<f32>, radius: f32) -> Vector3<f32> {
    axis + TAG_OUT.normalize() * (radius + 0.002 + THICKNESS)
        + Vector3::y() * (0.5 * SHEET_HEIGHT - TAG_DROP)
}

/// The sillybos' cord: from the tag's top, up over the end of the roll,
/// to the rod.
fn sillybos_cord(axis: Vector3<f32>, radius: f32) -> Sweep {
    let out = TAG_OUT.normalize();
    let rod = axis + Vector3::y() * (0.5 * SHEET_HEIGHT + 0.003);
    let path = vec![
        (tag_top(axis, radius) + out * 0.0008, TAG_CORD),
        (
            axis + out * (radius + 0.002) + Vector3::y() * (0.5 * SHEET_HEIGHT + 0.002),
            TAG_CORD,
        ),
        (rod + out * (radius * 0.5), TAG_CORD),
        (rod + out * 0.012, TAG_CORD),
    ];
    Sweep::through(path).sides(5).rings(3).colour(Colour::new(
        CORD_COLOUR.x,
        CORD_COLOUR.y,
        CORD_COLOUR.z,
        1.0,
    ))
}

/// `part` with the verso in `slot`: the back and the cut edges of the
/// sheet, the rolls and the spiral in the end of each, and the sillybos
/// hung from the left roll, all in the verso's papyrus.
pub fn with_verso(part: Part, slot: Slot) -> Part {
    let mut part = part
        .shape(verso_back(), slot)
        .shape(sheet_edge(1.0), slot)
        .shape(sheet_edge(-1.0), slot);
    for (axis, radius) in rolls() {
        part = part.shape(roll_side(axis, radius), slot);
        for up in [1.0, -1.0] {
            part = part.shape(roll_end(axis, radius, up), slot);
        }
    }
    let [(left, left_radius), _] = rolls();
    part.shape(sillybos_face(left, left_radius, 0.0), slot)
        .shape(sillybos_face(left, left_radius, THICKNESS), slot)
        .shape(sillybos_cord(left, left_radius), slot)
        .tint(slot, Spiral)
}

/// The knobs on the rods' ends, gilt and turned.
pub fn knobs() -> Vec<Sweep> {
    let gold = Colour::new(GOLD.x, GOLD.y, GOLD.z, 1.0);
    let mut knobs = Vec::new();
    for (axis, _) in rolls() {
        for up in [1.0, -1.0] {
            let end = axis + Vector3::new(0.0, up * 0.5 * SHEET_HEIGHT, 0.0);
            let profile = KNOB
                .iter()
                .map(|&(out, radius)| (end + Vector3::new(0.0, up * out, 0.0), radius))
                .collect();
            knobs.push(Sweep::through(profile).sides(20).rings(3).colour(gold));
        }
    }
    knobs
}

/// Which face of the sheet a figure is laid on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Face {
    /// The recto, in gold, with a dot at every point the figure names.
    Recto,
    /// The verso: the recto's gold seen through the sheet, so the figure is
    /// never lost as the scroll turns its back.
    Verso,
}

/// `figure` laid on `face` of the sheet, in its square in the sheet's
/// middle, on the sheet as it is meshed at each detail, so the two coarsen
/// together: a sweep along each stroke, and on the recto a dot at each
/// named point, each with fewer sides the coarser.
pub fn figure_shape(figure: Figure, face: Face) -> ByDetail {
    let figure = Arc::new(figure);
    let make = move |detail: Detail| {
        let columns = sheet_columns(detail);
        let (radius, lift) = match face {
            Face::Recto => (LINE_RADIUS, LINE_LIFT),
            Face::Verso => (THROUGH_RADIUS, THROUGH_LIFT),
        };
        let on_sheet = |p: Vector2<f32>| {
            let half = 0.5 * FIGURE_SIZE;
            let (pos, front) = meshed_sheet_at(p.x * half, p.y * half, columns);
            match face {
                Face::Recto => pos + front * lift,
                Face::Verso => pos - front * (THICKNESS + lift),
            }
        };
        let gold = Colour::new(GOLD.x, GOLD.y, GOLD.z, 1.0);
        let mut mesh = Mesh::default();
        for stroke in &figure.strokes {
            let path = stroke_path(stroke, detail, columns);
            let sweep = Sweep::through(path.into_iter().map(|p| (on_sheet(p), radius)).collect())
                .sides(detail.count(LINE_SIDES, LEAST_LINE_SIDES))
                .rings(1)
                .colour(gold);
            mesh.append(sweep.mesh());
        }
        if face == Face::Recto {
            let bead = Colour::new(GOLD_BEAD.x, GOLD_BEAD.y, GOLD_BEAD.z, 1.0);
            for &point in &figure.points {
                let at = on_sheet(point);
                let dot = Ellipsoid::new((DOT_RADIUS, DOT_RADIUS, DOT_DEPTH), (at.x, at.y, at.z));
                let segments = detail.count(DOT_SEGMENTS, LEAST_DOT_SEGMENTS);
                mesh.append(Ovoid::new(dot, bead).segments(segments).mesh());
            }
        }
        mesh
    };
    ByDetail::new(coarsest_sheet(), make)
}

/// The points a stroke (in the figure's square, -1 to 1) is laid through at
/// `detail`: every so many of its own, fewer the coarser, with its last,
/// and wherever it crosses from one column of the sheet as meshed in
/// `columns` to the next, so that it lies along the sheet's facets.
fn stroke_path(stroke: &[Vector2<f32>], detail: Detail, columns: u32) -> Vec<Vector2<f32>> {
    let step = detail.factor() as usize;
    let mut kept: Vec<Vector2<f32>> = stroke.iter().step_by(step).copied().collect();
    if !(stroke.len() - 1).is_multiple_of(step) {
        kept.extend(stroke.last());
    }
    let half = 0.5 * FIGURE_SIZE;
    let mut path = vec![kept[0]];
    for pair in kept.windows(2) {
        let (from, to) = (pair[0].x * half, pair[1].x * half);
        let mut crossings: Vec<f32> = (1..columns)
            .map(|column| (column as f32 / columns as f32 - 0.5) * SHEET_WIDTH)
            .filter(|&x| (x - from) * (x - to) < 0.0)
            .map(|x| (x - from) / (to - from))
            .collect();
        crossings.sort_by(f32::total_cmp);
        path.extend(crossings.into_iter().map(|t| pair[0].lerp(&pair[1], t)));
        path.push(pair[1]);
    }
    path
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shape::OwnLevels;

    /// The rolls meet the sheet's ends along it: each end lies on its
    /// roll, and the sheet runs on square to the radius there.
    #[test]
    fn the_sheet_runs_onto_its_rolls() {
        for ((axis, radius), x) in rolls().into_iter().zip([-0.5, 0.5]) {
            let (end, front) = sheet_at(x * SHEET_WIDTH, 0.0);
            assert!(((end - axis).norm() - radius).abs() < 1e-5);
            assert!((end - axis).normalize().dot(&front) > 1.0 - 1e-5);
        }
    }

    /// The figure is laid on the sheet as the sheet is meshed: at every
    /// detail, the recto has the columns the figure counts on.
    #[test]
    fn the_figure_follows_the_sheet_as_meshed() {
        for detail in recto().coarsest().up_to() {
            let mesh = recto().mesh_at(detail);
            assert_eq!(
                mesh.vertices.len() as u32,
                (sheet_columns(detail) + 1) * 2,
                "{detail:?}"
            );
            for vertex in &mesh.vertices {
                let (on, _) = meshed_sheet_at(vertex.pos.x, vertex.pos.y, sheet_columns(detail));
                assert!((vertex.pos - on).norm() < 1e-5, "{detail:?}");
            }
        }
    }

    /// Each face's gold stays on its face at every detail: nothing of the
    /// figure reaches through the sheet, as meshed there, to the other.
    #[test]
    fn the_figure_stays_on_its_face() {
        for proposition in crate::app::spawnables::Proposition::ALL {
            let figure = proposition.figure();
            for detail in recto().coarsest().up_to() {
                let columns = sheet_columns(detail);
                let depths = |face| {
                    figure_shape(figure.clone(), face)
                        .mesh_at(detail)
                        .vertices
                        .iter()
                        .map(|vertex| {
                            let (on, front) = meshed_sheet_at(vertex.pos.x, vertex.pos.y, columns);
                            (vertex.pos - on).dot(&front)
                        })
                        .collect::<Vec<f32>>()
                };
                assert!(
                    depths(Face::Recto).iter().all(|&d| d > -THICKNESS),
                    "{proposition:?} at {detail:?}"
                );
                assert!(
                    depths(Face::Verso).iter().all(|&d| d < 0.0),
                    "{proposition:?} at {detail:?}"
                );
            }
        }
    }

    /// The figure lies within the space the script leaves it.
    #[test]
    fn the_figure_square_fits_between_the_rolls() {
        let [(left, left_radius), (right, right_radius)] = rolls();
        assert!(left.x + left_radius < -0.5 * FIGURE_SIZE);
        assert!(right.x - right_radius > 0.5 * FIGURE_SIZE);
        assert!(FIGURE_SIZE < SHEET_HEIGHT);
    }

    /// The spiral marks the ends of the rolls and nothing else.
    #[test]
    fn the_spiral_marks_only_the_rolls_ends() {
        let [(axis, radius), _] = rolls();
        let end = Spot {
            pos: axis + Vector3::new(0.5 * radius, 0.5 * SHEET_HEIGHT, 0.0),
            normal: Vector3::y(),
            open: 1.0,
        };
        assert_eq!(Spiral.mark(&end).1, 1.0);
        let side = Spot {
            normal: Vector3::x(),
            ..end
        };
        assert_eq!(Spiral.mark(&side).1, 0.0);
        let middle = Spot {
            pos: Vector3::new(0.0, 0.5 * SHEET_HEIGHT, 0.0),
            ..end
        };
        assert_eq!(Spiral.mark(&middle).1, 0.0);
    }
}
