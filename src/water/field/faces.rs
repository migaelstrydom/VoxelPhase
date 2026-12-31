//! Faces: where two cells meet, and where a cell meets the edge of the world.
//!
//! A face joins two spans in orthogonally adjacent columns whose air
//! intervals overlap, the span graph's own rule. Momentum lives on faces,
//! volume in cells: the solver integrates the discharge per metre over each
//! face, kept beside the faces by chunk (`ChunkFlow`), since the faces
//! themselves change only when an edit lays them again.

use crate::water::geometry::{
    saddle, Span, SpanChunkCoord, SpanGraph, SpanIndex, SpanRef, Step, ORTHOGONAL,
};

use super::cells::FieldCells;
use super::ground::ChunkGround;
use rustc_hash::{FxHashMap, FxHashSet};

/// Horizontal axis a face is normal to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Axis {
    X,
    Z,
}

/// The face between a cell and its neighbour on the + side.
#[derive(Debug, Clone, Copy)]
pub struct Face {
    /// The owning cell, by flat index in its chunk.
    pub a: u32,
    /// The neighbour, anywhere in the graph.
    pub b: SpanIndex,
    pub axis: Axis,
    /// Bottom of the opening between the two spans, for the water running
    /// through it (`opening_floor`).
    pub floor: f32,
    /// Top of the opening: the lower ceiling.
    pub roof: f32,
    /// The face into `a` on the same axis, if there is one.
    pub behind: Option<FaceRef>,
    /// The face out of `b` on the same axis, if there is one.
    pub ahead: Option<FaceRef>,
}

/// How a cell's water stands beside a face.
#[derive(Debug, Clone, Copy)]
pub struct Standing {
    pub surface: f64,
    pub depth: f64,
}

impl Face {
    /// How deep water flows through it, m, standing as `own` in its owner and
    /// as `across` beyond: from its floor to the higher of the two surfaces,
    /// under its roof. Where that side's bed lies over its floor, it is no
    /// deeper than the water there: a film runs through a dip as a film.
    pub fn flow_depth(&self, own: Standing, across: Standing) -> f32 {
        let higher = if own.surface >= across.surface {
            own
        } else {
            across
        };
        ((higher.surface as f32).min(self.roof) - self.floor).min(higher.depth as f32)
    }
}

/// The water over a face while it falls rather than runs on into the cell
/// across: it goes into the air, and its fall (`super::falls`) brings it
/// down where and when its arc does.
#[derive(Debug, Clone, PartialEq)]
pub struct Flight {
    /// The face whose water it is, by its place in its chunk's list.
    pub face: u32,
    /// Whether the water falls from the face's owning cell, `a`; from `b`
    /// otherwise. Water going the other way runs across as on any face.
    pub from_owner: bool,
    /// What has gone over the face since its fall last took it, m³.
    pub aloft: f64,
    /// The most that may go over it before its fall next takes it, m³: what
    /// has room to come down where the fall lands. Without end where it
    /// lands under open sky.
    pub room: f64,
}

/// The momentum falling water lands with, on a face beside where it lands.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Push {
    pub face: FaceRef,
    /// How fast it raises the face's discharge, m²/s²; positive from the
    /// face's `a` to its `b`.
    pub rate: f32,
    /// The fastest it drives the face's water, m/s, signed as `rate` is:
    /// water already running that fast is left alone.
    pub speed: f32,
}

/// A face, by its owning chunk's slot and its place in that chunk's list.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct FaceRef {
    pub slot: u32,
    pub index: u32,
}

/// A face through which a cell's water leaves the field. On a map with a
/// sea, a closed edge is a wall below sea level, so the sea along it stays
/// in, and drains to the void above it, so a river still falls off the map.
#[derive(Debug, Clone, Copy)]
pub struct BoundaryFace {
    pub cell: u32,
    pub axis: Axis,
    /// +1 where the outside lies on the + side of the cell, −1 on the − side.
    pub outward: f32,
    /// The water level outside: the sea's, or `None` for the void, which
    /// takes whatever reaches it.
    pub outside: Option<f32>,
}

/// A face that reaches into a chunk from the one that owns it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Inbound {
    pub face: FaceRef,
    /// The cell it reaches (the face's `b`), by flat index in the chunk it
    /// reaches into.
    pub cell: u32,
}

/// The sea beyond the map's open edges, as the faces need it.
#[derive(Debug, Clone, Copy)]
pub struct SeaBoundary {
    pub level: f32,
    /// Whether the map's edge in each orthogonal direction, in `ORTHOGONAL`
    /// order (+x, +z, −x, −z), opens onto the sea.
    pub open: [bool; 4],
}

/// What a cell standing on `bed` at the map's edge in `direction` (an
/// index into `ORTHOGONAL`) lets its water out to: the sea's level, or
/// `Some(None)` for the void; `None` where the edge is a wall below sea level.
pub fn past_edge(sea: Option<SeaBoundary>, direction: usize, bed: f32) -> Option<Option<f32>> {
    let outside = sea.filter(|sea| sea.open[direction]).map(|sea| sea.level);
    let walled = outside.is_none() && sea.is_some_and(|sea| bed < sea.level);
    (!walled).then_some(outside)
}

/// The axis and sign of an orthogonal step.
fn axis_of(step: Step) -> (Axis, f32) {
    match (step.di, step.dk) {
        (1, 0) => (Axis::X, 1.0),
        (-1, 0) => (Axis::X, -1.0),
        (0, 1) => (Axis::Z, 1.0),
        _ => (Axis::Z, -1.0),
    }
}

/// How high an opening a dip in the ground makes for water to run through, as
/// a share of its height at its deepest: it lies under less than half of its
/// column, and is half as deep on average.
pub(super) const DIP_OPENS: f32 = 0.25;

/// The bottom of the opening between two spans joined at `saddle`, for the
/// water running through it: the higher of their beds, the floor under most
/// of each column. Where the lower ceiling comes down so near that floor, or
/// below it, that the dip down to the saddle leaves the water more room, that
/// is what it has.
fn opening_floor(here: &Span, there: &Span, saddle: f32) -> f32 {
    let usual = here.bed.max(there.bed);
    let roof = here.ceiling.min(there.ceiling);
    if roof.is_infinite() {
        usual
    } else {
        usual.min(roof - DIP_OPENS * (roof - saddle))
    }
}

/// Lay a chunk's faces from the graph as it stands, no water running over
/// them. The chunk's cells must already mirror the graph's spans, and so must
/// every neighbour's.
pub fn lay_faces(cells: &mut FieldCells, slot: usize, graph: &SpanGraph, sea: Option<SeaBoundary>) {
    let chunk = &mut cells.ground[slot];
    let coord = chunk.coord;
    let mut faces = Vec::new();
    let mut boundary = Vec::new();
    for (flat, (local, ordinal)) in chunk.cell_columns().enumerate() {
        let column = coord.column(local);
        let here = *graph.span(SpanRef::key(column, ordinal));
        for (direction, step) in ORTHOGONAL.iter().enumerate() {
            let next = column.offset(step.di, step.dk);
            let (axis, sign) = axis_of(*step);
            if !graph.contains_column(next) || graph.spans(next).is_empty() {
                let Some(outside) = past_edge(sea, direction, here.bed) else {
                    continue;
                };
                boundary.push(BoundaryFace {
                    cell: flat as u32,
                    axis,
                    outward: sign,
                    outside,
                });
                continue;
            }
            if sign < 0.0 {
                continue;
            }
            for (other, there) in graph.spans(next).iter().enumerate() {
                let Some(saddle) = saddle(&here, there) else {
                    continue;
                };
                let b = graph
                    .index_of(SpanRef::key(next, other as u8))
                    .expect("a span the graph just listed");
                faces.push(Face {
                    a: flat as u32,
                    b,
                    axis,
                    floor: opening_floor(&here, there, saddle),
                    roof: here.ceiling.min(there.ceiling),
                    behind: None,
                    ahead: None,
                });
            }
        }
    }
    cells.flow[slot].relay(faces.len(), boundary.len());
    chunk.faces = faces;
    chunk.boundary = boundary;
}

/// Link each face of the chunks in `slots` to the faces behind and ahead of
/// it on its axis, and list for each of those chunks the faces that reach into
/// it. Every chunk's faces must already be laid.
pub fn link_faces(cells: &mut FieldCells, slots: &[usize]) {
    let mut outgoing: FxHashMap<(u32, u32, Axis), u32> = FxHashMap::default();
    let mut incoming: FxHashMap<(u32, u32, Axis), FaceRef> = FxHashMap::default();
    let mut indexed: FxHashSet<usize> = FxHashSet::default();
    for &slot in slots {
        let coord = cells.ground[slot].coord;
        let near = [
            (coord.x, coord.z),
            (coord.x - 1, coord.z),
            (coord.x, coord.z - 1),
            (coord.x + 1, coord.z),
            (coord.x, coord.z + 1),
        ];
        for (x, z) in near {
            let Some(s) = cells.slot_of(SpanChunkCoord { x, z }) else {
                continue;
            };
            if !indexed.insert(s) {
                continue;
            }
            for (index, face) in cells.ground[s].faces.iter().enumerate() {
                let here = FaceRef {
                    slot: s as u32,
                    index: index as u32,
                };
                outgoing
                    .entry((s as u32, face.a, face.axis))
                    .or_insert(index as u32);
                incoming
                    .entry((face.b.slot, face.b.flat, face.axis))
                    .or_insert(here);
            }
        }
    }
    for &slot in slots {
        let mut faces = std::mem::take(&mut cells.ground[slot].faces);
        for face in &mut faces {
            face.behind = incoming.get(&(slot as u32, face.a, face.axis)).copied();
            face.ahead = outgoing
                .get(&(face.b.slot, face.b.flat, face.axis))
                .map(|&index| FaceRef {
                    slot: face.b.slot,
                    index,
                });
        }
        cells.ground[slot].faces = faces;
    }
    for &slot in slots {
        cells.ground[slot].inbound = inbound(cells, slot);
        cells.ground[slot].crowd = crowd(&cells.ground[slot], slot);
    }
}

/// The most faces any one cell of `ground`, the chunk in `slot`, has.
fn crowd(ground: &ChunkGround, slot: usize) -> u32 {
    let mut faces = vec![0; ground.len()];
    for face in &ground.faces {
        faces[face.a as usize] += 1;
        if face.b.slot as usize == slot {
            faces[face.b.flat as usize] += 1;
        }
    }
    let inbound = ground.inbound.iter().map(|inbound| inbound.cell);
    for cell in inbound.chain(ground.boundary.iter().map(|face| face.cell)) {
        faces[cell as usize] += 1;
    }
    faces.into_iter().max().unwrap_or(0)
}

/// The faces of the chunks to `slot`'s −z and −x that reach into it.
fn inbound(cells: &FieldCells, slot: usize) -> Vec<Inbound> {
    let coord = cells.ground[slot].coord;
    let owners = [(0, -1), (-1, 0)].map(|(x, z)| SpanChunkCoord {
        x: coord.x + x,
        z: coord.z + z,
    });
    (owners.into_iter())
        .filter_map(|owner| cells.slot_of(owner))
        .flat_map(|owner| {
            let faces = cells.ground[owner].faces.iter().enumerate();
            faces
                .filter(|(_, face)| face.b.slot as usize == slot)
                .map(move |(index, face)| Inbound {
                    face: FaceRef {
                        slot: owner as u32,
                        index: index as u32,
                    },
                    cell: face.b.flat,
                })
        })
        .collect()
}

/// The face between two cells, whichever of them owns it, if they share
/// one.
pub fn face_between(cells: &FieldCells, one: SpanIndex, other: SpanIndex) -> Option<FaceRef> {
    owned_face(cells, one, other).or_else(|| owned_face(cells, other, one))
}

/// The face `owner` owns to the cell `across` it.
pub(super) fn owned_face(
    cells: &FieldCells,
    owner: SpanIndex,
    across: SpanIndex,
) -> Option<FaceRef> {
    // A chunk's faces lie in the order of their owners.
    let faces = &cells.ground[owner.slot as usize].faces;
    let first = faces.partition_point(|face| face.a < owner.flat);
    faces[first..]
        .iter()
        .take_while(|face| face.a == owner.flat)
        .position(|face| face.b == across)
        .map(|at| FaceRef {
            slot: owner.slot,
            index: (first + at) as u32,
        })
}

/// The chunks whose faces reach into `coord`: itself and its −x and −z
/// neighbours, which own the faces on its − edges.
pub fn face_owners(coord: SpanChunkCoord) -> [SpanChunkCoord; 3] {
    [
        coord,
        SpanChunkCoord {
            x: coord.x - 1,
            z: coord.z,
        },
        SpanChunkCoord {
            x: coord.x,
            z: coord.z - 1,
        },
    ]
}
