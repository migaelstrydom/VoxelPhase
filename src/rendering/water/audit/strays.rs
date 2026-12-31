//! Is any water drawn where none is?
//!
//! The mesh is built from the field by rules of its own (`field_mesher`,
//! `curtain`), and a rule gone wrong draws water the field does not have: a
//! curtain flung up a dam's face to the ground above its hole, a surface
//! ramped up to a roof. This reads the mesh's vertices alone and asks only
//! what holds of any drawing of the field's water:
//!
//! - every triangle is of vertices the mesh has;
//! - every vertex is finite;
//! - a surface vertex under water stands no higher than the water near it;
//! - a curtain's vertex stands no higher than the lip its water left, or
//!   a jet's than the top of its arc.

use nalgebra::{Point3, Vector2};

use crate::water::geometry::{Column, COLUMN_SIZE};
use crate::water::WaterWorld;
use crate::water::GRAVITY;

use crate::rendering::water::river_mesh::RiverMesh;
use crate::rendering::water::vertex::{FallVertex, RiverVertex};

/// How far over the water near it a surface vertex may stand, m: the
/// surface between two cells is drawn on a slope.
const SLACK: f32 = 0.5;

/// How far over its fall's lip a curtain's vertex may stand, m. A fall's
/// lip is the middle of its edge, and its curtain hangs from the corners
/// at the edge's ends, which stand higher where the surface slopes steeply
/// along it: 1.6 m, for a frame, where a blast threw up a column of water
/// beside a thin fall in W4.
const LIP_SLACK: f32 = 2.0;

/// Depth below which a surface vertex is not asked about, m: the draw cuts
/// the surface off at its shore.
const SHORE: f32 = 0.05;

/// Columns out from a surface vertex that its water is looked for in.
const NEAR: i32 = 2;

/// How far from where a curtain's vertex says its water left the lip of
/// the fall it is drawn for may lie, m.
const SAME_LIP: f32 = 0.8;

/// What a stray vertex is part of.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Drawn {
    Surface,
    Fall,
}

/// A vertex drawn where the field has no water.
#[derive(Debug, Clone, Copy)]
pub struct Stray {
    pub drawn: Drawn,
    pub at: Point3<f32>,
    /// How far over the water near it, or the lip it left, it stands, m:
    /// not finite for a vertex that is not.
    pub over: f32,
}

/// Whether every index of `mesh` is of a vertex it has.
pub fn indexed_within(mesh: &RiverMesh) -> bool {
    let within = |indices: &[u32], count: usize| indices.iter().all(|&i| (i as usize) < count);
    within(&mesh.indices, mesh.vertices.len()) && within(&mesh.fall_indices, mesh.falls.len())
}

/// The vertex of `mesh` that strays furthest from `water`'s field, if any
/// does.
pub fn worst_stray(mesh: &RiverMesh, water: &WaterWorld) -> Option<Stray> {
    let surface = drawn_vertices(&mesh.indices, &mesh.vertices)
        .into_iter()
        .filter_map(|vertex| surface_stray(vertex, water));
    let falls = drawn_vertices(&mesh.fall_indices, &mesh.falls)
        .into_iter()
        .filter_map(|vertex| fall_stray(vertex, water));
    surface
        .chain(falls)
        .max_by(|a, b| key(a.over).total_cmp(&key(b.over)))
}

/// A stray's distance as a key to sort by: a vertex that is not finite is
/// the furthest.
fn key(over: f32) -> f32 {
    if over.is_finite() {
        over
    } else {
        f32::INFINITY
    }
}

/// The `vertices` that triangles `indices` draw, each once.
fn drawn_vertices<'a, V>(indices: &[u32], vertices: &'a [V]) -> Vec<&'a V> {
    let mut drawn = vec![false; vertices.len()];
    for &index in indices {
        if let Some(drawn) = drawn.get_mut(index as usize) {
            *drawn = true;
        }
    }
    (vertices.iter().zip(drawn))
        .filter(|(_, drawn)| *drawn)
        .map(|(vertex, _)| vertex)
        .collect()
}

/// How far a vertex of the surface stands over the water near it.
fn surface_stray(vertex: &RiverVertex, water: &WaterWorld) -> Option<Stray> {
    let RiverVertex {
        xz,
        surface,
        depth,
        flow,
        foam,
    } = vertex;
    let at = Point3::new(xz.x, *surface, xz.y);
    let finite = (at.iter().chain([depth, foam]).chain(flow.iter())).all(|v| v.is_finite());
    let stray = |over| Stray {
        drawn: Drawn::Surface,
        at,
        over,
    };
    if !finite {
        return Some(stray(f32::NAN));
    }
    if *depth <= SHORE {
        return None;
    }
    let over = surface - stands_near(water, *xz)?;
    (over > SLACK).then(|| stray(over))
}

/// How far a vertex of falling water stands over the lip it left, and over the
/// water near that. It is drawn as a body round its arc, half as thick again
/// over it as the water is there.
fn fall_stray(vertex: &FallVertex, water: &WaterWorld) -> Option<Stray> {
    let FallVertex {
        position,
        hung,
        lip,
        face,
        sheet,
        normal,
        pour,
        fray,
        air,
        life: _,
    } = vertex;
    let finite = (position.iter().chain(hung.iter()).chain(lip.iter()))
        .chain(face.iter())
        .chain(sheet.iter())
        .chain(normal.iter())
        .chain([pour, fray, air])
        .all(|v| v.is_finite());
    let stray = |over| Stray {
        drawn: Drawn::Fall,
        at: *position,
        over,
    };
    if !finite {
        return Some(stray(f32::NAN));
    }
    // Its top hangs from the surface it leaves, which is drawn up to deeper
    // water beside it.
    let beside = stands_near(water, *lip).unwrap_or(f32::NEG_INFINITY);
    let top = lip_of(water, *lip)?.max(beside);
    let over = position.y - (top + 0.5 * sheet.w);
    (over > LIP_SLACK).then(|| stray(over))
}

/// The highest that water stands within `NEAR` columns of a point, in the
/// field or as it was last drawn.
fn stands_near(water: &WaterWorld, xz: Vector2<f32>) -> Option<f32> {
    let field = water.field();
    let (graph, cells) = (field.graph(), field.cells());
    let middle = Column::containing(xz.x - 0.5 * COLUMN_SIZE, xz.y - 0.5 * COLUMN_SIZE);
    let columns = (-NEAR + 1..=NEAR)
        .flat_map(|di| (-NEAR + 1..=NEAR).map(move |dk| middle.offset(di, dk)))
        .filter(|&column| graph.contains_column(column));
    columns
        .flat_map(|column| {
            let spans = 0..graph.spans(column).len();
            spans.filter_map(move |ordinal| cells.index(graph, column, ordinal as u8))
        })
        .filter_map(|cell| {
            let was = water.drawn().cell(cell).depth;
            let depth = (cells.depth(cell) as f32).max(was);
            (depth > 0.0).then(|| cells.bed(cell) + depth)
        })
        .reduce(f32::max)
}

/// The highest that falling water which left within `SAME_LIP` of `left`,
/// level, begins or rises: the lip of a fall, or the top of a spring's or
/// pump's jet, which may be thrown upward. None where nothing leaves from
/// there: a curtain whose fall is gone.
fn lip_of(water: &WaterWorld, left: Vector2<f32>) -> Option<f32> {
    let field = water.field();
    let near = |x: f32, z: f32| (Vector2::new(x, z) - left).norm() <= SAME_LIP;
    let falls = (field.falls().iter())
        .filter(|fall| near(fall.lip.x, fall.lip.z))
        .map(|fall| fall.lip.y);
    let jets = (field.jets())
        .filter(|jet| near(jet.origin.x, jet.origin.z))
        .map(|jet| jet.origin.y + jet.velocity.y.max(0.0).powi(2) / (2.0 * GRAVITY));
    falls.chain(jets).reduce(f32::max)
}
