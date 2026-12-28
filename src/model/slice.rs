//! Slicing a mesh with a plane, and closing the hole the slice leaves.
//!
//! ```text
//!   mesh ──slice(plane)──▶ kept: what lies behind the plane, its triangles
//!                                clipped where the plane crosses them
//!                          rim:  the edges the clipping left on the plane
//!   rim ──cap(normal)────▶ the rim's edges chained into loops, and a face
//!                          over each solid's, less its hollows
//!   mesh ──sever(plane)──▶ lump: the pieces ahead of the plane that were
//!                                chosen, each one that hangs together
//!                          rest: everything else, in one mesh
//!                          rim:  the edges round the holes left in `rest`
//! ```
//!
//! A mesh that encloses a solid, sliced and capped, encloses what is left of
//! the solid: that is how a piece broken off a carved thing keeps its
//! carving. The mesh need not be convex, and may be several closed surfaces
//! that run through one another; each gets its own cap, whatever the outline
//! of its cross-section. A hollow inside it is left open: a shell cut
//! through shows the thickness of its wall and no more. Which loop is a
//! hollow's is told by the way the mesh is wound, the surface of a hollow
//! facing into it.

use nalgebra::{Vector2, Vector3};
use rustc_hash::{FxHashMap, FxHashSet};

use super::mesh::Mesh;
use super::parts::MeshPrimitive;
use crate::geometry::Together;
use crate::rendering::vertex::Vertex;

/// Distance from the plane within which a vertex counts as on it, m.
const ON_PLANE: f32 = 1.0e-6;

/// How far apart the end of one rim edge and the start of the next may be
/// and still be joined, as a share of the rim's extent. Edges of one surface
/// meet exactly; this joins a loop across a seam whose two sides were not
/// made at quite the same place.
const RIM_GAP: f32 = 1.0e-3;

/// An edge left on the cutting plane, from its start to its end: with the
/// plane's normal towards the eye, a mesh wound outward has its solid on
/// the edge's left.
pub type RimEdge = [Vector3<f32>; 2];

/// What a plane leaves of a mesh.
pub struct Slice {
    /// The mesh behind the plane.
    pub kept: MeshPrimitive,
    /// The edges the cut left on the plane, in no order.
    pub rim: Vec<RimEdge>,
}

/// The part of `mesh` behind the plane `normal · x = offset`: where
/// `normal · x` is no more than `offset`.
pub fn slice(mesh: &MeshPrimitive, normal: Vector3<f32>, offset: f32) -> Slice {
    let ahead: Vec<f32> = mesh
        .vertices
        .iter()
        .map(|vertex| {
            let ahead = normal.dot(&vertex.pos) - offset;
            if ahead.abs() <= ON_PLANE {
                0.0
            } else {
                ahead
            }
        })
        .collect();

    let mut kept = Kept::new(mesh, &ahead);
    let mut rim = Vec::new();
    for triangle in mesh.indices.chunks_exact(3) {
        // The triangle clipped to the plane's back: its corners there, and a
        // new corner wherever one of its edges crosses.
        let mut corners: Vec<(u32, bool)> = Vec::with_capacity(4);
        for k in 0..3 {
            let (from, to) = (triangle[k], triangle[(k + 1) % 3]);
            let (here, there) = (ahead[from as usize], ahead[to as usize]);
            if here <= 0.0 {
                corners.push((kept.corner(from), here == 0.0));
            }
            if here * there < 0.0 {
                corners.push((kept.crossing(from, to), true));
            }
        }
        if corners.len() < 3 {
            continue;
        }
        for k in 1..corners.len() - 1 {
            kept.mesh
                .indices
                .extend([corners[0].0, corners[k].0, corners[k + 1].0]);
        }
        // Two corners on the plane are an edge of the hole; three are a
        // triangle lying in the plane, which bounds nothing. Round the
        // clipped triangle the edge runs one way, and round the hole the
        // other.
        let on_plane: Vec<usize> = (0..corners.len()).filter(|&k| corners[k].1).collect();
        if let [first, second] = on_plane[..] {
            let (start, end) = if second == first + 1 {
                (second, first)
            } else {
                (first, second)
            };
            let at = |k: usize| kept.mesh.vertices[corners[k].0 as usize].pos;
            if at(start) != at(end) {
                rim.push([at(start), at(end)]);
            }
        }
    }
    Slice {
        kept: kept.mesh,
        rim,
    }
}

/// What cutting a lump off a mesh leaves.
pub struct Severed {
    /// What was cut off.
    pub lump: MeshPrimitive,
    /// Everything else: the mesh behind the plane, and what lay ahead of
    /// it and was not taken.
    pub rest: MeshPrimitive,
    /// The edges the cut left on the plane round the holes in `rest`, in
    /// no order. The lump's own are these, each turned end for end.
    pub rim: Vec<RimEdge>,
}

/// `mesh` with a lump cut off it at the plane `normal · x = offset`. What
/// lies ahead of the plane falls into pieces, each hanging together there;
/// `takes` is asked of each, by its corners, whether it is of the lump.
///
/// For a limb cut off at its neck, when the plane goes on through other
/// things that are to stay as they are: those are left in `rest`, uncut
/// to the eye (their triangles are split along the plane, and meet there
/// exactly).
pub fn sever(
    mesh: &MeshPrimitive,
    normal: Vector3<f32>,
    offset: f32,
    takes: impl Fn(&[Vector3<f32>]) -> bool,
) -> Severed {
    let ahead = slice(mesh, -normal, -offset);
    let behind = slice(mesh, normal, offset);
    // Vertices at one place are one corner, however many a seam left there.
    let mut places: FxHashMap<[u32; 3], usize> = FxHashMap::default();
    let mut corners: Vec<Vector3<f32>> = Vec::new();
    let place: Vec<usize> = ahead
        .kept
        .vertices
        .iter()
        .map(|vertex| {
            *places.entry(place_of(vertex.pos)).or_insert_with(|| {
                corners.push(vertex.pos);
                corners.len() - 1
            })
        })
        .collect();
    let mut hanging = Together::new(corners.len());
    for triangle in ahead.kept.indices.chunks_exact(3) {
        hanging.join(place[triangle[0] as usize], place[triangle[1] as usize]);
        hanging.join(place[triangle[1] as usize], place[triangle[2] as usize]);
    }
    let mut pieces: FxHashMap<usize, Vec<Vector3<f32>>> = FxHashMap::default();
    for (corner, at) in corners.iter().enumerate() {
        pieces.entry(hanging.piece(corner)).or_default().push(*at);
    }
    let taken: FxHashSet<usize> = pieces
        .iter()
        .filter(|(_, corners)| takes(corners))
        .map(|(piece, _)| *piece)
        .collect();
    let mut of_lump =
        |vertex: u32| -> bool { taken.contains(&hanging.piece(place[vertex as usize])) };
    let lump_triangles: Vec<bool> = ahead
        .kept
        .indices
        .chunks_exact(3)
        .map(|triangle| of_lump(triangle[0]))
        .collect();
    let lump = picked(&ahead.kept, |triangle| lump_triangles[triangle]);
    let mut rest = behind.kept;
    rest.append(picked(&ahead.kept, |triangle| !lump_triangles[triangle]).mesh);
    let rim = ahead
        .rim
        .into_iter()
        .filter(|edge| {
            places
                .get(&place_of(edge[0]))
                .is_some_and(|&corner| taken.contains(&hanging.piece(corner)))
        })
        .map(|[start, end]| [end, start])
        .collect();
    Severed { lump, rest, rim }
}

/// A position as a key: two vertices at one place share it.
fn place_of(pos: Vector3<f32>) -> [u32; 3] {
    // Adding zero makes the two zeros one.
    [pos.x, pos.y, pos.z].map(|c| (c + 0.0).to_bits())
}

/// The triangles of `mesh` that `keep` says to, by their index, as a mesh
/// of their own.
fn picked(mesh: &MeshPrimitive, keep: impl Fn(usize) -> bool) -> MeshPrimitive {
    let mut placed: Vec<Option<u32>> = vec![None; mesh.vertices.len()];
    let mut out = MeshPrimitive::new(Mesh::new(Vec::new(), Vec::new()), mesh.material);
    for (index, triangle) in mesh.indices.chunks_exact(3).enumerate() {
        if !keep(index) {
            continue;
        }
        for &vertex in triangle {
            let at = *placed[vertex as usize].get_or_insert_with(|| {
                out.mesh.vertices.push(mesh.vertices[vertex as usize]);
                out.mesh.vertices.len() as u32 - 1
            });
            out.mesh.indices.push(at);
        }
    }
    out
}

/// The kept side of a mesh as it is gathered: its vertices, each of the
/// source's copied once, and one new vertex per crossed edge.
struct Kept<'a> {
    source: &'a MeshPrimitive,
    /// How far ahead of the plane each of the source's vertices is.
    ahead: &'a [f32],
    mesh: MeshPrimitive,
    /// Where each of the source's vertices landed, once a triangle kept it.
    placed: Vec<Option<u32>>,
    /// The new vertex on each crossed edge, by the edge's ends.
    crossings: FxHashMap<(u32, u32), u32>,
}

impl<'a> Kept<'a> {
    fn new(source: &'a MeshPrimitive, ahead: &'a [f32]) -> Self {
        Self {
            source,
            ahead,
            mesh: MeshPrimitive::new(Mesh::new(Vec::new(), Vec::new()), source.material),
            placed: vec![None; source.vertices.len()],
            crossings: FxHashMap::default(),
        }
    }

    /// The kept mesh's copy of the source's vertex `index`.
    fn corner(&mut self, index: u32) -> u32 {
        if let Some(placed) = self.placed[index as usize] {
            return placed;
        }
        let placed = self.push(self.source.vertices[index as usize]);
        self.placed[index as usize] = Some(placed);
        placed
    }

    /// The vertex where the source's edge between `a` and `b` crosses the
    /// plane.
    ///
    /// Worked from the edge's ends in an order their positions decide, not
    /// their indices: two triangles that meet along a seam hold the edge by
    /// different vertices at the same places, and must agree to the last bit
    /// about where it crosses, or the rim does not join up.
    fn crossing(&mut self, a: u32, b: u32) -> u32 {
        let key = (a.min(b), a.max(b));
        if let Some(&placed) = self.crossings.get(&key) {
            return placed;
        }
        let (va, vb) = (
            self.source.vertices[a as usize],
            self.source.vertices[b as usize],
        );
        let first = |v: &Vertex| [v.pos.x, v.pos.y, v.pos.z];
        let ((from, to), (ahead_from, ahead_to)) = if first(&va) <= first(&vb) {
            ((va, vb), (self.ahead[a as usize], self.ahead[b as usize]))
        } else {
            ((vb, va), (self.ahead[b as usize], self.ahead[a as usize]))
        };
        let t = ahead_from / (ahead_from - ahead_to);
        let placed = self.push(Vertex {
            pos: from.pos + (to.pos - from.pos) * t,
            color: from.color + (to.color - from.color) * t,
            tex_coords: from.tex_coords + (to.tex_coords - from.tex_coords) * t,
            normal: (from.normal + (to.normal - from.normal) * t)
                .try_normalize(0.0)
                .unwrap_or(from.normal),
            ao: from.ao + (to.ao - from.ao) * t,
        });
        self.crossings.insert(key, placed);
        placed
    }

    fn push(&mut self, vertex: Vertex) -> u32 {
        self.mesh.vertices.push(vertex);
        (self.mesh.vertices.len() - 1) as u32
    }
}

/// Faces over the holes whose edges are `rim`, all in a plane facing
/// `normal`: positions and the triangles between them, wound to face along
/// `normal`. A loop the mesh winds the other way is the rim of a hollow: it
/// is cut out of the face of the solid it lies in, or, in none (a mesh
/// wound inside out), faced like any other.
pub fn cap(rim: &[RimEdge], normal: Vector3<f32>) -> (Vec<Vector3<f32>>, Vec<u32>) {
    cap_outlines(loops(rim), normal)
}

/// Faces over `outlines`, closed loops of corners all in a plane facing
/// `normal`, as [`cap`] faces over the loops it chains a rim into: the
/// outlines' corners in one run, in their order, and the triangles between
/// them, wound to face along `normal`. For a rim whose loops are known
/// already, so that no corner is taken for another it lies on.
pub fn cap_outlines(
    outlines: Vec<Vec<Vector3<f32>>>,
    normal: Vector3<f32>,
) -> (Vec<Vector3<f32>>, Vec<u32>) {
    let across = if normal.x.abs() < 0.9 {
        normal.cross(&Vector3::x()).normalize()
    } else {
        normal.cross(&Vector3::y()).normalize()
    };
    let along = normal.cross(&across);

    // Every outline's corners in one run, and each outline as the places
    // of its corners in it.
    let (mut positions, mut rings): (Vec<Vector3<f32>>, Vec<Vec<usize>>) = (Vec::new(), Vec::new());
    for outline in outlines {
        rings.push((positions.len()..positions.len() + outline.len()).collect());
        positions.extend(outline);
    }
    let flat: Vec<Vector2<f32>> = positions
        .iter()
        .map(|p| Vector2::new(p.dot(&across), p.dot(&along)))
        .collect();
    // Anticlockwise seen from the normal's side has the solid inside it.
    let (solids, hollows): (Vec<Vec<usize>>, Vec<Vec<usize>>) =
        rings.into_iter().partition(|ring| area(&flat, ring) >= 0.0);

    // Each hollow goes to the smallest solid outline it lies in.
    let mut holes: Vec<Vec<Vec<usize>>> = vec![Vec::new(); solids.len()];
    let mut inside_out = Vec::new();
    for hollow in hollows {
        let within = (0..solids.len())
            .filter(|&solid| holds(&flat, &solids[solid], flat[hollow[0]]))
            .min_by(|&a, &b| area(&flat, &solids[a]).total_cmp(&area(&flat, &solids[b])));
        match within {
            Some(solid) => holes[solid].push(hollow),
            None => inside_out.push(hollow.into_iter().rev().collect()),
        }
    }

    let mut indices = Vec::new();
    let faces = solids
        .into_iter()
        .zip(holes)
        .map(|(solid, holes)| with_holes(&flat, solid, holes))
        .chain(inside_out);
    for ring in faces {
        for corners in triangles(&flat, ring) {
            indices.extend(corners.map(|corner| corner as u32));
        }
    }
    (positions, indices)
}

/// Whether `point` lies inside the outline `ring` of `flat`.
fn holds(flat: &[Vector2<f32>], ring: &[usize], point: Vector2<f32>) -> bool {
    let mut inside = false;
    for k in 0..ring.len() {
        let (a, b) = (flat[ring[k]], flat[ring[(k + 1) % ring.len()]]);
        if (a.y > point.y) != (b.y > point.y) {
            let x = a.x + (point.y - a.y) / (b.y - a.y) * (b.x - a.x);
            inside ^= x > point.x;
        }
    }
    inside
}

/// The anticlockwise outline `ring` and the clockwise `holes` in it as one
/// outline: each hole joined to it by a slit, there and back, from the
/// hole's corner furthest along x to a corner of the outline it can see. A
/// slit leaves its two ends in the outline twice, once for each side of
/// it, and a later hole is joined to the copy on its own side. A hole that
/// can be joined nowhere is left out, and so faced over.
fn with_holes(flat: &[Vector2<f32>], ring: Vec<usize>, mut holes: Vec<Vec<usize>>) -> Vec<usize> {
    let furthest = |hole: &[usize]| {
        (0..hole.len())
            .max_by(|&a, &b| flat[hole[a]].x.total_cmp(&flat[hole[b]].x))
            .expect("an outline has corners")
    };
    // The hole reaching furthest along x first: it sees the outline, and
    // each later one sees the outline or a slit already made.
    holes.sort_by(|a, b| flat[b[furthest(b)]].x.total_cmp(&flat[a[furthest(a)]].x));
    holes.into_iter().fold(ring, |ring, hole| {
        let from = furthest(&hole);
        let Some(to) = seen_from(flat, &ring, flat[hole[from]]) else {
            return ring;
        };
        let mut joined = Vec::with_capacity(ring.len() + hole.len() + 2);
        joined.extend(&ring[..=to]);
        joined.extend(hole[from..].iter().chain(&hole[..=from]));
        joined.extend(&ring[to..]);
        joined
    })
}

/// Where in the outline `ring` is a corner that `from`, inside it, sees
/// with nothing between: found by looking straight along x to the nearest
/// edge that faces it, taking that edge's further end, and then, if
/// corners of the outline lie in the triangle between, the one nearest the
/// line of sight. Of a corner that is in the outline more than once, the
/// two ends of a slit, it is the place whose side of the slit `from` is
/// on.
fn seen_from(flat: &[Vector2<f32>], ring: &[usize], from: Vector2<f32>) -> Option<usize> {
    let count = ring.len();
    let met = (0..count)
        .filter_map(|k| {
            let (a, b) = (flat[ring[k]], flat[ring[(k + 1) % count]]);
            // The solid is on the left of an outline's edges, so only one
            // running up faces what looks at it along x: of a slit's two
            // edges, which lie on each other, the one on this side.
            if !(a.y <= from.y && b.y > from.y) {
                return None;
            }
            let x = a.x + (from.y - a.y) / (b.y - a.y) * (b.x - a.x);
            let end = if a.x > b.x { k } else { (k + 1) % count };
            (x >= from.x).then_some((x, end))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))?;
    let (crossing, end) = (Vector2::new(met.0, from.y), met.1);
    let corner = flat[ring[end]];
    let between = |p: Vector2<f32>| {
        let sides = [
            (crossing - from).perp(&(p - from)),
            (corner - crossing).perp(&(p - crossing)),
            (from - corner).perp(&(p - corner)),
        ];
        sides.iter().all(|side| *side >= 0.0) || sides.iter().all(|side| *side <= 0.0)
    };
    // How far off the line of sight a corner is, as a slope.
    let off = |p: Vector2<f32>| (p.y - from.y).abs() / (p.x - from.x).max(f32::EPSILON);
    let nearest = (0..count)
        .filter(|&k| flat[ring[k]].x >= from.x && between(flat[ring[k]]))
        .min_by(|&a, &b| {
            let (a, b) = (flat[ring[a]], flat[ring[b]]);
            off(a).total_cmp(&off(b)).then(a.x.total_cmp(&b.x))
        })
        .unwrap_or(end);
    let facing = (0..count).find(|&k| ring[k] == ring[nearest] && faces(flat, ring, k, from));
    Some(facing.unwrap_or(nearest))
}

/// Whether the corner at place `k` of the anticlockwise outline `ring`
/// opens towards `point`: whether `point` is in the wedge of solid between
/// the edge that comes to the corner and the edge that leaves it.
fn faces(flat: &[Vector2<f32>], ring: &[usize], k: usize, point: Vector2<f32>) -> bool {
    let count = ring.len();
    let (before, at, after) = (
        flat[ring[(k + count - 1) % count]],
        flat[ring[k]],
        flat[ring[(k + 1) % count]],
    );
    let left_of_coming = (at - before).perp(&(point - before)) >= 0.0;
    let left_of_leaving = (after - at).perp(&(point - at)) >= 0.0;
    // A corner that turns left has the solid on the left of both its
    // edges; one that turns right, on the left of either.
    if (at - before).perp(&(after - at)) >= 0.0 {
        left_of_coming && left_of_leaving
    } else {
        left_of_coming || left_of_leaving
    }
}

/// The rim's edges chained end to start into closed outlines, each a run of
/// corners.
fn loops(rim: &[RimEdge]) -> Vec<Vec<Vector3<f32>>> {
    let (mut low, mut high) = (Vector3::repeat(f32::MAX), Vector3::repeat(f32::MIN));
    for end in rim.iter().flatten() {
        low = low.inf(end);
        high = high.sup(end);
    }
    let gap = RIM_GAP * (high - low).max();
    let starts = Starts::new(rim, low, gap);

    let mut used = vec![false; rim.len()];
    let mut outlines = Vec::new();
    for first in 0..rim.len() {
        if used[first] {
            continue;
        }
        used[first] = true;
        let mut outline = vec![rim[first][0]];
        let mut end = rim[first][1];
        // Follow the edge that starts nearest where the last one ended,
        // until none starts near enough: the loop has come round, or the
        // surface was open there.
        loop {
            let Some(edge) = starts.nearest(end, |edge| !used[edge]) else {
                break;
            };
            used[edge] = true;
            outline.push(rim[edge][0]);
            end = rim[edge][1];
        }
        if (end - outline[0]).norm() > gap {
            outline.push(end);
        }
        if outline.len() >= 3 {
            outlines.push(outline);
        }
    }
    outlines
}

/// Where a rim's edges start, found by place: a big cut leaves thousands of
/// them, too many to ask each which is nearest at every link of a chain.
struct Starts<'a> {
    rim: &'a [RimEdge],
    /// The rim's low corner, which the places are counted from.
    low: Vector3<f32>,
    /// How far from a point a start may be and be found, m.
    gap: f32,
    /// The edges that start in each place, lowest first.
    at: FxHashMap<[i32; 3], Vec<usize>>,
}

impl<'a> Starts<'a> {
    fn new(rim: &'a [RimEdge], low: Vector3<f32>, gap: f32) -> Self {
        let mut starts = Self {
            rim,
            low,
            gap,
            at: FxHashMap::default(),
        };
        for (edge, [start, _]) in rim.iter().enumerate() {
            let place = starts.place(*start);
            starts.at.entry(place).or_default().push(edge);
        }
        starts
    }

    /// The place `point` is in: twice the gap to a side, so that two points
    /// no further apart than that are in one place or in two that touch,
    /// however they are rounded.
    fn place(&self, point: Vector3<f32>) -> [i32; 3] {
        let at = (point - self.low) / (2.0 * self.gap);
        [at.x, at.y, at.z].map(|along| along.floor() as i32)
    }

    /// Of the edges that are `free`, the one that starts nearest `point`, if
    /// one does within the gap: the first of any as near.
    fn nearest(&self, point: Vector3<f32>, free: impl Fn(usize) -> bool) -> Option<usize> {
        let [x, y, z] = self.place(point);
        let near = [-1, 0, 1];
        let places = near
            .iter()
            .flat_map(|dx| near.iter().map(move |dy| (dx, dy)))
            .flat_map(|(dx, dy)| near.iter().map(move |dz| [x + dx, y + dy, z + dz]));
        places
            .filter_map(|place| self.at.get(&place))
            .flatten()
            .filter(|&&edge| free(edge))
            .map(|&edge| ((self.rim[edge][0] - point).norm(), edge))
            .filter(|(apart, _)| *apart <= self.gap)
            .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)))
            .map(|(_, edge)| edge)
    }
}

/// The area the outline `ring` of `flat` encloses: positive wound
/// anticlockwise.
fn area(flat: &[Vector2<f32>], ring: &[usize]) -> f32 {
    let doubled: f32 = (0..ring.len())
        .map(|k| flat[ring[k]].perp(&flat[ring[(k + 1) % ring.len()]]))
        .sum();
    0.5 * doubled
}

/// The anticlockwise outline `ring` of `outline` cut into triangles, each
/// three of its corners, by taking off one ear at a time: a corner that
/// turns left with no other corner inside the triangle it makes with its
/// neighbours.
fn triangles(outline: &[Vector2<f32>], mut ring: Vec<usize>) -> Vec<[usize; 3]> {
    let mut cut = Vec::with_capacity(ring.len().saturating_sub(2));
    while ring.len() > 3 {
        let count = ring.len();
        let corner = |k: usize| {
            [
                ring[(k + count - 1) % count],
                ring[k],
                ring[(k + 1) % count],
            ]
        };
        let is_ear = |k: usize| {
            let [a, b, c] = corner(k).map(|i| outline[i]);
            if (b - a).perp(&(c - b)) < 0.0 {
                return false;
            }
            let within = |p: Vector2<f32>| {
                (b - a).perp(&(p - a)) > 0.0
                    && (c - b).perp(&(p - b)) > 0.0
                    && (a - c).perp(&(p - c)) > 0.0
            };
            !ring
                .iter()
                .filter(|i| !corner(k).contains(i))
                .any(|&i| within(outline[i]))
        };
        // An outline that crosses itself may have no ear left; any corner
        // then, so the cutting always ends.
        let ear = (0..count).find(|&k| is_ear(k)).unwrap_or(0);
        cut.push(corner(ear));
        ring.remove(ear);
    }
    if let [a, b, c] = ring[..] {
        cut.push([a, b, c]);
    }
    cut
}

#[cfg(test)]
mod tests {
    use std::f32::consts::TAU;

    use nalgebra::{Vector2, Vector4};

    use super::*;
    use crate::model::Mesh;
    use crate::rendering::material::MaterialId;

    /// A box of half-size `half` about `centre`, each face its own four
    /// vertices, as a mesh with seams is.
    fn box_mesh(centre: Vector3<f32>, half: Vector3<f32>) -> MeshPrimitive {
        let (mut vertices, mut indices) = (Vec::new(), Vec::new());
        for axis in 0..3 {
            for sign in [-1.0f32, 1.0] {
                let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
                let mut normal = Vector3::zeros();
                normal[axis] = sign;
                let first = vertices.len() as u32;
                for (su, sv) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                    let mut pos = Vector3::zeros();
                    pos[axis] = sign * half[axis];
                    pos[u] = su * sign * half[u];
                    pos[v] = sv * half[v];
                    vertices.push(Vertex {
                        pos: centre + pos,
                        color: Vector4::repeat(1.0),
                        tex_coords: Vector2::new(su, sv),
                        normal,
                        ao: 1.0,
                    });
                }
                indices.extend([first, first + 1, first + 2, first, first + 2, first + 3]);
            }
        }
        MeshPrimitive::new(Mesh::new(vertices, indices), MaterialId(0))
    }

    /// The volume a closed surface encloses, from its triangles.
    fn enclosed(surfaces: &[(&[Vector3<f32>], &[u32])]) -> f32 {
        surfaces
            .iter()
            .flat_map(|(positions, indices)| {
                indices.chunks_exact(3).map(|t| {
                    let [a, b, c] = [t[0], t[1], t[2]].map(|i| positions[i as usize]);
                    a.dot(&b.cross(&c)) / 6.0
                })
            })
            .sum()
    }

    fn positions(mesh: &MeshPrimitive) -> Vec<Vector3<f32>> {
        mesh.vertices.iter().map(|vertex| vertex.pos).collect()
    }

    #[test]
    fn a_box_sliced_and_capped_encloses_what_is_left_of_it() {
        let mesh = box_mesh(Vector3::zeros(), Vector3::new(1.0, 0.5, 0.25));
        let normal = Vector3::new(0.8, 0.5, 0.33).normalize();
        let sliced = slice(&mesh, normal, 0.1);
        let (lid, lid_indices) = cap(&sliced.rim, normal);
        let other = slice(&mesh, -normal, -0.1);
        let (floor, floor_indices) = cap(&other.rim, -normal);

        let near = enclosed(&[
            (&positions(&sliced.kept), &sliced.kept.indices),
            (&lid, &lid_indices),
        ]);
        let far = enclosed(&[
            (&positions(&other.kept), &other.kept.indices),
            (&floor, &floor_indices),
        ]);
        assert!(near > 0.1 && far > 0.1, "{near} and {far}");
        assert!((near + far - 1.0).abs() < 1.0e-4, "{near} + {far}");
    }

    /// A slab with two posts standing through its top, as one mesh.
    fn two_posts() -> MeshPrimitive {
        let mut mesh = box_mesh(Vector3::zeros(), Vector3::new(2.0, 0.5, 2.0));
        for x in [-1.0, 1.0] {
            let post = box_mesh(Vector3::new(x, 1.5, 0.0), Vector3::new(0.3, 1.5, 0.3));
            mesh.append(post.mesh);
        }
        mesh
    }

    fn middle(corners: &[Vector3<f32>]) -> Vector3<f32> {
        corners.iter().sum::<Vector3<f32>>() / corners.len() as f32
    }

    #[test]
    fn a_lump_is_cut_off_and_what_the_plane_also_crosses_stays() {
        let mesh = two_posts();
        let whole = enclosed(&[(&positions(&mesh), &mesh.indices)]);
        let severed = sever(&mesh, Vector3::y(), 1.0, |corners| middle(corners).x < 0.0);

        // The post at -1, above the cut: 0.6 square and 2 high.
        let (lid, lid_indices) = cap(
            &severed
                .rim
                .iter()
                .map(|[start, end]| [*end, *start])
                .collect::<Vec<_>>(),
            -Vector3::y(),
        );
        let lump = enclosed(&[
            (&positions(&severed.lump), &severed.lump.indices),
            (&lid, &lid_indices),
        ]);
        assert!((lump - 0.72).abs() < 1.0e-4, "the lump holds {lump}");
        assert!(severed.lump.vertices.iter().all(|v| v.pos.x < 0.0));

        // The rest, its one hole closed, holds everything else: the other
        // post is whole, though the plane went through it.
        let (stump, stump_indices) = cap(&severed.rim, Vector3::y());
        assert!((lid_area(&stump, &stump_indices) - 0.36).abs() < 1.0e-4);
        let rest = enclosed(&[
            (&positions(&severed.rest), &severed.rest.indices),
            (&stump, &stump_indices),
        ]);
        assert!((lump + rest - whole).abs() < 1.0e-3, "{lump} + {rest}");
        let top = severed
            .rest
            .vertices
            .iter()
            .map(|v| v.pos.y)
            .fold(0.0, f32::max);
        assert_eq!(top, 3.0, "the other post was cut down");
    }

    #[test]
    fn a_cut_that_takes_nothing_leaves_the_mesh_as_it_was_and_no_rim() {
        let mesh = two_posts();
        let whole = enclosed(&[(&positions(&mesh), &mesh.indices)]);
        let severed = sever(&mesh, Vector3::y(), 1.0, |_| false);
        assert!(severed.lump.indices.is_empty() && severed.rim.is_empty());
        let rest = enclosed(&[(&positions(&severed.rest), &severed.rest.indices)]);
        assert!((rest - whole).abs() < 1.0e-3, "{rest} of {whole}");
    }

    #[test]
    fn nothing_kept_lies_ahead_of_the_plane() {
        let mesh = box_mesh(Vector3::zeros(), Vector3::repeat(0.5));
        let normal = Vector3::new(0.2, 1.0, -0.4).normalize();
        let sliced = slice(&mesh, normal, 0.05);
        assert!(!sliced.kept.vertices.is_empty());
        for vertex in &sliced.kept.vertices {
            assert!(normal.dot(&vertex.pos) <= 0.05 + 1.0e-5);
        }
    }

    #[test]
    fn a_plane_that_misses_leaves_the_mesh_whole_and_no_rim() {
        let mesh = box_mesh(Vector3::zeros(), Vector3::repeat(0.5));
        let sliced = slice(&mesh, Vector3::y(), 2.0);
        assert_eq!(sliced.kept.indices.len(), mesh.indices.len());
        assert!(sliced.rim.is_empty());
        let gone = slice(&mesh, Vector3::y(), -2.0);
        assert!(gone.kept.indices.is_empty());
    }

    #[test]
    fn the_edge_found_to_start_nearest_a_point_is_the_first_of_all_as_near() {
        // Starts strewn over a plane, crowded together and some of them
        // twice, as cuts across earlier cuts leave them.
        let strewn = |k: usize| {
            let at = Vector2::new(0.754_877_7, 0.569_840_3).map(|by: f32| (k as f32 * by).fract());
            let crowded = at.map(|along| (along * 6.0).floor() + (along * 600.0).fract() * 0.02);
            Vector3::new(crowded.x, crowded.y, 0.0)
        };
        let rim: Vec<RimEdge> = (0..900).map(|k| [strewn(k % 700), strewn(k + 1)]).collect();
        let (low, gap) = (Vector3::zeros(), 0.003);
        let starts = Starts::new(&rim, low, gap);
        let free = |edge: usize| edge % 3 != 0;
        let mut found = 0;
        for k in 0..2000 {
            let point = strewn(k) + Vector3::new(0.001, -0.002, 0.0);
            let nearest = (0..rim.len())
                .filter(|&edge| free(edge))
                .map(|edge| (edge, (rim[edge][0] - point).norm()))
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .filter(|(_, apart)| *apart <= gap)
                .map(|(edge, _)| edge);
            assert_eq!(starts.nearest(point, free), nearest, "of {point:?}");
            found += usize::from(nearest.is_some());
        }
        assert!((200..1900).contains(&found), "{found} of 2000 found one");
    }

    /// An outline that cannot be seen whole from any point inside it: a
    /// fan would spill over the notch.
    #[test]
    fn a_cap_fills_an_outline_with_a_notch_in_it_and_no_more() {
        // A U: three sides of a square, 0.2 wide.
        let outline = [
            (0.0, 0.0),
            (1.0, 0.0),
            (1.0, 1.0),
            (0.8, 1.0),
            (0.8, 0.2),
            (0.2, 0.2),
            (0.2, 1.0),
            (0.0, 1.0),
        ]
        .map(|(x, z): (f32, f32)| Vector3::new(x, 0.0, z));
        // Anticlockwise seen from +y runs the other way round in x and z.
        let rim: Vec<RimEdge> = (0..outline.len())
            .map(|k| [outline[(k + 1) % outline.len()], outline[k]])
            .collect();
        let (lid, indices) = cap(&rim, Vector3::y());
        let mut covered = 0.0;
        for t in indices.chunks_exact(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| lid[i as usize]);
            let facing = 0.5 * (b - a).cross(&(c - a)).dot(&Vector3::y());
            assert!(facing >= 0.0, "a triangle faces away");
            covered += facing;
            let middle = (a + b + c) / 3.0;
            let in_notch = middle.x > 0.2 && middle.x < 0.8 && middle.z > 0.2;
            assert!(!in_notch, "a triangle lies in the notch");
        }
        assert!((covered - 0.52).abs() < 1.0e-5, "{covered} m² covered");
    }

    /// A square outline of half-side `half` about the origin in the plane
    /// y = 0, as rim edges: anticlockwise seen from +y, or the other way.
    fn square_rim(half: f32, anticlockwise: bool) -> Vec<RimEdge> {
        let corners = [(-half, -half), (-half, half), (half, half), (half, -half)]
            .map(|(x, z): (f32, f32)| Vector3::new(x, 0.0, z));
        (0..4)
            .map(|k| {
                let (from, to) = (corners[k], corners[(k + 1) % 4]);
                if anticlockwise {
                    [from, to]
                } else {
                    [to, from]
                }
            })
            .collect()
    }

    /// The area of a lid facing +y, m², having checked that every triangle
    /// of it does.
    fn lid_area(lid: &[Vector3<f32>], indices: &[u32]) -> f32 {
        indices
            .chunks_exact(3)
            .map(|t| {
                let [a, b, c] = [t[0], t[1], t[2]].map(|i| lid[i as usize]);
                let facing = 0.5 * (b - a).cross(&(c - a)).dot(&Vector3::y());
                assert!(facing >= -1.0e-7, "a triangle faces away");
                facing
            })
            .sum()
    }

    #[test]
    fn a_hollow_is_left_open_and_its_wall_faced() {
        // A shell cut through: its outer face's rim, and its hollow's, which
        // the mesh winds the other way.
        let mut rim = square_rim(1.0, true);
        rim.extend(square_rim(0.6, false));
        let (lid, indices) = cap(&rim, Vector3::y());
        let covered = lid_area(&lid, &indices);
        assert!(
            (covered - (4.0 - 1.44)).abs() < 1.0e-5,
            "{covered} m² covered"
        );
        for t in indices.chunks_exact(3) {
            let middle = t.iter().map(|&i| lid[i as usize]).sum::<Vector3<f32>>() / 3.0;
            assert!(
                middle.x.abs().max(middle.z.abs()) > 0.6,
                "a triangle lies over the hollow"
            );
        }
    }

    #[test]
    fn two_hollows_in_one_solid_and_a_solid_in_a_hollow_are_each_told_apart() {
        let shifted = |rim: Vec<RimEdge>, x: f32| -> Vec<RimEdge> {
            rim.into_iter()
                .map(|edge| edge.map(|end| end + Vector3::x() * x))
                .collect()
        };
        // A slab with two hollows, and a core standing in one of them.
        let mut rim = square_rim(2.0, true);
        rim.extend(shifted(square_rim(0.5, false), -1.0));
        rim.extend(shifted(square_rim(0.5, false), 1.0));
        rim.extend(shifted(square_rim(0.2, true), 1.0));
        let (lid, indices) = cap(&rim, Vector3::y());
        let covered = lid_area(&lid, &indices);
        assert!(
            (covered - (16.0 - 2.0 + 0.16)).abs() < 1.0e-4,
            "{covered} m² covered"
        );
    }

    #[test]
    fn a_hollow_that_looks_onto_another_s_slit_is_joined_on_its_own_side_of_it() {
        let moved = |rim: Vec<RimEdge>, by: Vector3<f32>| -> Vec<RimEdge> {
            rim.into_iter()
                .map(|edge| edge.map(|end| end + by))
                .collect()
        };
        // The second hollow's line of sight runs into the slit that joins
        // the first to the outline, from either side of it.
        for second in [Vector3::new(-1.0, 0.0, 0.0), Vector3::new(1.0, 0.0, 0.0)] {
            let mut rim = square_rim(2.0, true);
            rim.extend(moved(square_rim(0.3, false), Vector3::new(0.0, 0.0, -1.0)));
            rim.extend(moved(square_rim(0.3, false), second));
            let (lid, indices) = cap(&rim, Vector3::y());
            let covered = lid_area(&lid, &indices);
            assert!(
                (covered - (16.0 - 0.72)).abs() < 1.0e-4,
                "{covered} m² covered"
            );
        }
    }

    /// Numbers in [0, 1), the same every run.
    struct Dice(u64);

    impl Dice {
        fn roll(&mut self) -> f32 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (self.0 >> 40) as f32 / (1u64 << 24) as f32
        }

        fn between(&mut self, low: f32, high: f32) -> f32 {
            low + (high - low) * self.roll()
        }

        /// A ragged outline of `corners` round `middle`, each between
        /// `near` and `far` of it, in the lid's plane, as (along, across).
        fn outline(
            &mut self,
            middle: (f32, f32),
            (near, far): (f32, f32),
            corners: usize,
        ) -> Vec<(f32, f32)> {
            let turn = self.between(0.0, TAU);
            (0..corners)
                .map(|k| {
                    let angle = turn + TAU * (k as f32 + self.between(-0.3, 0.3)) / corners as f32;
                    let out = self.between(near, far);
                    (middle.0 + out * angle.cos(), middle.1 + out * angle.sin())
                })
                .collect()
        }
    }

    /// The rim of `outline`, with the solid inside it or, `hollow`, outside.
    fn rim_of(outline: &[(f32, f32)], hollow: bool) -> Vec<RimEdge> {
        let at = |(u, v): (f32, f32)| Vector3::new(-v, 0.0, -u);
        (0..outline.len())
            .map(|k| {
                let (from, to) = (at(outline[k]), at(outline[(k + 1) % outline.len()]));
                if hollow {
                    [to, from]
                } else {
                    [from, to]
                }
            })
            .collect()
    }

    fn within(outline: &[(f32, f32)], (u, v): (f32, f32)) -> bool {
        let mut inside = false;
        for k in 0..outline.len() {
            let (a, b) = (outline[k], outline[(k + 1) % outline.len()]);
            if (a.1 > v) != (b.1 > v) {
                inside ^= a.0 + (v - a.1) / (b.1 - a.1) * (b.0 - a.0) > u;
            }
        }
        inside
    }

    fn outlined(outline: &[(f32, f32)]) -> f32 {
        let doubled: f32 = (0..outline.len())
            .map(|k| {
                let (a, b) = (outline[k], outline[(k + 1) % outline.len()]);
                a.0 * b.1 - a.1 * b.0
            })
            .sum();
        0.5 * doubled.abs()
    }

    #[test]
    fn ragged_solids_with_many_hollows_and_cores_are_faced_and_nothing_else_is() {
        for case in 0..600u64 {
            let mut dice = Dice(0x9E37_79B9_7F4A_7C15 ^ (case * 7919));
            let corners = 8 + (dice.roll() * 40.0) as usize;
            let solid = dice.outline((0.0, 0.0), (2.4, 3.0), corners);
            let mut rim = rim_of(&solid, false);
            let mut solid_area = outlined(&solid);
            let (mut hollows, mut cores) = (Vec::new(), Vec::new());
            for (u, v) in [-0.8f32, 0.0, 0.8]
                .into_iter()
                .flat_map(|u| [-0.8f32, 0.0, 0.8].map(|v| (u, v)))
            {
                if dice.roll() > 0.4 {
                    continue;
                }
                let middle = (u + dice.between(-0.08, 0.08), v + dice.between(-0.08, 0.08));
                let corners = 5 + (dice.roll() * 12.0) as usize;
                let hollow = dice.outline(middle, (0.1, 0.3), corners);
                rim.extend(rim_of(&hollow, true));
                solid_area -= outlined(&hollow);
                if dice.roll() < 0.3 {
                    let corners = 5 + (dice.roll() * 5.0) as usize;
                    let core = dice.outline(middle, (0.02, 0.045), corners);
                    rim.extend(rim_of(&core, false));
                    solid_area += outlined(&core);
                    cores.push(core);
                }
                hollows.push(hollow);
            }
            // A rim's edges come in no order.
            for k in (1..rim.len()).rev() {
                rim.swap(k, ((dice.roll() * (k + 1) as f32) as usize).min(k));
            }

            let (lid, indices) = cap(&rim, Vector3::y());
            let mut covered = 0.0;
            for t in indices.chunks_exact(3) {
                let [a, b, c] = [t[0], t[1], t[2]].map(|i| lid[i as usize]);
                let facing = 0.5 * (b - a).cross(&(c - a)).dot(&Vector3::y());
                assert!(facing >= -1.0e-6, "case {case}: a triangle faces away");
                covered += facing;
                if facing > 1.0e-4 {
                    let middle = (a + b + c) / 3.0;
                    let at = (-middle.z, -middle.x);
                    let open = hollows.iter().any(|hollow| within(hollow, at))
                        && !cores.iter().any(|core| within(core, at));
                    assert!(
                        within(&solid, at) && !open,
                        "case {case}: a triangle of {facing} m² lies over nothing"
                    );
                }
            }
            assert!(
                (covered - solid_area).abs() < 1.0e-3 * solid_area,
                "case {case}: {covered} m² covered of {solid_area}"
            );
        }
    }

    #[test]
    fn solids_one_inside_another_are_each_faced_and_a_mesh_inside_out_is_faced_too() {
        // Two closed surfaces wound alike, one through the other: a face
        // each.
        let mut rim = square_rim(1.0, true);
        rim.extend(square_rim(0.5, true));
        let (lid, indices) = cap(&rim, Vector3::y());
        assert!((lid_area(&lid, &indices) - 5.0).abs() < 1.0e-5);
        // One loop wound the other way, in nothing: faced.
        let (lid, indices) = cap(&square_rim(1.0, false), Vector3::y());
        assert!((lid_area(&lid, &indices) - 4.0).abs() < 1.0e-5);
    }

    #[test]
    fn two_solids_cut_by_one_plane_are_capped_apart() {
        let half = Vector3::repeat(0.5);
        let mut mesh = box_mesh(Vector3::new(-2.0, 0.0, 0.0), half);
        let other = box_mesh(Vector3::new(2.0, 0.0, 0.0), half);
        mesh.append(other.mesh);

        let sliced = slice(&mesh, Vector3::y(), 0.0);
        let (lid, indices) = cap(&sliced.rim, Vector3::y());
        // A lid over each, a square metre apiece, and nothing spanning the
        // gap between them.
        let area: f32 = indices
            .chunks_exact(3)
            .map(|t| {
                let [a, b, c] = [t[0], t[1], t[2]].map(|i| lid[i as usize]);
                0.5 * (b - a).cross(&(c - a)).dot(&Vector3::y())
            })
            .sum();
        assert!((area - 2.0).abs() < 1.0e-4, "{area} m² of lid");
        assert!(lid.iter().all(|p| p.x.abs() >= 1.5 - 1.0e-5));
    }
}
