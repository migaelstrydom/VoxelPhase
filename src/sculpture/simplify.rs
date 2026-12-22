//! A part's meshes made coarser by simplifying them (`mesh_simplify`), all
//! its slots together so that where a split cut one in two stays closed:
//! the slot is an attribute that weighs nothing, so the cut is a seam,
//! which the simplifier keeps.
//!
//! ```text
//!   (slot, mesh)… ──joined, slot as an attribute, poles welded──▶ simplify
//!                 ──▶ split back by slot
//! ```
//!
//! A pole (the tip of a lathe, a sweep or a ball, where a ring of vertices
//! meets at one point) has a vertex for every side, differing only in
//! texture coordinates, which mean nothing there. To the simplifier those
//! would be a seam of many wedges, never moved, and everything about it
//! would collapse into long fans from it; so the vertices at one position
//! that face alike are given it as one.

use mesh_simplify::{simplify, Options};
use rustc_hash::FxHashMap;

use super::describe::Slot;
use crate::model::Mesh;
use crate::rendering::vertex::Vertex;

/// How much a colour or shade off by one counts against the surface moving,
/// in the part's extent: a colour edge holds about as well as a surface ten
/// times finer.
const COLOUR_WEIGHT: f32 = 0.1;

/// How much a normal off by one counts, likewise. Unweighed, the underside of
/// a ridge could end up shading the length of the wall below it, in dark
/// streaks; weighed much more, the outline pays for the shading.
const NORMAL_WEIGHT: f32 = 0.01;

/// The least cosine between two normals at one position for the
/// vertices to face alike.
const ALIKE: f32 = 0.999;

/// Where the texture coordinates are among the attributes.
const TEXTURE: usize = 4;

/// Where the normal is among them.
const NORMAL: usize = 6;

/// The attributes the simplifier sees, per vertex, and what each weighs:
/// colour (red, green, blue, alpha), texture coordinates, normal, shade and
/// slot. Texture coordinates and slot weigh nothing: they are seen only so
/// their seams and cuts stay.
const WEIGHTS: [f32; 11] = [
    COLOUR_WEIGHT,
    COLOUR_WEIGHT,
    COLOUR_WEIGHT,
    COLOUR_WEIGHT,
    0.0,
    0.0,
    NORMAL_WEIGHT,
    NORMAL_WEIGHT,
    NORMAL_WEIGHT,
    COLOUR_WEIGHT,
    0.0,
];

/// `meshes`, one part's by slot, reduced together to about `triangles`
/// triangles, or as near as they go keeping their topology, seams and cuts.
pub(super) fn simplified_together(meshes: &[(Slot, Mesh)], triangles: usize) -> Vec<(Slot, Mesh)> {
    let vertices: Vec<(usize, &Vertex)> = meshes
        .iter()
        .enumerate()
        .flat_map(|(slot, (_, mesh))| mesh.vertices.iter().map(move |v| (slot, v)))
        .collect();
    let positions: Vec<[f32; 3]> = vertices.iter().map(|(_, v)| v.pos.into()).collect();
    let attributes: Vec<f32> = vertices
        .iter()
        .flat_map(|&(slot, v)| {
            [
                v.color.x,
                v.color.y,
                v.color.z,
                v.color.w,
                v.tex_coords.x,
                v.tex_coords.y,
                v.normal.x,
                v.normal.y,
                v.normal.z,
                v.ao,
                slot as f32,
            ]
        })
        .collect();
    let attributes = poles_welded(&vertices, attributes);
    let mut indices = Vec::new();
    let mut base = 0;
    for (_, mesh) in meshes {
        indices.extend(mesh.indices.iter().map(|i| i + base));
        base += mesh.vertices.len() as u32;
    }
    let reduced = simplify(
        &mesh_simplify::Mesh {
            positions: &positions,
            attributes: &attributes,
            indices: &indices,
        },
        &Options::to_triangles(triangles)
            .attribute_weights(WEIGHTS.to_vec())
            .normals_at(NORMAL),
    );
    let mut by_slot: Vec<Vec<u32>> = vec![Vec::new(); meshes.len()];
    for triangle in reduced.indices.chunks_exact(3) {
        by_slot[vertices[triangle[0] as usize].0].extend_from_slice(triangle);
    }
    meshes
        .iter()
        .zip(by_slot)
        .map(|((slot, _), kept)| (*slot, gathered(&vertices, &kept)))
        .collect()
}

/// `attributes`, with the texture coordinates of the vertices that share a
/// position with two or more others, face alike and are in the same slot
/// made those of the first of them.
fn poles_welded(vertices: &[(usize, &Vertex)], mut attributes: Vec<f32>) -> Vec<f32> {
    let stride = WEIGHTS.len();
    let mut at: FxHashMap<[u32; 3], Vec<usize>> = FxHashMap::default();
    for (index, (_, vertex)) in vertices.iter().enumerate() {
        let p = vertex.pos;
        at.entry([p.x.to_bits(), p.y.to_bits(), p.z.to_bits()])
            .or_default()
            .push(index);
    }
    for group in at.values().filter(|group| group.len() > 2) {
        for (position, &index) in group.iter().enumerate() {
            let (slot, vertex) = vertices[index];
            let first = group[..position].iter().copied().find(|&other| {
                let (other_slot, other_vertex) = vertices[other];
                other_slot == slot && other_vertex.normal.dot(&vertex.normal) >= ALIKE
            });
            if let Some(first) = first {
                for i in TEXTURE..TEXTURE + 2 {
                    attributes[index * stride + i] = attributes[first * stride + i];
                }
            }
        }
    }
    attributes
}

/// The vertices `indices` use, in order, and `indices` into them.
fn gathered(vertices: &[(usize, &Vertex)], indices: &[u32]) -> Mesh {
    let mut kept = vec![u32::MAX; vertices.len()];
    let mut used = Vec::new();
    let indices = indices
        .iter()
        .map(|&i| {
            if kept[i as usize] == u32::MAX {
                kept[i as usize] = used.len() as u32;
                used.push(*vertices[i as usize].1);
            }
            kept[i as usize]
        })
        .collect();
    Mesh::new(used, indices)
}
