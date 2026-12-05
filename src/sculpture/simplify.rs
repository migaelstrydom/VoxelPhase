//! A part's meshes made coarser by simplifying them (`mesh_simplify`), all
//! its slots together so that where a split cut one in two stays closed:
//! the slot is an attribute that weighs nothing, so the cut is a seam,
//! which the simplifier keeps.
//!
//! ```text
//!   (slot, mesh)… ──joined, slot as an attribute──▶ simplify ──▶ split back by slot
//! ```

use mesh_simplify::{simplify, Options};

use super::describe::Slot;
use crate::model::Mesh;
use crate::rendering::vertex::Vertex;

/// How much a colour or shade off by one counts against the surface moving,
/// in the part's extent: a colour edge holds about as well as a surface ten
/// times finer.
const COLOUR_WEIGHT: f32 = 0.1;

/// The attributes the simplifier sees, per vertex: colour (red, green,
/// blue, alpha), texture coordinates, normal, shade and slot. Texture
/// coordinates, normals and slot weigh nothing: they are seen only so their
/// seams, hard edges and cuts stay.
/// Where the normal is among them.
const NORMAL: usize = 6;

const WEIGHTS: [f32; 11] = [
    COLOUR_WEIGHT,
    COLOUR_WEIGHT,
    COLOUR_WEIGHT,
    COLOUR_WEIGHT,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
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
