//! A part's meshes made coarser by simplifying them (`mesh_simplify`), all
//! its slots together so that where a split cut one in two stays closed:
//! the slot is an attribute that weighs nothing, so the cut is a seam,
//! which the simplifier keeps.
//!
//! ```text
//!   (slot, mesh)… ──joined, slot as an attribute, hairlines closed,
//!                    poles welded──▶ simplify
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
use super::hairlines::closed;
use crate::model::{Look, Mesh, MeshPrimitive};
use crate::rendering::vertex::Vertex;

/// How much a colour or shade off by one counts against the surface moving,
/// in the part's extent: a colour edge holds about as well as a surface ten
/// times finer.
const COLOUR_WEIGHT: f32 = 0.1;

/// How much a normal off by one counts, likewise. Unweighed, the underside of
/// a ridge could end up shading the length of the wall below it, in dark
/// streaks; weighed much more, the outline pays for the shading.
const NORMAL_WEIGHT: f32 = 0.01;

/// The error under which a look is the same look, m: above what rounding
/// leaves on something metres across.
const SAME: f32 = 3e-5;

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
    let (slots, meshes): (Vec<Slot>, Vec<&Mesh>) =
        meshes.iter().map(|(slot, mesh)| (*slot, mesh)).unzip();
    let reduced = reduced_together(&meshes, Options::to_triangles(triangles));
    slots.into_iter().zip(reduced).collect()
}

/// `look`, of one level, in as few triangles as draw the same: what cuts
/// through flat stone split it into and the faces that closed them, put back
/// together. For a look whose texture is laid flat on each face; one that
/// bends within a face would be drawn straight.
///
/// # Panics
///
/// If it has coarser levels, which would no longer be stand-ins for it.
pub fn flats_merged(look: &Look) -> Look {
    assert_eq!(look.coarser_levels(), 0, "a look of one level");
    let primitives = look.primitives();
    let meshes: Vec<&Mesh> = primitives.iter().map(|p| &p.mesh).collect();
    let merged = reduced_together(&meshes, Options::to_triangles(0).max_error(SAME));
    let merged = primitives
        .iter()
        .zip(merged)
        .map(|(whole, mesh)| MeshPrimitive::new(mesh, whole.material))
        .collect();
    Look::single_level(merged)
}

/// `meshes` reduced together as `options` say, each a slot of its own.
fn reduced_together(meshes: &[&Mesh], options: Options) -> Vec<Mesh> {
    let vertices: Vec<(usize, &Vertex)> = meshes
        .iter()
        .enumerate()
        .flat_map(|(slot, mesh)| mesh.vertices.iter().map(move |v| (slot, v)))
        .collect();
    let positions = closed(&vertices.iter().map(|(_, v)| v.pos).collect::<Vec<_>>());
    let closed: Vec<Vertex> = vertices
        .iter()
        .zip(&positions)
        .map(|((_, vertex), &pos)| Vertex { pos, ..**vertex })
        .collect();
    let vertices: Vec<(usize, &Vertex)> = vertices
        .iter()
        .map(|(slot, _)| *slot)
        .zip(&closed)
        .collect();
    let positions: Vec<[f32; 3]> = positions.into_iter().map(Into::into).collect();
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
    for mesh in meshes {
        indices.extend(mesh.indices.iter().map(|i| i + base));
        base += mesh.vertices.len() as u32;
    }
    let reduced = simplify(
        &mesh_simplify::Mesh {
            positions: &positions,
            attributes: &attributes,
            indices: &indices,
        },
        &options
            .attribute_weights(WEIGHTS.to_vec())
            .normals_at(NORMAL),
    );
    let mut by_slot: Vec<Vec<u32>> = vec![Vec::new(); meshes.len()];
    for triangle in reduced.indices.chunks_exact(3) {
        by_slot[vertices[triangle[0] as usize].0].extend_from_slice(triangle);
    }
    by_slot
        .iter()
        .map(|kept| gathered(&vertices, kept))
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

#[cfg(test)]
mod tests {
    use nalgebra::{Vector2, Vector3, Vector4};

    use super::*;
    use crate::rendering::material::MaterialId;

    /// A flat square of `side` × `side` cells, its texture laid by the metre
    /// and `lift` metres of hill in its middle.
    fn sheet(side: u32, lift: f32) -> Look {
        let across = side + 1;
        let vertices = (0..across * across).map(|at| {
            let (x, z) = (at % across, at / across);
            let hill = if x == side / 2 && z == side / 2 {
                lift
            } else {
                0.0
            };
            Vertex {
                pos: Vector3::new(x as f32, hill, z as f32),
                normal: Vector3::y(),
                tex_coords: Vector2::new(x as f32, z as f32),
                color: Vector4::repeat(1.0),
                ao: 1.0,
            }
        });
        let cells = (0..side * side).flat_map(|at| {
            let a = at % side + (at / side) * across;
            [a, a + across, a + 1, a + 1, a + across, a + across + 1]
        });
        let mesh = Mesh::new(vertices.collect(), cells.collect());
        Look::single_level(vec![MeshPrimitive::new(mesh, MaterialId(0))])
    }

    fn triangles(look: &Look) -> usize {
        look.primitives()[0].mesh.indices.len() / 3
    }

    #[test]
    fn a_flat_face_is_merged_and_a_hill_in_it_kept() {
        assert_eq!(triangles(&flats_merged(&sheet(6, 0.0))), 2);
        let hill = flats_merged(&sheet(6, 0.01));
        let top = hill.primitives()[0].mesh.vertices.iter();
        assert_eq!(top.map(|v| v.pos.y).fold(0.0, f32::max), 0.01);
    }
}
