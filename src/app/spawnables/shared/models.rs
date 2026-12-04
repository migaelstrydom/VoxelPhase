//! Shared parametric model builders used by multiple spawnables.

use std::sync::Arc;

use nalgebra::{UnitQuaternion, Vector3, Vector4};
use smallvec::SmallVec;

use crate::collision::convex_hull::{ConvexHull, HullFace};
use crate::geometry::{generate_cube_indices, generate_cube_vertices};
use crate::model::{Look, Mesh, MeshPrimitive, Model, ModelPart};
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;
use crate::rendering::vertex::Vertex;
use crate::shape::planar_face_uvs;
#[cfg(test)]
use crate::shape::{project_at_scale, SurfaceUvs};

/// How far the looks of an object's pieces stray from one projection of
/// the whole object, in texture coordinates. Zero means they are one sheet.
///
/// The measurement behind "the texture changed when it broke". Each piece is
/// meshed from its own shape, so nothing about the meshing forces the pieces
/// to agree — they agree only if every one of them was told where it sits and
/// read the pattern there. This reads the finished looks back, each with
/// where its collider sits in the object's texture frame, and says whether
/// they did.
///
/// `None` for [`SurfaceUvs::Fitted`], which has no single projection to stray
/// from, and for no looks.
///
/// Note that a piece mesh is allowed to move its own markings deliberately —
/// an object built of identical bricks does it so that its bricks do not look
/// stamped — and that shows up here as a seam per brick. It is the *drawn from
/// one shape* pieces, cut where the object broke, that must read zero.
#[cfg(test)]
pub fn texture_seam<'a>(
    looks: impl IntoIterator<Item = (&'a Look, Vector3<f32>)>,
    uvs: SurfaceUvs,
) -> Option<f32> {
    let SurfaceUvs::PerMetre(scale) = uvs else {
        return None;
    };
    let mut worst: Option<f32> = None;
    for (look, at) in looks {
        for vertex in look.primitives().iter().flat_map(|p| p.vertices.iter()) {
            let want = project_at_scale(vertex.pos + at, vertex.normal, scale);
            let stray = (vertex.tex_coords - want).amax();
            worst = Some(worst.map_or(stray, |w: f32| w.max(stray)));
        }
    }
    worst
}

/// Where one piece of a compound object sits in the body's frame.
#[derive(Clone, Copy)]
pub struct PiecePlacement {
    pub half_extents: Vector3<f32>,
    pub offset: Vector3<f32>,
    pub rotation: UnitQuaternion<f32>,
}

impl PiecePlacement {
    pub fn new(half_extents: Vector3<f32>, offset: Vector3<f32>) -> Self {
        Self {
            half_extents,
            offset,
            rotation: UnitQuaternion::identity(),
        }
    }

    pub fn rotated(mut self, rotation: UnitQuaternion<f32>) -> Self {
        self.rotation = rotation;
        self
    }
}

/// The look of a plain box with the given half-extents.
pub fn cuboid_look(half_extents: Vector3<f32>, material: MaterialId) -> Arc<Look> {
    Arc::new(Look::single_level(vec![MeshPrimitive::new(
        Mesh::new(
            generate_cube_vertices(half_extents, Colour::WHITE),
            generate_cube_indices(),
        ),
        material,
    )]))
}

/// Build a single-box model with the given half-extents.
pub fn cuboid_model(half_extents: Vector3<f32>, material: MaterialId) -> Arc<Model> {
    let parts = vec![ModelPart::new(vec![MeshPrimitive::new(
        Mesh::new(
            generate_cube_vertices(half_extents, Colour::WHITE),
            generate_cube_indices(),
        ),
        material,
    )])];

    Arc::new(Model::single_level(parts))
}

/// Build a compound model from multiple boxes, each at a local offset.
///
/// All boxes share the same material and are merged into a single draw call.
pub fn compound_cuboid_model(
    boxes: &[(Vector3<f32>, Vector3<f32>)],
    material: MaterialId,
) -> Arc<Model> {
    let mut all_vertices = Vec::new();
    let mut all_indices = Vec::new();

    for &(half_extents, offset) in boxes {
        let base_idx = all_vertices.len() as u32;
        all_vertices.extend(generate_offset_cube_vertices(
            half_extents,
            offset,
            Colour::WHITE,
        ));
        let indices = generate_cube_indices();
        all_indices.extend(indices.iter().map(|i| i + base_idx));
    }

    let parts = vec![ModelPart::new(vec![MeshPrimitive::new(
        Mesh::new(all_vertices, all_indices),
        material,
    )])];

    Arc::new(Model::single_level(parts))
}

/// Build a compound model from multiple boxes with per-box materials.
///
/// Boxes sharing a material are merged into the same draw call. Each distinct
/// material becomes a separate `MeshPrimitive`.
pub fn multi_material_compound_cuboid_model(
    boxes: &[(Vector3<f32>, Vector3<f32>, MaterialId)],
) -> Arc<Model> {
    // Group by material, preserving order of first appearance.
    let mut groups: Vec<(MaterialId, Vec<Vertex>, Vec<u32>)> = Vec::new();

    for &(half_extents, offset, material) in boxes {
        let group = groups.iter_mut().find(|(m, _, _)| *m == material);
        let (_, verts, indices) = match group {
            Some(g) => g,
            None => {
                groups.push((material, Vec::new(), Vec::new()));
                groups.last_mut().unwrap()
            }
        };

        let base_idx = verts.len() as u32;
        verts.extend(generate_offset_cube_vertices(
            half_extents,
            offset,
            Colour::WHITE,
        ));
        let cube_indices = generate_cube_indices();
        indices.extend(cube_indices.iter().map(|i| i + base_idx));
    }

    let primitives = groups
        .into_iter()
        .map(|(material, vertices, indices)| MeshPrimitive {
            mesh: Mesh { vertices, indices },
            material,
        })
        .collect();

    let parts = vec![ModelPart::new(primitives)];
    Arc::new(Model::single_level(parts))
}

/// A face definition for convex solid model/hull building.
///
/// `vertex_indices` are indices into the vertex array. `opposite_vertex` is the
/// index of a vertex known to be on the interior side of this face — used to
/// ensure outward-facing normals.
pub struct SolidFace {
    pub vertex_indices: Vec<usize>,
    pub opposite_vertex: usize,
}

/// Build a rendering model for a convex solid defined by vertices and faces.
///
/// Each face is triangulated (fan from first vertex) with flat shading.
/// Normals are corrected to point away from `opposite_vertex`.
pub fn convex_solid_model(
    vertices: &[Vector3<f32>],
    faces: &[SolidFace],
    material: MaterialId,
) -> Arc<Model> {
    let color_v4 = Vector4::new(1.0, 1.0, 1.0, 1.0);
    let mut mesh_verts = Vec::new();
    let mut mesh_indices = Vec::new();

    for face in faces {
        let idx = &face.vertex_indices;
        if idx.len() < 3 {
            continue;
        }

        // Compute face normal from first triangle.
        let a = vertices[idx[0]];
        let b = vertices[idx[1]];
        let c = vertices[idx[2]];
        let opp = vertices[face.opposite_vertex];

        let mut normal = (b - a).cross(&(c - a));
        // Ensure outward: normal should point away from opposite vertex.
        if normal.dot(&(a - opp)) < 0.0 {
            normal = -normal;
        }
        let normal = normal.normalize();

        // Determine winding: if normal flipped, we reverse vertex order.
        let raw_normal = (b - a).cross(&(c - a));
        let flip = raw_normal.dot(&(a - opp)) < 0.0;

        let mut ordered: Vec<Vector3<f32>> = idx.iter().map(|&i| vertices[i]).collect();
        if flip {
            ordered[1..].reverse();
        }

        // Emit one vertex per face vertex (shared across fan triangles within
        // this face) to avoid visible seams from duplicated positions.
        let base_idx = mesh_verts.len() as u32;

        // Build a 2D coordinate frame on the face plane and project vertices
        // into it, then normalize to [0,1] so the texture fills the face.
        let face_uvs = planar_face_uvs(&ordered);

        for (j, v) in ordered.iter().enumerate() {
            mesh_verts.push(Vertex {
                pos: Vector3::new(v.x, v.y, v.z),
                color: color_v4,
                tex_coords: face_uvs[j],
                normal,
                ao: 1.0,
            });
        }

        // Triangulate as fan from first vertex, indexing into shared vertices.
        for i in 1..ordered.len() - 1 {
            mesh_indices.push(base_idx);
            mesh_indices.push(base_idx + i as u32);
            mesh_indices.push(base_idx + (i + 1) as u32);
        }
    }

    let parts = vec![ModelPart::new(vec![MeshPrimitive::new(
        Mesh::new(mesh_verts, mesh_indices),
        material,
    )])];
    Arc::new(Model::single_level(parts))
}

/// Build a `ConvexHull` from vertices and face definitions.
///
/// Normals are corrected to point outward using each face's `opposite_vertex`.
pub fn build_convex_hull(vertices: &[Vector3<f32>], faces: &[SolidFace]) -> ConvexHull {
    let hull_faces: Vec<HullFace> = faces
        .iter()
        .map(|face| {
            let a = vertices[face.vertex_indices[0]];
            let b = vertices[face.vertex_indices[1]];
            let c = vertices[face.vertex_indices[2]];
            let opp = vertices[face.opposite_vertex];

            let raw_normal = (b - a).cross(&(c - a));
            let flip = raw_normal.dot(&(a - opp)) < 0.0;
            let normal = if flip {
                -raw_normal.normalize()
            } else {
                raw_normal.normalize()
            };

            // If normal was flipped, reverse winding so vertices remain CCW
            // from outside. This is critical for face clipping in GJK/EPA.
            let mut indices: SmallVec<[u16; 6]> =
                face.vertex_indices.iter().map(|&i| i as u16).collect();
            if flip {
                indices[1..].reverse();
            }

            HullFace {
                vertex_indices: indices,
                normal,
            }
        })
        .collect();

    ConvexHull::new(vertices.to_vec(), hull_faces)
}

/// Generate cube vertices offset by a translation.
fn generate_offset_cube_vertices(
    half_extents: Vector3<f32>,
    offset: Vector3<f32>,
    colour: Colour,
) -> Vec<Vertex> {
    let mut verts = generate_cube_vertices(half_extents, colour);
    for v in &mut verts {
        v.pos.x += offset.x;
        v.pos.y += offset.y;
        v.pos.z += offset.z;
    }
    verts
}
