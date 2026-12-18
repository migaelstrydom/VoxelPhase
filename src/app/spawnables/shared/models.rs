//! Shared parametric model builders used by multiple spawnables.

use nalgebra::{UnitQuaternion, Vector3};
use smallvec::SmallVec;

use crate::collision::convex_hull::{ConvexHull, HullFace};
use crate::collision::coplanar_faces::merge_coplanar;
#[cfg(test)]
use crate::model::Look;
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

/// A face definition for convex solid model/hull building.
///
/// `vertex_indices` are indices into the vertex array. `opposite_vertex` is the
/// index of a vertex known to be on the interior side of this face — used to
/// ensure outward-facing normals.
pub struct SolidFace {
    pub vertex_indices: Vec<usize>,
    pub opposite_vertex: usize,
}

/// Build a `ConvexHull` from vertices and face definitions.
///
/// Normals are corrected to point outward using each face's `opposite_vertex`,
/// and neighbouring faces that lie in one plane are made one face.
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

    ConvexHull::new(vertices.to_vec(), merge_coplanar(vertices, hull_faces))
}
