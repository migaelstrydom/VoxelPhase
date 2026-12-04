//! Hulls as shapes: a convex hull meshed face by face, flat-shaded, with
//! its texture laid across each face as the object's material asks
//! ([`SurfaceUvs`]). A cut or broken piece is meshed by the same code as
//! the whole it came from, so its look and its collider are one data.

use nalgebra::{Vector2, Vector3, Vector4};

use super::meshing::Shape;
use crate::collision::convex_hull::ConvexHull;
use crate::model::{Detail, Mesh};
use crate::rendering::colour::Colour;
use crate::rendering::vertex::Vertex;

/// One hull-shaped piece of an object, and where it sits in the frame the
/// object's texture was laid in.
///
/// The counterpart of [`PiecePlacement`], and it carries the offset for the
/// same reason: a piece's markings follow from where it is, not only from what
/// shape it is. A wedge cut out of a block keeps its parent's pattern exactly
/// when the pattern is read at the wedge's place in the parent.
pub struct PieceHull<'a> {
    /// The hull the piece collides as, in its own frame.
    pub hull: &'a ConvexHull,
    /// Where that frame's origin sits in the object's texture frame.
    pub offset: Vector3<f32>,
    /// The solid the piece was cut from, as it was before anything broke, in
    /// the frame `offset` leads into. `None` when nobody kept it.
    ///
    /// What lets a mesh tell the surfaces the object was made with from the
    /// ones it broke along: a face of the piece lying on a face of the whole
    /// is old surface, and any other face is a fresh break. Stone weathers
    /// the first kind and leaves the second raw.
    pub whole: Option<&'a ConvexHull>,
}

impl<'a> PieceHull<'a> {
    pub fn new(hull: &'a ConvexHull, offset: Vector3<f32>) -> Self {
        Self {
            hull,
            offset,
            whole: None,
        }
    }

    /// The same piece, known to have been cut from `whole`.
    pub fn within(mut self, whole: Option<&'a ConvexHull>) -> Self {
        self.whole = whole;
        self
    }
}

/// How a piece's faces are laid out on the texture they share.
///
/// The part of a compound object's look that belongs to the object rather
/// than to any one piece. A fragment inherits its parent's material, so
/// unless it also inherits the scale that material is addressed at, the
/// substance appears to change at the moment the object breaks: the pattern
/// jumps size, and it jumps by a different amount on every face.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SurfaceUvs {
    /// Stretch the texture across each face, once, whatever the face's size.
    ///
    /// Right when the texture is a decoration *of that face* — a label, a
    /// panel, a sign — and wrong when it is the substance the piece is made
    /// of, because two faces of different sizes then show the same pattern at
    /// different magnifications.
    Fitted,
    /// A fixed number of texture coordinates per metre of surface.
    ///
    /// The pattern is then a property of the material and not of the piece,
    /// which is what lets a fragment go on looking like the thing it broke
    /// off.
    PerMetre(f32),
}

impl SurfaceUvs {
    /// Texture coordinates for the corners of one flat face.
    ///
    /// `corners` are in the piece's own frame and `normal` is the face's
    /// outward normal.
    pub fn face_uvs(self, corners: &[Vector3<f32>], normal: Vector3<f32>) -> Vec<Vector2<f32>> {
        match self {
            Self::Fitted => planar_face_uvs(corners),
            Self::PerMetre(scale) => corners
                .iter()
                .map(|corner| project_at_scale(*corner, normal, scale))
                .collect(),
        }
    }

    /// The density this mapping asks for, or `fallback` if it does not ask for
    /// one.
    ///
    /// For a mesh builder that works in metres throughout and has no way to
    /// express [`Fitted`](Self::Fitted) — a parametric solid, as against a
    /// hull whose faces are whatever the last cut left.
    pub fn per_metre_or(self, fallback: f32) -> f32 {
        match self {
            Self::Fitted => fallback,
            Self::PerMetre(scale) => scale,
        }
    }
}

/// Texture coordinates for a point, projected down its face's dominant axis
/// at a fixed number of coordinates per metre.
///
/// Projecting down an axis rather than along an in-face tangent is what makes
/// the mapping agree with a box's: the six faces of a bevelled box are
/// textured exactly this way, so a fragment's surviving faces keep the
/// markings they had, and only the surfaces it broke along are new.
pub(crate) fn project_at_scale(
    pos: Vector3<f32>,
    normal: Vector3<f32>,
    scale: f32,
) -> Vector2<f32> {
    let (u_axis, v_axis) = tangent_axes(dominant_axis(normal));
    Vector2::new(pos[u_axis] * scale + 0.5, pos[v_axis] * scale + 0.5)
}

/// The mesh of a convex hull, drawn as it collides: one flat-shaded polygon
/// per hull face, textured by a planar projection of that face.
///
/// For a piece whose collider *is* its shape — a shard, a cut stone — this is
/// the honest drawing, and the one that stays honest after the piece breaks
/// off something, because the hull is what the physics engine kept.
pub fn hull_mesh(piece: &PieceHull, uvs: SurfaceUvs) -> Mesh {
    let hull = piece.hull;
    let color = Vector4::new(1.0, 1.0, 1.0, 1.0);
    let mut vertices = Vec::new();
    let mut indices = Vec::new();

    for face in &hull.faces {
        if face.vertex_indices.len() < 3 {
            continue;
        }
        let corners: Vec<Vector3<f32>> = face
            .vertex_indices
            .iter()
            .map(|&i| hull.vertices[i as usize])
            .collect();
        // Read where the piece sits rather than where its own origin is, so
        // that a piece cut out of something keeps the markings it had: two
        // halves of a broken block line up across the break until they move.
        let in_parent: Vec<Vector3<f32>> = corners.iter().map(|c| c + piece.offset).collect();
        let corner_uvs = uvs.face_uvs(&in_parent, face.normal);
        let base = vertices.len() as u32;
        for (corner, uv) in corners.iter().zip(corner_uvs) {
            vertices.push(Vertex {
                pos: *corner,
                color,
                tex_coords: uv,
                normal: face.normal,
                ao: 1.0,
            });
        }
        for i in 1..corners.len() as u32 - 1 {
            indices.extend([base, base + i, base + i + 1]);
        }
    }

    Mesh::new(vertices, indices)
}

/// Project face vertices onto a 2D coordinate frame on the face plane,
/// then normalize so UVs span [0,1] across the face.
pub(crate) fn planar_face_uvs(vertices: &[Vector3<f32>]) -> Vec<Vector2<f32>> {
    if vertices.len() < 2 {
        return vertices.iter().map(|_| Vector2::new(0.5, 0.5)).collect();
    }

    // Tangent: direction from first to second vertex.
    let center = vertices.iter().copied().sum::<Vector3<f32>>() / vertices.len() as f32;
    let edge = vertices[1] - vertices[0];
    let tangent = if edge.magnitude_squared() > 1e-12 {
        edge.normalize()
    } else {
        Vector3::x()
    };

    // Face normal from first triangle, then bitangent.
    let face_normal = if vertices.len() >= 3 {
        let n = (vertices[1] - vertices[0]).cross(&(vertices[2] - vertices[0]));
        if n.magnitude_squared() > 1e-12 {
            n.normalize()
        } else {
            Vector3::z()
        }
    } else {
        Vector3::z()
    };
    let bitangent = face_normal.cross(&tangent).normalize();

    // Project each vertex relative to center.
    let coords: Vec<(f32, f32)> = vertices
        .iter()
        .map(|v| {
            let local = v - center;
            (local.dot(&tangent), local.dot(&bitangent))
        })
        .collect();

    // Normalize to [0,1].
    let (mut min_u, mut max_u) = (f32::MAX, f32::MIN);
    let (mut min_v, mut max_v) = (f32::MAX, f32::MIN);
    for &(u, v) in &coords {
        min_u = min_u.min(u);
        max_u = max_u.max(u);
        min_v = min_v.min(v);
        max_v = max_v.max(v);
    }
    let range_u = (max_u - min_u).max(1e-6);
    let range_v = (max_v - min_v).max(1e-6);

    // Use the larger range for both axes to preserve aspect ratio, and
    // center the shorter axis.
    let range = range_u.max(range_v);
    let offset_u = (range - range_u) * 0.5;
    let offset_v = (range - range_v) * 0.5;

    coords
        .iter()
        .map(|&(u, v)| {
            Vector2::new(
                (u - min_u + offset_u) / range,
                (v - min_v + offset_v) / range,
            )
        })
        .collect()
}

/// A convex hull as a shape, in one colour: flat, so it has no coarser
/// form.
#[derive(Clone)]
pub struct HullSolid {
    hull: ConvexHull,
    /// Where the hull's origin sits in the frame its texture is laid in.
    offset: Vector3<f32>,
    uvs: SurfaceUvs,
    colour: Colour,
}

impl HullSolid {
    /// `hull`, its texture laid by `uvs` from its own origin, in white.
    pub fn new(hull: ConvexHull, uvs: SurfaceUvs) -> Self {
        Self {
            hull,
            offset: Vector3::zeros(),
            uvs,
            colour: Colour::WHITE,
        }
    }

    /// With its texture read as if its origin sat at `offset`: a piece of
    /// something bigger that keeps the markings it had there.
    pub fn offset(mut self, offset: Vector3<f32>) -> Self {
        self.offset = offset;
        self
    }

    /// In `colour`.
    pub fn colour(mut self, colour: Colour) -> Self {
        self.colour = colour;
        self
    }
}

impl Shape for HullSolid {
    fn mesh(&self, _detail: Detail) -> Mesh {
        let mut mesh = hull_mesh(&PieceHull::new(&self.hull, self.offset), self.uvs);
        let colour = self.colour.to_vec4();
        for vertex in &mut mesh.vertices {
            vertex.color = colour;
        }
        mesh
    }

    fn deviation(&self, _detail: Detail) -> f32 {
        0.0
    }

    fn coarsest(&self) -> Detail {
        Detail::FINEST
    }
}

/// The two axes that are not `axis`, in cyclic order so that `axis × u = v` —
/// which is what makes face windings come out consistent.
pub(crate) fn tangent_axes(axis: usize) -> (usize, usize) {
    ((axis + 1) % 3, (axis + 2) % 3)
}

/// Which axis a normal points most nearly along.
pub(crate) fn dominant_axis(normal: Vector3<f32>) -> usize {
    let abs = normal.abs();
    if abs.x >= abs.y && abs.x >= abs.z {
        0
    } else if abs.y >= abs.z {
        1
    } else {
        2
    }
}
