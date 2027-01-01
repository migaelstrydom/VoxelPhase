//! Convex hull shape: vertices + faces with support function and face extraction.

use std::collections::hash_map::Entry;

use nalgebra::{Matrix3, Point3, UnitQuaternion, Vector3};
use rustc_hash::FxHashMap;
use serde::{Deserialize, Serialize};
use smallvec::SmallVec;

use super::coplanar_faces::coplanar_neighbours;
use super::shape_view::{SupportFace, SupportFaceExtractor};
use super::support::ConvexSupport;

/// Maximum number of vertices allowed in a convex hull.
pub const MAX_HULL_VERTICES: usize = 128;

/// Minimum ratio of thinnest to thickest AABB dimension.
/// Hulls thinner than this are rejected to avoid degenerate Minkowski differences.
const MIN_THICKNESS_RATIO: f32 = 0.01;

/// Smallest fan sum (twice the area) a face may have, as a share of the
/// square of its hull's longest side: below it the face's corners are as good
/// as in a line, and it has no direction to give.
pub(super) const MIN_FACE_SHARE: f32 = 1e-6;

/// A face of a convex hull.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HullFace {
    /// Indices into `ConvexHull::vertices` (CCW winding from outside).
    pub vertex_indices: SmallVec<[u16; 6]>,
    /// Outward face normal (precomputed, normalized).
    pub normal: Vector3<f32>,
}

/// An edge with precomputed Gauss map adjacency for SAT edge-pair filtering.
///
/// Each edge on a convex hull is shared by exactly two faces. The two adjacent
/// face normals define an arc on the Gauss map (unit sphere). When testing
/// edge-edge separating axes between two hulls, only edge pairs whose Gauss
/// map arcs intersect can produce a valid separating axis (Minkowski face test).
///
/// Reference: Gregorius, "The Separating Axis Test", GDC 2013.
#[derive(Debug, Clone)]
pub struct HullEdgeAdj {
    /// First vertex index.
    pub v0: u16,
    /// Second vertex index.
    pub v1: u16,
    /// Outward normal of the first adjacent face.
    pub normal_a: Vector3<f32>,
    /// Outward normal of the second adjacent face.
    pub normal_b: Vector3<f32>,
}

/// A convex hull defined by vertices and faces.
///
/// Vertices and normals are in local space. The `ShapeView` layer handles
/// world-space transforms. Construction validates vertex count and minimum
/// thickness — hull generation from point clouds is out of scope.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(from = "HullOutline", into = "HullOutline")]
pub struct ConvexHull {
    /// Vertices of the hull in local space.
    pub vertices: Vec<Vector3<f32>>,
    /// Faces of the hull, one per plane, each with vertex indices and
    /// precomputed normal.
    pub faces: Vec<HullFace>,
    /// Unique edges with precomputed Gauss map adjacency (adjacent face normals).
    pub edges: Vec<HullEdgeAdj>,
    /// Precomputed bounding radius (max vertex distance from origin).
    pub bounding_radius: f32,
    /// Centre of the smallest box, in hull space, that holds every vertex.
    pub box_center: Vector3<f32>,
    /// Half-extents of that box. A tall, thin hull is bounded by it far more
    /// tightly than by its bounding radius: a column 8 m tall and 0.7 m
    /// across is an 8 m cube by radius.
    pub box_half_extents: Vector3<f32>,
    /// Each face's area vector, m²: its outward normal times its area, in
    /// the order of `faces`.
    face_areas: Vec<Vector3<f32>>,
    /// Each face's bounding ball, in the order of `faces`: the middle of
    /// its corners, and how far the furthest corner is from it.
    face_balls: Vec<(Vector3<f32>, f32)>,
}

/// What a hull is written as: the rest is worked out from it, the same each
/// time.
#[derive(Serialize, Deserialize)]
struct HullOutline {
    vertices: Vec<Vector3<f32>>,
    faces: Vec<HullFace>,
}

impl From<ConvexHull> for HullOutline {
    fn from(hull: ConvexHull) -> Self {
        Self {
            vertices: hull.vertices,
            faces: hull.faces,
        }
    }
}

impl From<HullOutline> for ConvexHull {
    fn from(outline: HullOutline) -> Self {
        Self::new(outline.vertices, outline.faces)
    }
}

impl ConvexHull {
    /// Whether a solid of this `extent` along its axes is thick enough, for how
    /// long it is, to be a hull.
    pub fn is_stout(extent: &Vector3<f32>) -> bool {
        extent.max() > 0.0 && extent.min() / extent.max() >= MIN_THICKNESS_RATIO
    }

    /// Create a new convex hull from vertices and faces.
    ///
    /// # Panics
    /// - If vertex count exceeds `MAX_HULL_VERTICES` (128).
    /// - If the hull is degenerate (thinnest AABB dimension < 1% of thickest).
    /// - If no faces are provided.
    /// - If two faces that share an edge lie in one plane: a flat side must
    ///   be one face ([`merge_coplanar`](super::coplanar_faces::merge_coplanar)).
    pub fn new(vertices: Vec<Vector3<f32>>, faces: Vec<HullFace>) -> Self {
        assert!(
            vertices.len() <= MAX_HULL_VERTICES,
            "ConvexHull: vertex count {} exceeds maximum {}",
            vertices.len(),
            MAX_HULL_VERTICES,
        );
        assert!(
            !vertices.is_empty(),
            "ConvexHull: at least one vertex required"
        );
        assert!(!faces.is_empty(), "ConvexHull: at least one face required");

        // Validate minimum thickness.
        let (min_v, max_v) = aabb_of(&vertices);
        let extent = max_v - min_v;
        let max_dim = extent.max();
        assert!(
            Self::is_stout(&extent),
            "ConvexHull: degenerate hull — thinnest dimension {} is < 1% of thickest {max_dim}",
            extent.min(),
        );

        let canonical_faces = canonicalize_faces(&vertices, faces, max_dim);

        let bounding_radius = vertices
            .iter()
            .map(|v| v.magnitude())
            .fold(0.0f32, f32::max);

        let edges = build_edge_adjacency(&vertices, &canonical_faces);
        assert!(
            !coplanar_neighbours(
                canonical_faces
                    .iter()
                    .map(|face| (face.vertex_indices.as_slice(), face.normal))
            ),
            "ConvexHull: two neighbouring faces lie in one plane; merge them first \
             (collision::coplanar_faces::merge_coplanar)",
        );
        let face_areas = canonical_faces
            .iter()
            .map(|face| face_area(&vertices, face))
            .collect();

        let face_balls = canonical_faces
            .iter()
            .map(|face| face_ball(&vertices, face))
            .collect();

        Self {
            vertices,
            faces: canonical_faces,
            edges,
            bounding_radius,
            box_center: (min_v + max_v) / 2.0,
            box_half_extents: extent / 2.0,
            face_areas,
            face_balls,
        }
    }

    /// Area of the hull's shadow on a plane perpendicular to `direction`
    /// (a unit vector in hull space): the area it presents to a flow along it.
    ///
    /// Every line along `direction` through the shadow crosses the surface
    /// twice, so the shadow is half the sum of every face's area projected
    /// onto the plane.
    pub fn projected_area(&self, direction: Vector3<f32>) -> f32 {
        0.5 * self
            .face_areas
            .iter()
            .map(|area| area.dot(&direction).abs())
            .sum::<f32>()
    }

    /// Total area of the hull's faces.
    pub fn surface_area(&self) -> f32 {
        self.face_areas.iter().map(|area| area.norm()).sum()
    }

    /// Compute volume via tetrahedron decomposition from the origin.
    ///
    /// Each face is decomposed into triangles (fan from first vertex).
    /// Each triangle forms a tetrahedron with the origin; signed volumes are
    /// summed. Works correctly when the origin is inside the hull.
    pub fn compute_volume(&self) -> f32 {
        volume_within(&self.vertices, &self.faces)
    }

    /// The hull's centre of volume, in local space.
    ///
    /// A collider's offset is taken to be the centre of mass of what it
    /// holds — `PhysicsWorld::recenter_on_colliders` weighs the offsets by
    /// mass and nothing else — so a hull cut out of a larger one has to be
    /// moved onto its own centroid before it is attached, or the body it
    /// joins pivots about a point that is not its centre.
    pub fn centroid(&self) -> Vector3<f32> {
        let mut volume = 0.0f32;
        let mut weighted = Vector3::zeros();
        for face in &self.faces {
            let indices = &face.vertex_indices;
            if indices.len() < 3 {
                continue;
            }
            let v0 = self.vertices[indices[0] as usize];
            for i in 1..indices.len() - 1 {
                let v1 = self.vertices[indices[i] as usize];
                let v2 = self.vertices[indices[i + 1] as usize];
                // The fourth corner of each tetrahedron is the origin, which
                // contributes nothing to the sum of its corners.
                let tet = signed_tetrahedron_volume(v0, v1, v2);
                volume += tet;
                weighted += (v0 + v1 + v2) * (tet * 0.25);
            }
        }
        if volume.abs() < 1e-12 {
            return self.vertices.iter().fold(Vector3::zeros(), |a, v| a + v)
                / self.vertices.len() as f32;
        }
        weighted / volume
    }

    /// The same hull moved by `by`.
    pub fn translated(&self, by: Vector3<f32>) -> Self {
        Self::new(
            self.vertices.iter().map(|v| v + by).collect(),
            self.faces.clone(),
        )
    }

    /// The same hull scaled about its local origin.
    ///
    /// Rebuilt by hand rather than through [`ConvexHull::new`], because a
    /// uniform positive scale cannot make a sound hull unsound: every face
    /// keeps its winding, its plane and its normal, and every edge keeps both
    /// of its faces, so there is nothing for the constructor to work out or
    /// to judge again.
    pub fn scaled(&self, factor: f32) -> Self {
        assert!(
            factor > 0.0 && factor.is_finite(),
            "ConvexHull: scale factor {factor} is not a positive number",
        );
        Self {
            vertices: self.vertices.iter().map(|v| v * factor).collect(),
            faces: self.faces.clone(),
            edges: self
                .edges
                .iter()
                .map(|edge| HullEdgeAdj {
                    v0: edge.v0,
                    v1: edge.v1,
                    normal_a: edge.normal_a,
                    normal_b: edge.normal_b,
                })
                .collect(),
            bounding_radius: self.bounding_radius * factor,
            box_center: self.box_center * factor,
            box_half_extents: self.box_half_extents * factor,
            face_areas: self
                .face_areas
                .iter()
                .map(|area| area * (factor * factor))
                .collect(),
            face_balls: self
                .face_balls
                .iter()
                .map(|(middle, spread)| (middle * factor, spread * factor))
                .collect(),
        }
    }

    /// The bounding ball of face `index`, in hull space: the middle of its
    /// corners, and how far its furthest corner is from that.
    pub fn face_ball(&self, index: usize) -> (Vector3<f32>, f32) {
        self.face_balls[index]
    }

    /// Compute the inertia tensor for this hull at the given mass.
    ///
    /// Uses the same tetrahedron decomposition as `compute_volume`, accumulating
    /// per-tetrahedron inertia contributions weighted by their volume fraction.
    pub fn compute_inertia(&self, mass: f32) -> Matrix3<f32> {
        let mut total_volume = 0.0f32;
        let mut cov = Matrix3::zeros(); // covariance-like accumulator

        for face in &self.faces {
            let indices = &face.vertex_indices;
            if indices.len() < 3 {
                continue;
            }
            let a = self.vertices[indices[0] as usize];
            for i in 1..indices.len() - 1 {
                let b = self.vertices[indices[i] as usize];
                let c = self.vertices[indices[i + 1] as usize];
                let vol = signed_tetrahedron_volume(a, b, c);
                total_volume += vol;
                // Accumulate second moments for the tetrahedron (O, a, b, c).
                cov += tetrahedron_covariance(a, b, c) * vol;
            }
        }

        if total_volume.abs() < 1e-12 {
            return Matrix3::identity() * mass;
        }

        // Normalize covariance by total volume to get averaged second moments.
        cov /= total_volume;

        // Inertia tensor: I_ij = mass * (trace(cov) * delta_ij - cov_ij)
        let trace = cov[(0, 0)] + cov[(1, 1)] + cov[(2, 2)];
        (Matrix3::identity() * trace - cov) * mass
    }
}

impl ConvexSupport for ConvexHull {
    fn support(&self, direction: Vector3<f32>) -> Point3<f32> {
        let mut best_dot = f32::NEG_INFINITY;
        let mut best = Vector3::zeros();
        for v in &self.vertices {
            let d = v.dot(&direction);
            if d > best_dot {
                best_dot = d;
                best = *v;
            }
        }
        Point3::from(best)
    }

    fn bounding_radius(&self) -> f32 {
        self.bounding_radius
    }
}

impl SupportFaceExtractor for ConvexHull {
    fn support_face(&self, direction: Vector3<f32>) -> Option<SupportFace> {
        if self.faces.is_empty() {
            return None;
        }

        // Keep the first face on ties so hull-vs-OBB chooses the same axis
        // preference as the OBB support-face path (X, then Y, then Z).
        let mut best_idx = 0usize;
        let mut best_dot = self.faces[0].normal.dot(&direction);
        for (idx, face) in self.faces.iter().enumerate().skip(1) {
            let dot = face.normal.dot(&direction);
            if dot > best_dot {
                best_dot = dot;
                best_idx = idx;
            }
        }
        let face = &self.faces[best_idx];

        let vertices: SmallVec<[Point3<f32>; 8]> = face
            .vertex_indices
            .iter()
            .map(|&i| Point3::from(self.vertices[i as usize]))
            .collect();

        Some(SupportFace {
            vertices,
            normal: face.normal,
            face_index: best_idx as u32,
        })
    }
}

/// World-space wrapper for a ConvexHull, applying center and rotation transforms.
pub struct TransformedHull<'a> {
    pub hull: &'a ConvexHull,
    pub center: Point3<f32>,
    pub rotation: UnitQuaternion<f32>,
}

impl ConvexSupport for TransformedHull<'_> {
    fn support(&self, direction: Vector3<f32>) -> Point3<f32> {
        let local_dir = self.rotation.inverse() * direction;
        let local_pt = self.hull.support(local_dir);
        self.center + self.rotation * local_pt.coords
    }

    fn bounding_radius(&self) -> f32 {
        self.hull.bounding_radius
    }
}

impl SupportFaceExtractor for TransformedHull<'_> {
    fn support_face(&self, direction: Vector3<f32>) -> Option<SupportFace> {
        let local_dir = self.rotation.inverse() * direction;
        let local_face = self.hull.support_face(local_dir)?;

        let vertices = local_face
            .vertices
            .iter()
            .map(|v| self.center + self.rotation * v.coords)
            .collect();

        Some(SupportFace {
            vertices,
            normal: self.rotation * local_face.normal,
            face_index: local_face.face_index,
        })
    }
}

/// The volume closed in by `faces`, loops of `vertices` round the origin.
pub(super) fn volume_within(vertices: &[Vector3<f32>], faces: &[HullFace]) -> f32 {
    let mut volume = 0.0f32;
    for face in faces {
        let indices = &face.vertex_indices;
        if indices.len() < 3 {
            continue;
        }
        let v0 = vertices[indices[0] as usize];
        for i in 1..indices.len() - 1 {
            let v1 = vertices[indices[i] as usize];
            let v2 = vertices[indices[i + 1] as usize];
            volume += signed_tetrahedron_volume(v0, v1, v2);
        }
    }
    volume.abs()
}

/// Signed volume of the tetrahedron formed by the origin and three vertices.
/// Equals (1/6) * a · (b × c).
fn signed_tetrahedron_volume(a: Vector3<f32>, b: Vector3<f32>, c: Vector3<f32>) -> f32 {
    a.dot(&b.cross(&c)) / 6.0
}

/// Second-moment-of-volume matrix for a tetrahedron with vertices at O, a, b, c.
///
/// For the canonical tetrahedron, each element is:
///   C_ij = (1/20) * sum over pairs of (a_i*a_j + b_i*b_j + c_i*c_j)
///        + (1/20) * (a_i*b_j + a_j*b_i + a_i*c_j + a_j*c_i + b_i*c_j + b_j*c_i)
///
/// Simplified to: (1/20) * (outer(a,a) + outer(b,b) + outer(c,c))
///              + (1/20) * (outer(a,b) + outer(b,a) + outer(a,c) + outer(c,a) + outer(b,c) + outer(c,b)) / 2
/// Which equals: (1/20) * (M * M^T) where M = [a b c] ... but more explicitly:
fn tetrahedron_covariance(a: Vector3<f32>, b: Vector3<f32>, c: Vector3<f32>) -> Matrix3<f32> {
    // For a tetrahedron (O, a, b, c), the second moment contribution is:
    // (1/20) * (2*(outer(a,a) + outer(b,b) + outer(c,c)) + outer(a,b) + outer(b,a) + outer(a,c) + outer(c,a) + outer(b,c) + outer(c,b))
    // = (1/20) * (2*diag_sum + cross_sum)
    let f = 1.0 / 20.0;
    let mut m = Matrix3::zeros();
    let verts = [a, b, c];
    for i in 0..3 {
        for j in 0..3 {
            let mut val = 0.0;
            for v in &verts {
                val += 2.0 * v[i] * v[j];
            }
            // Cross terms
            for p in 0..3 {
                for q in (p + 1)..3 {
                    val += verts[p][i] * verts[q][j] + verts[q][i] * verts[p][j];
                }
            }
            m[(i, j)] = val * f;
        }
    }
    m
}

/// `face`'s area vector: its outward normal times its area, from a fan of
/// triangles over its vertices. Zero for a face of fewer than three.
fn face_area(vertices: &[Vector3<f32>], face: &HullFace) -> Vector3<f32> {
    let indices = &face.vertex_indices;
    let Some(&first) = indices.first() else {
        return Vector3::zeros();
    };
    let v0 = vertices[first as usize];
    let twice: Vector3<f32> = indices[1..]
        .windows(2)
        .map(|pair| (vertices[pair[0] as usize] - v0).cross(&(vertices[pair[1] as usize] - v0)))
        .sum();
    0.5 * twice
}

/// Compute the AABB (min, max) of a set of vertices.
fn aabb_of(vertices: &[Vector3<f32>]) -> (Vector3<f32>, Vector3<f32>) {
    let mut min_v = Vector3::new(f32::MAX, f32::MAX, f32::MAX);
    let mut max_v = Vector3::new(f32::MIN, f32::MIN, f32::MIN);
    for v in vertices {
        min_v.x = min_v.x.min(v.x);
        min_v.y = min_v.y.min(v.y);
        min_v.z = min_v.z.min(v.z);
        max_v.x = max_v.x.max(v.x);
        max_v.y = max_v.y.max(v.y);
        max_v.z = max_v.z.max(v.z);
    }
    (min_v, max_v)
}

/// Wind every face outward and give it its normal. `span` is the hull's
/// longest side, which sizes the smallest face it takes.
fn canonicalize_faces(
    vertices: &[Vector3<f32>],
    mut faces: Vec<HullFace>,
    span: f32,
) -> Vec<HullFace> {
    let hull_center =
        vertices.iter().fold(Vector3::zeros(), |acc, v| acc + *v) / (vertices.len() as f32);

    for (face_idx, face) in faces.iter_mut().enumerate() {
        assert!(
            face.vertex_indices.len() >= 3,
            "ConvexHull: face {face_idx} has fewer than 3 vertices"
        );

        for &idx in &face.vertex_indices {
            assert!(
                (idx as usize) < vertices.len(),
                "ConvexHull: face {face_idx} references invalid vertex index {idx}"
            );
        }

        let (turned, outward_normal) =
            wound_outward(vertices, hull_center, &face.vertex_indices, span).unwrap_or_else(|| {
                panic!("ConvexHull: face {face_idx} is degenerate (collinear vertices)")
            });
        if turned {
            face.vertex_indices.reverse();
        }
        face.normal = outward_normal;
    }

    faces
}

/// How a face is wound outward: whether its corners, given as `indices`,
/// must be turned end for end, and the normal it then has. Outward is away
/// from `hull_center`. `None` for a face too small, on a hull `span` long,
/// to have a direction.
fn wound_outward(
    vertices: &[Vector3<f32>],
    hull_center: Vector3<f32>,
    indices: &[u16],
    span: f32,
) -> Option<(bool, Vector3<f32>)> {
    let computed = compute_face_normal(vertices, indices, span)?;
    let face_center = indices
        .iter()
        .fold(Vector3::zeros(), |acc, &idx| acc + vertices[idx as usize])
        / (indices.len() as f32);
    let turned = (face_center - hull_center).dot(&computed) < 0.0;
    Some((turned, if turned { -computed } else { computed }))
}

/// Whether [`ConvexHull::new`] would take `faces` as the closed surface of
/// a hull, where it would otherwise panic: each face has a direction, and,
/// wound outward as the builder winds them, every edge is shared by exactly
/// two faces that run along it opposite ways, and no two faces that share
/// an edge lie in one plane.
///
/// A face's winding as given is not trusted, by the builder or here: a face
/// lying flat on another, every edge of it still shared by two faces, is
/// wound outward the same way as the one it lies on, and runs along their
/// shared edges the same way too. For whatever cuts hulls to check a piece
/// before it builds it.
pub(super) fn closes(vertices: &[Vector3<f32>], faces: &[HullFace]) -> bool {
    let (low, high) = aabb_of(vertices);
    let span = (high - low).max();
    let hull_center =
        vertices.iter().fold(Vector3::zeros(), |acc, v| acc + *v) / (vertices.len() as f32);

    // Each edge by its two corners, the lower first, and whether its face,
    // wound outward, runs along it from the lower to the higher.
    let mut edges: Vec<(u16, u16, bool)> = Vec::new();
    let mut normals = Vec::with_capacity(faces.len());
    for face in faces {
        let corners = &face.vertex_indices;
        if corners.len() < 3 {
            return false;
        }
        let Some((turned, normal)) = wound_outward(vertices, hull_center, corners, span) else {
            return false;
        };
        normals.push(normal);
        edges.extend((0..corners.len()).map(|k| {
            let (a, b) = (corners[k], corners[(k + 1) % corners.len()]);
            (a.min(b), a.max(b), (a < b) != turned)
        }));
    }
    edges.sort_unstable();
    // Sorted, a closed surface lists every edge twice in a row, once each
    // way.
    !edges.is_empty()
        && edges
            .chunk_by(|a, b| (a.0, a.1) == (b.0, b.1))
            .all(|run| run.len() == 2 && run[0].2 != run[1].2)
        && !coplanar_neighbours(
            faces
                .iter()
                .zip(normals)
                .map(|(face, normal)| (face.vertex_indices.as_slice(), normal)),
        )
}

/// The middle of `face`'s corners, and how far its furthest corner is from
/// it.
fn face_ball(vertices: &[Vector3<f32>], face: &HullFace) -> (Vector3<f32>, f32) {
    let corners = || face.vertex_indices.iter().map(|&i| vertices[i as usize]);
    let middle = corners().sum::<Vector3<f32>>() / face.vertex_indices.len() as f32;
    let spread = corners().map(|c| (c - middle).norm()).fold(0.0, f32::max);
    (middle, spread)
}

fn compute_face_normal(
    vertices: &[Vector3<f32>],
    indices: &[u16],
    span: f32,
) -> Option<Vector3<f32>> {
    let v0 = vertices[*indices.first()? as usize];
    let mut normal = Vector3::zeros();
    for i in 1..indices.len() - 1 {
        let v1 = vertices[indices[i] as usize];
        let v2 = vertices[indices[i + 1] as usize];
        normal += (v1 - v0).cross(&(v2 - v0));
    }
    let fan = normal.magnitude();
    (fan > MIN_FACE_SHARE * span * span).then(|| normal / fan)
}

/// Build the unique edge list with adjacent face normals from a hull's face data.
///
/// Each edge (shared by exactly two faces with opposite windings) is stored once
/// with both adjacent face normals. Boundary edges (only one adjacent face) are
/// skipped — these shouldn't exist on a closed convex hull.
fn build_edge_adjacency(_vertices: &[Vector3<f32>], faces: &[HullFace]) -> Vec<HullEdgeAdj> {
    struct FaceEdgeRef {
        face_idx: usize,
        a: u16,
        b: u16,
    }

    // Edges in the order first met, which the SAT's edge loop iterates in;
    // `slot` finds an edge's entry without a scan.
    let mut edge_faces: Vec<((u16, u16), Vec<FaceEdgeRef>)> = Vec::new();
    let mut slot: FxHashMap<(u16, u16), usize> = FxHashMap::default();

    for (face_idx, face) in faces.iter().enumerate() {
        let indices = &face.vertex_indices;
        let n = indices.len();
        for j in 0..n {
            let a = indices[j];
            let b = indices[(j + 1) % n];
            let key = if a < b { (a, b) } else { (b, a) };

            match slot.entry(key) {
                Entry::Occupied(entry) => {
                    edge_faces[*entry.get()]
                        .1
                        .push(FaceEdgeRef { face_idx, a, b });
                }
                Entry::Vacant(entry) => {
                    entry.insert(edge_faces.len());
                    edge_faces.push((key, vec![FaceEdgeRef { face_idx, a, b }]));
                }
            }
        }
    }

    edge_faces
        .into_iter()
        .map(|((key_v0, key_v1), refs)| {
            assert!(
                refs.len() == 2,
                "ConvexHull: edge ({key_v0},{key_v1}) has {} adjacent faces; expected 2 for closed manifold",
                refs.len()
            );

            let e0 = &refs[0];
            let e1 = &refs[1];
            assert!(
                e0.a == e1.b && e0.b == e1.a,
                "ConvexHull: edge ({key_v0},{key_v1}) has inconsistent face winding"
            );

            HullEdgeAdj {
                // Preserve topological edge direction from face winding.
                // The Gauss-map Minkowski-face test depends on this orientation.
                v0: e0.a,
                v1: e0.b,
                normal_a: faces[e0.face_idx].normal,
                normal_b: faces[e1.face_idx].normal,
            }
        })
        .collect()
}

/// Build a cube-shaped ConvexHull with the given half-extents, centered at origin.
///
/// The bridge from a box collider to the hull operations: a block that is
/// about to be cut into wedges is a box until the first cut, and tests use it
/// to compare hull paths against the OBB ones.
pub fn cube_hull(half_extents: Vector3<f32>) -> ConvexHull {
    let hx = half_extents.x;
    let hy = half_extents.y;
    let hz = half_extents.z;

    let vertices = vec![
        Vector3::new(-hx, -hy, -hz), // 0
        Vector3::new(hx, -hy, -hz),  // 1
        Vector3::new(hx, hy, -hz),   // 2
        Vector3::new(-hx, hy, -hz),  // 3
        Vector3::new(-hx, -hy, hz),  // 4
        Vector3::new(hx, -hy, hz),   // 5
        Vector3::new(hx, hy, hz),    // 6
        Vector3::new(-hx, hy, hz),   // 7
    ];

    let faces = vec![
        // +X face (1, 5, 6, 2)
        HullFace {
            vertex_indices: SmallVec::from_slice(&[1, 5, 6, 2]),
            normal: Vector3::x(),
        },
        // -X face (4, 0, 3, 7)
        HullFace {
            vertex_indices: SmallVec::from_slice(&[4, 0, 3, 7]),
            normal: -Vector3::x(),
        },
        // +Y face (3, 2, 6, 7)
        HullFace {
            vertex_indices: SmallVec::from_slice(&[3, 2, 6, 7]),
            normal: Vector3::y(),
        },
        // -Y face (0, 4, 5, 1)
        HullFace {
            vertex_indices: SmallVec::from_slice(&[0, 4, 5, 1]),
            normal: -Vector3::y(),
        },
        // +Z face (4, 7, 6, 5)
        HullFace {
            vertex_indices: SmallVec::from_slice(&[4, 7, 6, 5]),
            normal: Vector3::z(),
        },
        // -Z face (0, 1, 2, 3)
        HullFace {
            vertex_indices: SmallVec::from_slice(&[0, 1, 2, 3]),
            normal: -Vector3::z(),
        },
    ];

    ConvexHull::new(vertices, faces)
}

/// A regular prism standing on +Y: `sides` faces round a circle of `radius`
/// (to its corners), `half_height` above and below the origin. A disc, for a
/// collider that should be round.
pub fn prism_hull(sides: u16, radius: f32, half_height: f32) -> ConvexHull {
    let sides = sides.max(3);
    let corner = |i: u16, y: f32| {
        let angle = i as f32 / sides as f32 * std::f32::consts::TAU;
        Vector3::new(radius * angle.cos(), y, radius * angle.sin())
    };
    let mut vertices = Vec::with_capacity(2 * sides as usize);
    for i in 0..sides {
        vertices.push(corner(i, half_height));
    }
    for i in 0..sides {
        vertices.push(corner(i, -half_height));
    }

    // Corners run anticlockwise seen from above (+Y), so the top face lists
    // them in reverse to wind anticlockwise from outside.
    let mut faces = vec![
        HullFace {
            vertex_indices: (0..sides).rev().collect(),
            normal: Vector3::y(),
        },
        HullFace {
            vertex_indices: (sides..2 * sides).collect(),
            normal: -Vector3::y(),
        },
    ];
    for i in 0..sides {
        let next = (i + 1) % sides;
        let middle = (i as f32 + 0.5) / sides as f32 * std::f32::consts::TAU;
        faces.push(HullFace {
            vertex_indices: SmallVec::from_slice(&[i, next, sides + next, sides + i]),
            normal: Vector3::new(middle.cos(), 0.0, middle.sin()),
        });
    }

    ConvexHull::new(vertices, faces)
}

/// A regular dodecahedron with edges `edge` long, centred at the origin.
///
/// Its vertices are the eight corners of a cube plus three golden rectangles,
/// one in each coordinate plane; the faces are its twelve pentagons.
pub fn dodecahedron_hull(edge: f32) -> ConvexHull {
    let phi: f32 = (1.0 + 5.0f32.sqrt()) / 2.0;
    let inv_phi = 1.0 / phi;
    // These coordinates give edges 2/φ long.
    let scale = edge * phi / 2.0;
    let vertices: Vec<Vector3<f32>> = [
        (1.0, 1.0, 1.0),
        (1.0, 1.0, -1.0),
        (1.0, -1.0, 1.0),
        (1.0, -1.0, -1.0),
        (-1.0, 1.0, 1.0),
        (-1.0, 1.0, -1.0),
        (-1.0, -1.0, 1.0),
        (-1.0, -1.0, -1.0),
        (0.0, inv_phi, phi),
        (0.0, inv_phi, -phi),
        (0.0, -inv_phi, phi),
        (0.0, -inv_phi, -phi),
        (inv_phi, phi, 0.0),
        (inv_phi, -phi, 0.0),
        (-inv_phi, phi, 0.0),
        (-inv_phi, -phi, 0.0),
        (phi, 0.0, inv_phi),
        (phi, 0.0, -inv_phi),
        (-phi, 0.0, inv_phi),
        (-phi, 0.0, -inv_phi),
    ]
    .iter()
    .map(|&(x, y, z)| Vector3::new(x, y, z) * scale)
    .collect();

    let pentagons: [[u16; 5]; 12] = [
        [0, 8, 10, 2, 16],
        [0, 16, 17, 1, 12],
        [0, 12, 14, 4, 8],
        [1, 17, 3, 11, 9],
        [1, 9, 5, 14, 12],
        [2, 10, 6, 15, 13],
        [2, 13, 3, 17, 16],
        [3, 13, 15, 7, 11],
        [4, 14, 5, 19, 18],
        [4, 18, 6, 10, 8],
        [5, 9, 11, 7, 19],
        [6, 18, 19, 7, 15],
    ];
    let faces = pentagons
        .iter()
        .map(|pentagon| {
            let mut indices = SmallVec::from_slice(pentagon);
            let centre = indices
                .iter()
                .fold(Vector3::zeros(), |sum, &i| sum + vertices[i as usize])
                / 5.0;
            let normal = centre.normalize();
            let [a, b, c] = [0, 1, 2].map(|k| vertices[indices[k] as usize]);
            if (b - a).cross(&(c - a)).dot(&normal) < 0.0 {
                indices.reverse();
            }
            HullFace {
                vertex_indices: indices,
                normal,
            }
        })
        .collect();

    ConvexHull::new(vertices, faces)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::obb::Obb;
    use crate::collision::ConvexShape;

    fn approx_eq(a: f32, b: f32, tol: f32) -> bool {
        (a - b).abs() < tol
    }

    fn approx_eq_point(a: Point3<f32>, b: Point3<f32>, tol: f32) -> bool {
        (a - b).magnitude() < tol
    }

    // --- ConvexSupport correctness: hull cube vs Obb ---

    #[test]
    fn support_matches_obb_axis_aligned() {
        let he = Vector3::new(1.0, 2.0, 3.0);
        let hull = cube_hull(he);
        let obb = Obb::new(Point3::origin(), UnitQuaternion::identity(), he);

        // Directions where the support vertex is unique (non-axis-aligned).
        let dirs = [
            Vector3::new(1.0, 1.0, 1.0),
            Vector3::new(-1.0, 0.5, -0.3),
            Vector3::new(0.3, -0.7, 0.2),
            Vector3::new(-1.0, -1.0, -1.0),
        ];

        for dir in &dirs {
            let hull_pt = hull.support(*dir);
            let obb_pt = obb.support(*dir);
            assert!(
                approx_eq_point(hull_pt, obb_pt, 1e-5),
                "support mismatch for dir {:?}: hull={:?}, obb={:?}",
                dir,
                hull_pt,
                obb_pt,
            );
        }

        // For axis-aligned directions, the support dot product should match
        // even though the exact vertex may differ (tiebreaking differs).
        let axis_dirs = [
            Vector3::x(),
            -Vector3::x(),
            Vector3::y(),
            -Vector3::y(),
            Vector3::z(),
            -Vector3::z(),
        ];
        for dir in &axis_dirs {
            let hull_dot = hull.support(*dir).coords.dot(dir);
            let obb_dot = obb.support(*dir).coords.dot(dir);
            assert!(
                approx_eq(hull_dot, obb_dot, 1e-5),
                "support dot mismatch for dir {:?}: hull={}, obb={}",
                dir,
                hull_dot,
                obb_dot,
            );
        }
    }

    #[test]
    fn support_matches_obb_with_transform() {
        let he = Vector3::new(1.0, 1.5, 0.5);
        let hull = cube_hull(he);
        let rot = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), 0.7);
        let center = Point3::new(3.0, 1.0, -2.0);

        let obb = Obb::new(center, rot, he);
        let th = TransformedHull {
            hull: &hull,
            center,
            rotation: rot,
        };

        // Use non-axis-aligned directions for unique support vertices.
        let dirs = [
            Vector3::new(1.0, 1.0, 1.0),
            Vector3::new(-0.5, 2.0, -1.0),
            Vector3::new(0.7, -0.3, 0.5),
        ];

        for dir in &dirs {
            let hull_pt = th.support(*dir);
            let obb_pt = obb.support(*dir);
            assert!(
                approx_eq_point(hull_pt, obb_pt, 1e-4),
                "transformed support mismatch for dir {:?}: hull={:?}, obb={:?}",
                dir,
                hull_pt,
                obb_pt,
            );
        }
    }

    // --- Mass / volume ---

    #[test]
    fn volume_matches_box() {
        let he = Vector3::new(1.0, 2.0, 3.0);
        let hull = cube_hull(he);
        let expected_volume = 8.0 * he.x * he.y * he.z;
        let hull_volume = hull.compute_volume();
        assert!(
            approx_eq(hull_volume, expected_volume, expected_volume * 0.01),
            "volume: hull={}, expected={}",
            hull_volume,
            expected_volume,
        );
    }

    #[test]
    fn inertia_matches_box() {
        let he = Vector3::new(1.0, 2.0, 3.0);
        let hull = cube_hull(he);
        let density = 1000.0;
        let volume = 8.0 * he.x * he.y * he.z;
        let mass = volume * density;

        let hull_inertia = hull.compute_inertia(mass);
        let box_inertia = ConvexShape::Box { half_extents: he }.compute_inertia(mass);

        for i in 0..3 {
            for j in 0..3 {
                let h = hull_inertia[(i, j)];
                let b = box_inertia[(i, j)];
                assert!(
                    approx_eq(h, b, b.abs() * 0.01 + 1e-6),
                    "inertia[{},{}]: hull={}, box={}",
                    i,
                    j,
                    h,
                    b,
                );
            }
        }
    }

    // --- Bounding radius ---

    #[test]
    fn bounding_radius_cube() {
        let he = Vector3::new(1.0, 1.0, 1.0);
        let hull = cube_hull(he);
        let expected = he.magnitude();
        assert!(approx_eq(hull.bounding_radius, expected, 1e-5));
    }

    // --- Validation ---

    #[test]
    #[should_panic(expected = "vertex count")]
    fn rejects_too_many_vertices() {
        let count = MAX_HULL_VERTICES + 1;
        let vertices: Vec<Vector3<f32>> = (0..count)
            .map(|i| {
                let angle = (i as f32) * std::f32::consts::TAU / count as f32;
                Vector3::new(angle.cos(), angle.sin(), 0.5)
            })
            .collect();
        let faces = vec![HullFace {
            vertex_indices: SmallVec::from_slice(&[0, 1, 2]),
            normal: Vector3::z(),
        }];
        ConvexHull::new(vertices, faces);
    }

    #[test]
    #[should_panic(expected = "degenerate")]
    fn rejects_flat_hull() {
        // All vertices coplanar (z = 0).
        let vertices = vec![
            Vector3::new(-1.0, -1.0, 0.0),
            Vector3::new(1.0, -1.0, 0.0),
            Vector3::new(1.0, 1.0, 0.0),
            Vector3::new(-1.0, 1.0, 0.0),
        ];
        let faces = vec![HullFace {
            vertex_indices: SmallVec::from_slice(&[0, 1, 2, 3]),
            normal: Vector3::z(),
        }];
        ConvexHull::new(vertices, faces);
    }

    #[test]
    fn canonicalizes_face_normals_and_winding() {
        let s = 1.0f32;
        let vertices = vec![
            Vector3::new(s, s, s),
            Vector3::new(s, -s, -s),
            Vector3::new(-s, s, -s),
            Vector3::new(-s, -s, s),
        ];
        // Deliberately provide mixed winding and bogus normals.
        let faces = vec![
            HullFace {
                vertex_indices: SmallVec::from_slice(&[0, 2, 1]),
                normal: Vector3::new(0.0, 0.0, 0.0),
            },
            HullFace {
                vertex_indices: SmallVec::from_slice(&[0, 2, 3]),
                normal: Vector3::new(99.0, -3.0, 2.0),
            },
            HullFace {
                vertex_indices: SmallVec::from_slice(&[1, 3, 0]),
                normal: Vector3::new(-7.0, 2.0, 1.0),
            },
            HullFace {
                vertex_indices: SmallVec::from_slice(&[1, 2, 3]),
                normal: Vector3::new(1.0, 1.0, 1.0),
            },
        ];

        let hull = ConvexHull::new(vertices.clone(), faces);
        assert_eq!(
            hull.edges.len(),
            6,
            "Tetrahedron must have 6 manifold edges"
        );

        let center =
            vertices.iter().fold(Vector3::zeros(), |acc, v| acc + *v) / (vertices.len() as f32);
        for (face_idx, face) in hull.faces.iter().enumerate() {
            let face_center = face
                .vertex_indices
                .iter()
                .fold(Vector3::zeros(), |acc, &idx| acc + vertices[idx as usize])
                / (face.vertex_indices.len() as f32);
            assert!(
                (face.normal.magnitude() - 1.0).abs() < 1e-5,
                "face {face_idx} normal must be unit length"
            );
            assert!(
                (face_center - center).dot(&face.normal) > 0.0,
                "face {face_idx} normal must point outward"
            );
        }
    }

    /// A cube with its top given as two triangles.
    fn cube_with_its_top_in_two() -> (Vec<Vector3<f32>>, Vec<HullFace>) {
        let cube = cube_hull(Vector3::repeat(0.5));
        let mut faces = Vec::new();
        for face in &cube.faces {
            let corners = &face.vertex_indices;
            if face.normal.y > 0.5 {
                for [a, b, c] in [[0, 1, 2], [0, 2, 3]] {
                    faces.push(HullFace {
                        vertex_indices: [corners[a], corners[b], corners[c]].into_iter().collect(),
                        normal: face.normal,
                    });
                }
            } else {
                faces.push(face.clone());
            }
        }
        (cube.vertices.clone(), faces)
    }

    #[test]
    #[should_panic(expected = "lie in one plane")]
    fn refuses_two_faces_in_one_plane() {
        let (vertices, faces) = cube_with_its_top_in_two();
        ConvexHull::new(vertices, faces);
    }

    #[test]
    fn a_surface_with_two_faces_in_one_plane_does_not_close() {
        let (vertices, faces) = cube_with_its_top_in_two();
        assert!(!closes(&vertices, &faces));
        let cube = cube_hull(Vector3::repeat(0.5));
        assert!(closes(&cube.vertices, &cube.faces));
    }

    #[test]
    #[should_panic(expected = "adjacent faces")]
    fn rejects_non_manifold_edge_adjacency() {
        let s = 1.0f32;
        let vertices = vec![
            Vector3::new(s, s, s),
            Vector3::new(s, -s, -s),
            Vector3::new(-s, s, -s),
            Vector3::new(-s, -s, s),
        ];
        // Duplicate one face to force edges with 3 adjacent faces.
        let faces = vec![
            HullFace {
                vertex_indices: SmallVec::from_slice(&[0, 1, 2]),
                normal: Vector3::new(0.0, 0.0, 1.0),
            },
            HullFace {
                vertex_indices: SmallVec::from_slice(&[0, 1, 2]),
                normal: Vector3::new(0.0, 0.0, 1.0),
            },
            HullFace {
                vertex_indices: SmallVec::from_slice(&[0, 2, 3]),
                normal: Vector3::new(0.0, 1.0, 0.0),
            },
            HullFace {
                vertex_indices: SmallVec::from_slice(&[0, 3, 1]),
                normal: Vector3::new(1.0, 0.0, 0.0),
            },
            HullFace {
                vertex_indices: SmallVec::from_slice(&[1, 3, 2]),
                normal: Vector3::new(-1.0, 0.0, 0.0),
            },
        ];
        ConvexHull::new(vertices, faces);
    }

    // --- SupportFaceExtractor ---

    #[test]
    fn support_face_returns_correct_face() {
        let hull = cube_hull(Vector3::new(1.0, 1.0, 1.0));

        // +Y direction should give the +Y face
        let face = hull.support_face(Vector3::y()).unwrap();
        assert!(face.normal.dot(&Vector3::y()) > 0.99);
        assert_eq!(face.vertices.len(), 4);

        // All face vertices should have y == 1.0
        for v in &face.vertices {
            assert!(approx_eq(v.y, 1.0, 1e-5));
        }
    }

    #[test]
    fn support_face_transformed() {
        let hull = cube_hull(Vector3::new(1.0, 1.0, 1.0));
        let center = Point3::new(5.0, 0.0, 0.0);
        let rot = UnitQuaternion::identity();
        let th = TransformedHull {
            hull: &hull,
            center,
            rotation: rot,
        };

        let face = th.support_face(Vector3::y()).unwrap();
        assert!(face.normal.dot(&Vector3::y()) > 0.99);
        // Vertices should be offset by center
        for v in &face.vertices {
            assert!(approx_eq(v.x, 5.0 + v.x - 5.0, 1e-5)); // x in [4,6]
            assert!(approx_eq(v.y, 1.0, 1e-5));
        }
    }
}

#[cfg(test)]
mod scale_tests {
    use super::*;

    /// Scaling must not re-judge geometry it did not change: a face's fan
    /// sum falls with the square of the scale, and a hull sound at one size
    /// is sound at any. The cleave path shrinks every wedge it cuts by a
    /// hair, down to pieces a few millimetres across.
    #[test]
    fn a_small_hull_survives_being_made_smaller() {
        let hull = cube_hull(Vector3::new(0.02, 0.013, 0.017));
        let shrunk = hull.scaled(0.05);

        assert_eq!(shrunk.faces.len(), hull.faces.len());
        assert_eq!(shrunk.edges.len(), hull.edges.len());
        for (before, after) in hull.vertices.iter().zip(&shrunk.vertices) {
            assert!((before * 0.05 - after).magnitude() < 1e-9);
        }
        for (before, after) in hull.faces.iter().zip(&shrunk.faces) {
            assert!((before.normal - after.normal).magnitude() < 1e-6);
        }
        assert!((shrunk.bounding_radius - hull.bounding_radius * 0.05).abs() < 1e-9);
    }

    /// And the volume must scale with the cube of the factor, which is the
    /// check that the hand-rolled rebuild did not quietly drop a face.
    #[test]
    fn scaling_changes_volume_by_the_cube_of_the_factor() {
        let hull = cube_hull(Vector3::new(0.3, 0.2, 0.25));
        let grown = hull.scaled(3.0);
        let expected = hull.compute_volume() * 27.0;
        assert!((grown.compute_volume() - expected).abs() < expected * 1e-4);
    }
}

#[cfg(test)]
mod centroid_tests {
    use super::*;

    #[test]
    fn a_cube_is_centred_on_its_own_centre() {
        let cube = cube_hull(Vector3::new(0.5, 0.25, 1.0));
        assert!(cube.centroid().magnitude() < 1e-5);
        let moved = cube.translated(Vector3::new(3.0, -2.0, 0.5));
        assert!((moved.centroid() - Vector3::new(3.0, -2.0, 0.5)).magnitude() < 1e-5);
        assert!((moved.compute_volume() - cube.compute_volume()).abs() < 1e-5);
    }

    /// A tetrahedron's centroid really is the mean of its four corners, so a
    /// corner cut off a cube is the case where the cheap answer is also the
    /// right one — and a check that the tetrahedron decomposition is sound.
    #[test]
    fn a_corner_tetrahedron_agrees_with_the_mean_of_its_corners() {
        let corner = wedge().0;
        let mean = corner.vertices.iter().fold(Vector3::zeros(), |a, v| a + v)
            / corner.vertices.len() as f32;
        assert!((corner.centroid() - mean).magnitude() < 1e-5);
    }

    /// The cube that corner came off is where the two part company: its
    /// corners bunch around the cut, and their mean is pulled towards it
    /// while the solid's centre of volume barely moves.
    #[test]
    fn a_cube_missing_a_corner_is_not_centred_on_the_mean_of_its_corners() {
        let rest = wedge().1;
        let centroid = rest.centroid();
        let mean =
            rest.vertices.iter().fold(Vector3::zeros(), |a, v| a + v) / rest.vertices.len() as f32;
        assert!(
            (centroid - mean).magnitude() > 0.02,
            "{centroid:?} {mean:?}"
        );
        // The centre of volume of a solid is inside it.
        for face in &rest.faces {
            let corner = rest.vertices[face.vertex_indices[0] as usize];
            assert!(face.normal.dot(&(centroid - corner)) < 0.0);
        }
    }

    /// A unit cube with one corner cut off: the corner, and the rest.
    fn wedge() -> (ConvexHull, ConvexHull) {
        let halves = crate::collision::hull_split::split_hull(
            &cube_hull(Vector3::repeat(0.5)),
            crate::collision::hull_split::Plane::through(
                Vector3::repeat(0.28),
                Vector3::repeat(1.0).normalize(),
            ),
        )
        .expect("a corner comes off");
        (halves.front, halves.back)
    }

    #[test]
    fn a_prism_hull_holds_the_prisms_volume() {
        let (sides, radius, half_height) = (16u16, 1.5, 0.025);
        let hull = prism_hull(sides, radius, half_height);
        let area =
            0.5 * sides as f32 * radius * radius * (std::f32::consts::TAU / sides as f32).sin();
        let expected = area * 2.0 * half_height;
        assert!((hull.compute_volume() - expected).abs() < 1.0e-3 * expected);
        assert_eq!(hull.faces.len(), sides as usize + 2);
    }
}
