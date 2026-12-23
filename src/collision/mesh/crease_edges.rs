//! The convex crease edges of a patch, and the region each one owns.
//!
//! A convex crease is a ridge in the mesh: a thin post's upright edges, a
//! wall's corner, a hilltop fold. A shape past both of a crease's faces is
//! closest to the crease itself, and no face contact reaches it:
//!
//! ```text
//!        ●  ← in the crease's region:
//!         ╲    past face a's side and face b's side of it
//!   ▓▓▓▓▓▓▓┐
//!   ▓▓▓▓▓▓▓│ b
//!   ▓▓▓▓▓▓▓│
//!      a
//! ```
//!
//! Concave creases own no region: the faces either side of a valley meet
//! whatever rests in it.

use nalgebra::{Point3, Vector3};
use smallvec::SmallVec;

use crate::collision::mesh::corner_index::CornerIndex;
use crate::collision::mesh::seam_filter::{ContactEdge, ContactFace, FilteredPatch};

/// A convex crease edge with its neighbouring face's normal.
pub struct ConvexCrease<'a> {
    /// The edge, walked in its owning face's winding.
    pub edge: &'a ContactEdge,
    /// Outward normal of the face across the edge.
    pub normal_b: Vector3<f32>,
}

impl ConvexCrease<'_> {
    /// Whether `direction`, from a point on the crease out to a shape, lies
    /// in the crease's region: past the side of the crease each face is on.
    pub fn owns(&self, direction: &Vector3<f32>) -> bool {
        let run = self.edge.b - self.edge.a;
        let into_face_a = self.edge.normal_a.cross(&run);
        let into_face_b = -self.normal_b.cross(&run);
        direction.dot(&into_face_a) <= 0.0 && direction.dot(&into_face_b) <= 0.0
    }
}

/// Every convex crease in `patch`, once each.
pub fn convex_creases(patch: &FilteredPatch) -> impl Iterator<Item = ConvexCrease<'_>> {
    patch.boundary_edges.iter().filter_map(|edge| {
        let normal_b = edge.normal_b?;
        // Each crease is listed once from each side, walked in opposite
        // directions.
        let canonical = (edge.a.x, edge.a.y, edge.a.z) < (edge.b.x, edge.b.y, edge.b.z);
        (canonical && is_convex(edge, &normal_b)).then_some(ConvexCrease { edge, normal_b })
    })
}

/// A convex crease of one face: a ridge a shape lying across it may be pushed
/// off over.
pub struct Ridge {
    /// Outward normal of the face across the crease.
    pub normal_b: Vector3<f32>,
    /// The ends of the straight crease this one is a piece of.
    pub run: [Point3<f32>; 2],
}

/// A patch's convex creases, from both sides, gathered once and looked up by
/// their ends: each face's ridges, and how far each crease runs on.
///
/// Most edges of a patch are not ridges: under a slab on flat ground every
/// edge is the patch's rim, and a face has none.
pub struct PatchRidges<'a> {
    /// Every convex crease edge, each side of a crease listed as its own
    /// face's edge: the patch's, then those of its border.
    creases: SmallVec<[ConvexCrease<'a>; 8]>,
    /// How many of `creases` are the patch's own.
    own: usize,
    /// `creases` by their ends.
    by_end: CornerIndex,
}

impl<'a> PatchRidges<'a> {
    /// The convex creases of `patch`.
    pub fn of(patch: &'a FilteredPatch) -> Self {
        let convex = |edge: &'a ContactEdge| {
            let normal_b = edge.normal_b?;
            is_convex(edge, &normal_b).then_some(ConvexCrease { edge, normal_b })
        };
        let mut creases: SmallVec<[ConvexCrease; 8]> =
            patch.boundary_edges.iter().filter_map(convex).collect();
        let own = creases.len();
        creases.extend(patch.border.creases.iter().filter_map(convex));
        let ends = creases.iter().enumerate();
        let by_end =
            CornerIndex::new(ends.flat_map(|(i, crease)| [(crease.edge.a, i), (crease.edge.b, i)]));
        Self {
            creases,
            own,
            by_end,
        }
    }

    /// `face`'s convex creases.
    pub fn of_face(&self, face: &ContactFace) -> SmallVec<[Ridge; 3]> {
        face.vertices
            .iter()
            .flat_map(|corner| {
                let from_here = self.by_end.at(corner).filter(|&i| i < self.own);
                from_here
                    .map(|i| &self.creases[i])
                    .filter(move |crease| crease.edge.a == *corner)
            })
            .filter(|crease| owns_edge(face, crease.edge))
            .map(|crease| Ridge {
                normal_b: crease.normal_b,
                run: self.straight_run(crease.edge),
            })
            .collect()
    }

    /// The ends of the straight crease `edge` is one piece of: on through
    /// every convex crease edge that carries on in its direction, over the
    /// patch's border if it runs on there.
    ///
    /// A crease is only as long as it runs. A thin pillar's upright edge comes
    /// in short pieces stacked into one line up the pillar, and a box skewered
    /// on it clears no piece by moving along it: the next piece is there. A
    /// crater's radial crease ends at the rim, and a slab lying over it clears
    /// it by rising a few millimetres.
    pub fn straight_run(&self, edge: &ContactEdge) -> [Point3<f32>; 2] {
        let Some(along) = (edge.b - edge.a).try_normalize(f32::EPSILON) else {
            return [edge.a, edge.b];
        };
        [self.run_on(edge.a, -along), self.run_on(edge.b, along)]
    }

    /// The far end of the crease from `end`, walking on in `direction`.
    fn run_on(&self, mut end: Point3<f32>, direction: Vector3<f32>) -> Point3<f32> {
        // No straight run is longer than all the creases there are.
        for _ in 0..self.creases.len() {
            let next = self.by_end.at(&end).find_map(|i| {
                let edge = self.creases[i].edge;
                let far = if end == edge.a { edge.b } else { edge.a };
                let on = (far - end).try_normalize(f32::EPSILON)?;
                (on.dot(&direction) > STRAIGHT_DOT).then_some(far)
            });
            match next {
                Some(far) => end = far,
                None => break,
            }
        }
        end
    }
}

/// Whether `edge` is `face`'s side of its crease: both ends are the face's,
/// and the edge was walked in the face's plane rather than its neighbour's.
fn owns_edge(face: &ContactFace, edge: &ContactEdge) -> bool {
    face.vertices.contains(&edge.a)
        && face.vertices.contains(&edge.b)
        && edge.normal_a.dot(&face.normal) > OWN_SIDE_DOT
}

/// How nearly, as a cosine, the next crease edge must carry on in a crease's
/// direction to be more of the same crease.
const STRAIGHT_DOT: f32 = 0.95;

/// How closely an edge's own face normal must match a face for the edge to
/// be that face's side of a crease, rather than its neighbour's. The two
/// sides of one crease share their ends.
const OWN_SIDE_DOT: f32 = 0.99;

/// Whether the crease folds away from the shape's side, as a ridge does,
/// rather than towards it, as a valley does.
///
/// Edges run in their triangle's winding, which is counter-clockwise about
/// its normal, so the face lies to the left: along `normal_a × (b - a)`. A
/// convex neighbour's normal points away from that side.
fn is_convex(edge: &ContactEdge, normal_b: &Vector3<f32>) -> bool {
    let into_face_a = edge.normal_a.cross(&(edge.b - edge.a));
    normal_b.dot(&into_face_a) < 0.0
}
