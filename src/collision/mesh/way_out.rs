//! Whether a shape is as deep in a solid as one of its faces or creases says.
//!
//! A face says a shape is in the solid by as much as the shape reaches under
//! its plane, and a crease by as much as the shape must move to clear it. Both
//! speak of a plane or a line that runs on past the solid, and a shape that
//! stands beside the solid is under the one and across the other without
//! being in it:
//!
//! ```text
//!               F
//!     ▓▓▓▓▓▓▓▓▓▓▓▓│ ┌─────┐      under F by d, yet clear of G:
//!     ▓▓▓▓▓▓▓▓▓▓▓▓│G│     │ ↕ d  beside the solid, and F says nothing
//!     ▓▓▓▓▓▓▓▓▓▓▓▓│ └─────┘
//! ```
//!
//! Two things a claim must be, then, to be how deep the shape is.
//!
//! It must be *met*: some of the face, or of the crease, is in the shape. A
//! shape beside the solid meets neither, however far under the plane it is.
//! The one shape that is under a face it does not meet comes in through a
//! face beside it that the solid runs on to (a shard leaning in under flat
//! ground, its tip under the next triangle), and that face does not fall
//! away.
//!
//! And it must be the *shortest way out*. If all of F is behind G, a shape
//! clear of G is clear of F: what G asks of the shape is enough for F too,
//! and a contact that asks more is not how deep the shape is. This needs no
//! tolerance for the line between beside and in: as the shape goes in past G,
//! what F may ask grows from nothing with it. Only a face the solid is convex
//! towards is a way out: G behind F as well as F behind G. The far side of a
//! mound is no way out of the ground in front of it. The face with the
//! shortest way out is never refuted by another, so a shape that is in the
//! solid is always told so by some face it meets.

use std::cell::OnceCell;

use nalgebra::{Point3, Vector3};

use crate::collision::contact::ContactPoint;
use crate::collision::mesh::corner_index::CornerIndex;
use crate::collision::mesh::seam_filter::{ContactFace, COPLANAR_DOT};
use crate::collision::mesh::solid_plane::{clip_segment, meets_polygon, SolidPlane};

/// Tolerance for calling a point behind a plane, or inside a shape.
const BEHIND_EPSILON: f32 = 1e-4;

/// How much sooner, in metres, another way out of a solid must be for a
/// shape to take it rather than the way a feature pushes along. Where two
/// agree, as the faces of flat ground do, each keeps its own.
pub const WAY_OUT_PREFERENCE: f32 = 1.0e-3;

/// The ways a convex shape may leave the solid a patch is the surface of:
/// out through each of its faces.
pub struct WaysOut<'a, R> {
    /// The shape's own faces; none, for a shape without flat ones.
    planes: &'a [SolidPlane],
    /// The shape's centre.
    centre: Point3<f32>,
    /// How far the shape reaches from its centre against a normal.
    reach: R,
    /// The faces of the patch.
    faces: &'a [ContactFace],
    /// How far the shape must go to be clear of each of `faces`, along its
    /// normal. Worked out once a claim is checked against them.
    outs: OnceCell<Vec<f32>>,
    /// `faces` by their corners. Worked out once a face's neighbours are
    /// asked for.
    by_corner: OnceCell<CornerIndex>,
}

impl<'a, R: Fn(&Vector3<f32>) -> f32> WaysOut<'a, R> {
    /// The ways out through `faces` for the shape with these `planes`, centred
    /// at `centre`, which reaches `reach(n)` from there in the direction `-n`.
    pub fn new(
        planes: &'a [SolidPlane],
        centre: Point3<f32>,
        reach: R,
        faces: &'a [ContactFace],
    ) -> Self {
        Self {
            planes,
            centre,
            reach,
            faces,
            outs: OnceCell::new(),
            by_corner: OnceCell::new(),
        }
    }

    /// Whether the shape is not as deep in the solid as `contact` of `face`
    /// claims.
    pub fn refute_face(&self, face: &ContactFace, contact: &ContactPoint) -> bool {
        let depth = contact.raw_depth;
        if depth <= WAY_OUT_PREFERENCE {
            return false;
        }
        if !self.holds(&contact.point) && !self.meets(face) && !self.reaches_under(face) {
            return true;
        }
        // What is under `face` by `depth` is as far behind a face at an angle
        // to it as `depth` times the cosine, so only a steep fold refutes it.
        let steep = |other: &ContactFace| {
            depth * (1.0 - face.normal.dot(&other.normal)) > WAY_OUT_PREFERENCE
        };
        self.sooner_than(depth)
            .filter(|other| steep(other))
            .any(|other| self.clears(&face.vertices, &[face.normal], other))
    }

    /// Whether the shape is not as deep in the solid as the crease from
    /// `ends`, between faces of these `normals`, claims by `depth`.
    pub fn refute_crease(
        &self,
        ends: &[Point3<f32>; 2],
        normals: &[Vector3<f32>; 2],
        depth: f32,
    ) -> bool {
        depth > WAY_OUT_PREFERENCE
            && (clip_segment(self.planes, ends[0], ends[1], BEHIND_EPSILON).is_none()
                || self
                    .sooner_than(depth)
                    .any(|other| self.clears(ends, normals, other)))
    }

    /// Whether `point` is in the shape.
    fn holds(&self, point: &Point3<f32>) -> bool {
        self.planes
            .iter()
            .all(|plane| plane.normal.dot(&point.coords) <= plane.offset + BEHIND_EPSILON)
    }

    /// Whether any of `face` is in the shape.
    fn meets(&self, face: &ContactFace) -> bool {
        meets_polygon(self.planes, &face.vertices, BEHIND_EPSILON)
    }

    /// Whether the shape comes in under `face` through a face beside it that
    /// does not fall away from it.
    fn reaches_under(&self, face: &ContactFace) -> bool {
        let by_corner = self.by_corner.get_or_init(|| {
            CornerIndex::new(self.faces.iter().enumerate().flat_map(|(i, face)| {
                let corners = face.vertices.iter();
                corners.map(move |corner| (*corner, i))
            }))
        });
        let beside = face.vertices.iter().flat_map(|at| by_corner.at(at));
        beside.map(|i| &self.faces[i]).any(|other| {
            let shared = other
                .vertices
                .iter()
                .filter(|corner| face.vertices.contains(corner))
                .count();
            let falls_away =
                other.normal.dot(&face.normal) < COPLANAR_DOT && is_behind(other, face);
            (2..face.vertices.len().max(3)).contains(&shared) && !falls_away && self.meets(other)
        })
    }

    /// The faces the shape is clear of by going less than `depth` out through
    /// them.
    fn sooner_than(&self, depth: f32) -> impl Iterator<Item = &'a ContactFace> + '_ {
        let outs = self.outs.get_or_init(|| {
            let out = |face: &ContactFace| match face.vertices[..] {
                [at, _, _, ..] => (self.reach)(&face.normal) - (self.centre - at).dot(&face.normal),
                _ => f32::INFINITY,
            };
            self.faces.iter().map(out).collect()
        });
        self.faces
            .iter()
            .zip(outs)
            .filter(move |(_, out)| *out + WAY_OUT_PREFERENCE < depth)
            .map(|(face, _)| face)
    }

    /// Whether a shape clear of `other` is clear of the feature with these
    /// `corners`, on faces of these `normals`.
    fn clears(
        &self,
        corners: &[Point3<f32>],
        normals: &[Vector3<f32>],
        other: &ContactFace,
    ) -> bool {
        let at = other.vertices[0];
        let ahead = |p: &Point3<f32>| (p - at).dot(&other.normal);
        corners.iter().all(|corner| ahead(corner) <= BEHIND_EPSILON)
            && normals
                .iter()
                .all(|normal| (other.centroid() - corners[0]).dot(normal) <= BEHIND_EPSILON)
    }
}

/// Whether `face`'s middle lies behind `plane_of`'s plane.
fn is_behind(face: &ContactFace, plane_of: &ContactFace) -> bool {
    (face.centroid() - plane_of.vertices[0]).dot(&plane_of.normal) <= 0.0
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use nalgebra::{Isometry3, UnitQuaternion};

    use super::*;
    use crate::collision::convex_hull::{cube_hull, ConvexHull, HullFace};
    use crate::collision::dispatch::generate_mesh_manifold;
    use crate::collision::mesh::seam_filter::{filter_patch, FilteredPatch};
    use crate::collision::shape_view::ShapeView;
    use crate::collision::{ConvexShape, SurfaceId, TriangleSurface, AABB};

    const MARGIN: f32 = 0.02;
    /// How far a shape set down flush stands off what it is beside, m.
    const FLUSH: f32 = 0.0015;

    /// A convex solid with these corners and face loops, anticlockwise seen
    /// from outside.
    fn solid(corners: &[[f32; 3]], faces: &[&[u16]]) -> ConvexHull {
        let corners: Vec<Vector3<f32>> = corners.iter().map(|c| Vector3::from(*c)).collect();
        let faces = faces
            .iter()
            .map(|loop_| {
                let [a, b, c] = [0, 1, 2].map(|i| corners[loop_[i] as usize]);
                HullFace {
                    vertex_indices: loop_.iter().copied().collect(),
                    normal: (b - a).cross(&(c - a)).normalize(),
                }
            })
            .collect();
        ConvexHull::new(corners, faces)
    }

    /// A bar along z, 4 m long, of this outline, anticlockwise seen from +z.
    fn bar(outline: &[[f32; 2]]) -> ConvexHull {
        let end = |z: f32| outline.iter().map(move |[x, y]| [*x, *y, z]);
        let corners: Vec<[f32; 3]> = end(2.0).chain(end(-2.0)).collect();
        let n = outline.len() as u16;
        let mut faces: Vec<Vec<u16>> = vec![(0..n).collect(), (n..2 * n).rev().collect()];
        faces.extend((0..n).map(|i| {
            let next = (i + 1) % n;
            vec![i, n + i, n + next, next]
        }));
        let faces: Vec<&[u16]> = faces.iter().map(Vec::as_slice).collect();
        solid(&corners, &faces)
    }

    /// The surface of `hull` as a patch of triangles.
    fn surface(hull: &ConvexHull) -> FilteredPatch {
        let corners: Vec<Point3<f32>> = hull.vertices.iter().map(|v| Point3::from(*v)).collect();
        let triangles: Vec<[u32; 3]> = hull
            .faces
            .iter()
            .flat_map(|face| {
                let v = &face.vertex_indices;
                (1..v.len() - 1).map(|i| [v[0], v[i], v[i + 1]].map(u32::from))
            })
            .collect();
        let triangles = TriangleSurface::new(&corners, &triangles, SurfaceId::UNSPECIFIED);
        let all = AABB::from_center_half_extents(Point3::origin(), Vector3::repeat(9.0));
        filter_patch(&triangles.patch(&all, &Isometry3::identity()), COPLANAR_DOT)
    }

    fn cube(half: f32) -> [ConvexShape; 2] {
        let half = Vector3::repeat(half);
        [
            ConvexShape::Box { half_extents: half },
            ConvexShape::Hull {
                hull: Arc::new(cube_hull(half)),
            },
        ]
    }

    /// What `patch` says of `shape` placed so: each contact's depth and normal.
    fn met(
        shape: &ConvexShape,
        center: Point3<f32>,
        rotation: UnitQuaternion<f32>,
        patch: &FilteredPatch,
    ) -> Vec<(f32, Vector3<f32>)> {
        let view = ShapeView {
            center,
            rotation,
            shape,
        };
        generate_mesh_manifold(&view, patch, MARGIN)
            .points
            .iter()
            .map(|contact| (contact.raw_depth, contact.normal))
            .collect()
    }

    fn deepest(contacts: &[(f32, Vector3<f32>)]) -> f32 {
        contacts.iter().map(|c| c.0).fold(f32::MIN, f32::max)
    }

    fn about_z(angle: f32) -> UnitQuaternion<f32> {
        UnitQuaternion::from_axis_angle(&Vector3::z_axis(), angle)
    }

    /// Under a wall that leans out over it, a cube is under the top too, and
    /// stands clear of both.
    #[test]
    fn a_shape_beside_a_solid_is_no_depth_in_it() {
        // The right wall leans out to the top at 45°.
        let patch = surface(&bar(&[[-2.0, -1.0], [0.0, -1.0], [1.0, 0.0], [-2.0, 0.0]]));
        let out = Vector3::new(1.0, -1.0, 0.0).normalize();
        for shape in cube(0.3) {
            // At the brink, reaching past it and above the top.
            let at = Point3::new(0.9, -0.1, 0.0) + out * (0.3 + FLUSH);
            let contacts = met(&shape, at, about_z(-std::f32::consts::FRAC_PI_4), &patch);
            assert!(!contacts.is_empty(), "{shape:?}: flush, and not met");
            assert!(deepest(&contacts) <= 0.0, "{shape:?}: {contacts:?}");
        }
    }

    /// Let into a wall by a few millimetres, a cube is that deep in the
    /// solid, though its foot is far under the top.
    #[test]
    fn a_shape_a_little_way_in_past_a_wall_is_in_by_that_much() {
        let patch = surface(&bar(&[[-2.0, -2.0], [0.0, -2.0], [0.0, 0.0], [-2.0, 0.0]]));
        for lap in [0.001, 0.003, 0.03] {
            for shape in cube(0.3) {
                let at = Point3::new(0.3 - lap, -0.1, 0.0);
                let contacts = met(&shape, at, UnitQuaternion::identity(), &patch);
                let off = (deepest(&contacts) - lap).abs();
                assert!(
                    off <= WAY_OUT_PREFERENCE + 1.0e-4,
                    "{shape:?}, {lap} in: {contacts:?}"
                );
            }
        }
    }

    /// Resting on the top, whole or hanging half over the brink, or driven
    /// into it, a cube is as deep as it is under the top, and is lifted.
    #[test]
    fn a_shape_on_or_in_a_solid_is_as_deep_as_it_is() {
        let patch = surface(&bar(&[[-2.0, -2.0], [0.0, -2.0], [0.0, 0.0], [-2.0, 0.0]]));
        for x in [-1.0, -0.2, 0.0, 0.2] {
            for depth in [0.004, 0.05] {
                for shape in cube(0.3) {
                    let at = Point3::new(x, 0.3 - depth, 0.0);
                    let contacts = met(&shape, at, UnitQuaternion::identity(), &patch);
                    let lifted = contacts
                        .iter()
                        .any(|(d, n)| (d - depth).abs() < 1.0e-4 && n.y > 0.99);
                    assert!(lifted, "{shape:?} at {x}, {depth} in: {contacts:?}");
                }
            }
        }
    }

    /// A steep ridge, its apex at the origin.
    fn ridge() -> FilteredPatch {
        surface(&bar(&[[-1.0, -1.7], [1.0, -1.7], [0.0, 0.0]]))
    }

    /// A bar with an upright side and, under it, a side that slopes in: beside
    /// a solid's wall it reaches above the brink and below it, and of its faces
    /// only the slope faces into both the wall and the top.
    fn chamfered() -> ConvexShape {
        let outline = [
            [-0.4, 0.0],
            [0.3, -0.7],
            [0.4, -0.7],
            [0.4, 0.8],
            [-0.4, 0.8],
        ];
        ConvexShape::Hull {
            hull: Arc::new(bar(&outline)),
        }
    }

    /// What a solid with a brink at the origin says of `chamfered`, its upright
    /// side `off` the wall and the top of its slope 0.3 m under the brink.
    fn beside_the_brink(off: f32) -> Vec<(f32, Vector3<f32>)> {
        let patch = surface(&bar(&[[-2.0, -2.0], [0.0, -2.0], [0.0, 0.0], [-2.0, 0.0]]));
        let at = Point3::new(0.4 + off, -0.3, 0.0);
        met(&chamfered(), at, UnitQuaternion::identity(), &patch)
    }

    #[test]
    fn a_crease_a_shape_lies_along_is_no_depth_in_it() {
        let contacts = beside_the_brink(FLUSH);
        assert!(!contacts.is_empty(), "flush, and not met");
        assert!(deepest(&contacts) <= 0.0, "{contacts:?}");
    }

    #[test]
    fn a_crease_a_little_way_into_a_shape_is_in_it_by_that_much() {
        for lap in [0.003, 0.03] {
            let contacts = beside_the_brink(-lap);
            let off = (deepest(&contacts) - lap).abs();
            assert!(off <= WAY_OUT_PREFERENCE + 1.0e-4, "{lap} in: {contacts:?}");
        }
    }

    #[test]
    fn a_shape_across_a_crease_is_lifted_off_it() {
        for depth in [0.004, 0.05] {
            for shape in cube(0.3) {
                let at = Point3::new(0.05, 0.3 - depth, 0.0);
                let contacts = met(&shape, at, UnitQuaternion::identity(), &ridge());
                let lifted = contacts
                    .iter()
                    .any(|(d, n)| (d - depth).abs() < 1.0e-4 && n.y > 0.99);
                assert!(lifted, "{shape:?}, {depth} in: {contacts:?}");
            }
        }
    }

    /// A shard that goes into flat ground through one triangle and leans in
    /// under the next is met at its tip, though it is in no part of that
    /// triangle: the ground runs on from the one to the other.
    #[test]
    fn a_shard_leaning_under_flat_ground_is_met_at_its_tip() {
        let corners = [
            Point3::new(-2.0, 0.0, -2.0),
            Point3::new(-2.0, 0.0, 2.0),
            Point3::new(0.0, 0.0, 2.0),
            Point3::new(0.0, 0.0, -2.0),
            Point3::new(2.0, 0.0, 0.0),
        ];
        // The left half is one face and the right another.
        let ground = [[0, 1, 2], [0, 2, 3], [3, 2, 4]];
        let triangles = TriangleSurface::new(&corners, &ground, SurfaceId::UNSPECIFIED);
        let all = AABB::from_center_half_extents(Point3::origin(), Vector3::repeat(9.0));
        let patch = filter_patch(&triangles.patch(&all, &Isometry3::identity()), COPLANAR_DOT);
        assert_eq!(patch.faces.len(), 2);

        let tip = Vector3::new(-0.05, -0.03, 0.0);
        let shard = solid(
            &[
                tip.into(),
                [0.9, 0.3, 0.1],
                [0.9, 0.3, -0.1],
                [0.9, 0.45, 0.0],
            ],
            &[&[0, 2, 1], &[0, 1, 3], &[0, 3, 2], &[1, 2, 3]],
        );
        let shape = ConvexShape::Hull {
            hull: Arc::new(shard),
        };
        let contacts = met(&shape, Point3::origin(), UnitQuaternion::identity(), &patch);
        assert!((deepest(&contacts) - 0.03).abs() < 1.0e-4, "{contacts:?}");
    }
}
