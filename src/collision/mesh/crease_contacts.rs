//! Contacts from convex crease edges that run into a faceted shape through a
//! face neither of the crease's own faces would clip against.
//!
//! A face contact clips the shape's face most aligned with the terrain face.
//! On a ridge steeper than 45°, that is a side of a box for both slopes,
//! while the apex comes up through its bottom: neither slope's contact sees
//! it, and the box sank onto the ridge untouched. The crease is pushed out of
//! the shape along whichever of the shape's face normals clears it soonest,
//! of those within the crease's outward cone — so a ridge lifts what rests
//! across it.
//!
//! A crease edge may be one piece of a crease that runs on past it, so a
//! push must clear the whole run: sliding along it meets the next piece.
//! Each face normal is measured two ways: taken square to the edge, against
//! the crease as an endless line, and as it is, against the crease's straight
//! run of edges. Otherwise a face tilted along a pillar's short vertical edges
//! would clear each piece soonest, and walk the shape up the pillar.
//!
//! ```text
//!         ┌───────┐
//!         │   ●   │      push ↑ : clears the apex soonest,
//!         │   ▲   │               and lies between both slopes' normals
//!         └──╱─╲──┘
//!           ╱   ╲
//! ```
//!
//! Round shapes do not need it: their edge contacts find the apex directly.

use nalgebra::{Point3, Vector3};
use smallvec::SmallVec;

use crate::collision::contact::ContactPoint;
use crate::collision::mesh::crease_edges::{convex_creases, ConvexCrease, PatchRidges};
use crate::collision::mesh::seam_filter::FilteredPatch;
use crate::collision::mesh::solid_plane::{clip_segment, SolidPlane};
use crate::collision::mesh::way_out::WaysOut;

/// Shortest a face normal, taken square to a crease, may be and still give a
/// direction: shorter, the face is all but square to the crease itself.
const SQUARE_EPSILON: f32 = 1e-3;

/// Add crease-edge contacts for a convex shape to `out`: the shape given as
/// its face `planes`, and `extent(u)`, the furthest `u · x` over its points.
/// `ridges` are those of `patch`.
pub fn crease_edge_contacts(
    planes: &[SolidPlane],
    extent: impl Fn(&Vector3<f32>) -> f32,
    patch: &FilteredPatch,
    ridges: &PatchRidges,
    ways_out: &WaysOut<impl Fn(&Vector3<f32>) -> f32>,
    margin: f32,
    out: &mut SmallVec<[ContactPoint; 4]>,
) {
    if planes.is_empty() {
        return;
    }
    for ConvexCrease { edge, normal_b } in convex_creases(patch) {
        let Some(clipped) = clip_segment(planes, edge.a, edge.b, margin) else {
            continue;
        };
        let crease = Crease {
            point: edge.a,
            along: (edge.b - edge.a).normalize(),
            run: ridges.straight_run(edge),
            normal_a: edge.normal_a,
            normal_b,
        };
        let Some(push) = shortest_push(planes, &extent, &crease) else {
            continue;
        };
        if push.plane == support_plane(planes, &edge.normal_a)
            || push.plane == support_plane(planes, &normal_b)
        {
            continue;
        }

        let depth = push.distance;
        if depth < -margin
            || ways_out.refute_crease(&[edge.a, edge.b], &[edge.normal_a, normal_b], depth)
        {
            continue;
        }
        for (vertex, point) in clipped.iter().enumerate() {
            out.push(
                ContactPoint::new(
                    *point,
                    -push.outward,
                    depth,
                    edge.feature_id.with_vertex(vertex as u32),
                )
                .on(edge.surface),
            );
        }
    }
}

/// A convex crease edge, as a line: the crease runs on past the edge's ends.
struct Crease {
    /// A point on the crease.
    point: Point3<f32>,
    /// Unit direction the crease runs in.
    along: Vector3<f32>,
    /// The ends of the straight run of crease edges this one is part of.
    run: [Point3<f32>; 2],
    /// Outward normal of the face on one side.
    normal_a: Vector3<f32>,
    /// Outward normal of the face on the other.
    normal_b: Vector3<f32>,
}

/// The move that pushes a crease out of a shape.
struct CreasePush {
    /// The shape face the push is taken from.
    plane: usize,
    /// The direction the shape moves against: the face's normal, either
    /// square to the crease or as it is.
    outward: Vector3<f32>,
    /// How far the shape must move for the crease to clear it.
    distance: f32,
}

/// The face, among those whose normal faces into both of the crease's faces,
/// that clears the crease in the shortest move.
///
/// Each face is tried two ways. Square to the crease, it clears the crease
/// as a line, however far it runs. As it is, it must clear the crease's whole
/// straight run: a crease that ends near the shape, as a crater's radial
/// crease ends at the rim under a slab lying over it, is cleared by the
/// slab's bottom rising, though the crease slopes. Taken as a line, it ran on
/// up into the slab, and the slab was pushed 3 m along its length.
fn shortest_push(
    planes: &[SolidPlane],
    extent: &impl Fn(&Vector3<f32>) -> f32,
    crease: &Crease,
) -> Option<CreasePush> {
    let faces_in = |outward: &Vector3<f32>| {
        outward.dot(&crease.normal_a) < 0.0 && outward.dot(&crease.normal_b) < 0.0
    };
    planes
        .iter()
        .enumerate()
        .flat_map(|(index, plane)| {
            let across = plane.normal - crease.along * plane.normal.dot(&crease.along);
            let square = across
                .try_normalize(SQUARE_EPSILON)
                .map(|outward| CreasePush {
                    plane: index,
                    outward,
                    distance: extent(&outward) - outward.dot(&crease.point.coords),
                });
            let whole = CreasePush {
                plane: index,
                outward: plane.normal,
                distance: crease
                    .run
                    .iter()
                    .map(|end| plane.offset - plane.normal.dot(&end.coords))
                    .fold(f32::NEG_INFINITY, f32::max),
            };
            [square, Some(whole)]
        })
        .flatten()
        .filter(|push| faces_in(&push.outward))
        .min_by(|a, b| a.distance.total_cmp(&b.distance))
}

/// The face a face contact against `normal` clips: the one facing most
/// directly into it.
fn support_plane(planes: &[SolidPlane], normal: &Vector3<f32>) -> usize {
    planes
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| {
            a.normal
                .dot(normal)
                .partial_cmp(&b.normal.dot(normal))
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|(index, _)| index)
        .unwrap_or(0)
}
