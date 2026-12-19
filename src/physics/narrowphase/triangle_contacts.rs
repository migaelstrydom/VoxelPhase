//! Contacts of a convex collider against triangles that do not move, wherever
//! they come from: static geometry's patches, or a static body's triangle
//! surface.
//!
//! ```text
//!   shape ──query box──▶ triangles ──seam filter──▶ mesh manifold ─────────┐
//!                                                                         ├─▶ manifold
//!   shape + travel ──▶ the same, where it will be ──▶ rewound to now ──────┘
//!                                     (speculative: only surfaces not touched now)
//! ```
//!
//! Normals point from the triangles toward the shape, so the triangles' side
//! is body A of the pair.

use nalgebra::Vector3;

use crate::collision::contact::ContactManifold;
use crate::collision::dispatch;
use crate::collision::mesh::seam_filter::{filter_patch, COPLANAR_DOT};
use crate::collision::shape_view::ShapeView;
use crate::collision::{MeshPatch, AABB};

use super::speculative::{merge_uncovered, rewind_to_now};

/// The manifold of the convex shape `view` against the triangles `patches`
/// gives for a world-space query box: its contacts now and, when `travel`
/// (its displacement over the frame) is given, speculative contacts against
/// the surfaces it will meet by the end of the frame that it does not touch
/// already, so a ball rolling along the floor still sees the wall ahead.
pub(super) fn convex_vs_triangles(
    view: &ShapeView,
    travel: Option<Vector3<f32>>,
    contact_margin: f32,
    patches: impl Fn(&AABB) -> MeshPatch,
) -> ContactManifold {
    let mut manifold = meet_triangles(view, &patches, contact_margin);
    if let Some(travel) = travel {
        let predicted_view = ShapeView {
            center: view.center + travel,
            rotation: view.rotation,
            shape: view.shape,
        };
        let mut predicted = meet_triangles(&predicted_view, &patches, contact_margin);
        rewind_to_now(&mut predicted, None, travel);
        merge_uncovered(&mut manifold, &predicted);
    }
    manifold
}

/// The convex shape `view` against the triangles round it, through the seam
/// filter and the mesh pipeline.
fn meet_triangles(
    view: &ShapeView,
    patches: &impl Fn(&AABB) -> MeshPatch,
    contact_margin: f32,
) -> ContactManifold {
    let patch = patches(&view.query_aabb(contact_margin));
    let filtered = filter_patch(&patch, COPLANAR_DOT);
    dispatch::generate_mesh_manifold(view, &filtered, contact_margin)
}
