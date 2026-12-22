//! The hard skin of something that bursts, as the bodies it leaves: each
//! piece of a broken look wrapped in one hull.

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, Vector3};

use super::finish::ColliderSurface;
use crate::burst::HuskPiece;
use crate::fit::{look_triangles, HullFitter, Tolerance};
use crate::model::Look;
use crate::rendering::physical_finish::PhysicalSurface;

/// How far a piece's hull is drawn in about its middle, so that neighbours
/// come away from each other cleanly.
const DRAWN_IN: f32 = 0.94;

/// `looks`, each where it was in the whole, as the husk of a body whose
/// origin is at `origin` in the frame they are drawn in.
pub fn husk(looks: Vec<Look>, surface: PhysicalSurface, origin: Vector3<f32>) -> Vec<HuskPiece> {
    let fitter = HullFitter::default();
    looks
        .into_iter()
        .filter_map(|look| {
            let mut triangles = Vec::new();
            look_triangles(&look, &Isometry3::identity(), &mut triangles);
            let count = (3 * triangles.len()).max(1) as f32;
            let centre = triangles
                .iter()
                .flat_map(|t| [t.v0, t.v1, t.v2])
                .fold(Vector3::zeros(), |sum, corner| sum + corner.coords)
                / count;
            for corner in triangles
                .iter_mut()
                .flat_map(|t| [&mut t.v0, &mut t.v1, &mut t.v2])
            {
                corner.coords = centre + (corner.coords - centre) * DRAWN_IN;
            }
            let wrapped = fitter.wrap_triangles(triangles, Tolerance::STANDING)?;
            let at = wrapped.frame.translation.vector;
            Some(HuskPiece::new(
                wrapped
                    .collider()
                    .offset_translation(Vector3::zeros())
                    .with_physical_surface(surface),
                Point3::from(at - origin),
                Arc::new(look.moved(-at)),
            ))
        })
        .collect()
}
