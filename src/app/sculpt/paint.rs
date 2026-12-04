//! Parts in a material, mottled and shaded where they meet, for the looks
//! not yet made as sculptures (`crate::sculpture`).

use super::parts::SculptedPart;
use crate::model::{MeshPrimitive, Model, ModelPart};
use crate::sculpture::{ContactShade, Mottle, Tint};
use crate::shape::Ellipsoid;

/// `parts` as one model, mottled and shaded where they meet.
pub fn painted_model(parts: &[SculptedPart], mottle: &Mottle, shade: &ContactShade) -> Model {
    Model::single_level(vec![ModelPart::new(painted_meshes(parts, mottle, shade))])
}

/// Each of `parts` as its own mesh, in their order, mottled and shaded
/// where they meet: for a form whose parts are drawn apart (a compound that
/// can break).
pub fn painted_meshes(
    parts: &[SculptedPart],
    mottle: &Mottle,
    shade: &ContactShade,
) -> Vec<MeshPrimitive> {
    let mut meshes: Vec<MeshPrimitive> = parts
        .iter()
        .map(|part| {
            let mut mesh = part.mesh();
            mottle.paint(&mut mesh);
            mesh
        })
        .collect();
    let shapes: Vec<Ellipsoid> = parts.iter().map(|part| part.shape).collect();
    shade.shade(&mut meshes, &shapes);
    meshes
}
