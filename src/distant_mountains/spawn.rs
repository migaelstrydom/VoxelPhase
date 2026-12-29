//! Puts a level's distant mountains into the world, to be drawn.

use std::sync::Arc;

use nalgebra::Vector3;
use specs::{Builder, World, WorldExt};

use super::body::Footing;
use super::config::DistantMountain;
use super::mountain::meshes;
use crate::components::{ModelInstance, Position, Renderable};
use crate::model::{MeshPrimitive, Model, ModelPart};
use crate::rendering::colour::Colour;
use crate::rendering::material::{Material, MaterialId, SurfaceFinish};

/// Their finish: matte, as bare stone is.
const FINISH: SurfaceFinish = SurfaceFinish {
    roughness: 0.95,
    metallic: 0.0,
};

/// What they are drawn in: white, their colour riding on their vertices.
pub fn distant_mountain_material() -> Material {
    Material::coloured(Colour::WHITE).with_finish(FINISH)
}

/// Adds an entity for each of `mountains`, on `footing`, drawn in `material`
/// ([`distant_mountain_material`]).
pub fn spawn_distant_mountains(
    world: &mut World,
    mountains: &[DistantMountain],
    footing: Footing,
    material: MaterialId,
) {
    for asked in mountains {
        let primitives = meshes(asked, footing)
            .into_iter()
            .map(|mesh| MeshPrimitive::new(mesh, material))
            .collect();
        let model = Arc::new(Model::single_level(vec![ModelPart::new(primitives)]));
        let (x, y, z) = asked.at;
        world
            .create_entity()
            .with(Position(Vector3::new(x, y, z)))
            .with(ModelInstance::new(model))
            .with(Renderable)
            .build();
    }
}
