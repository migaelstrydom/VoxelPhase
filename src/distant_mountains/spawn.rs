//! Puts a level's distant mountains into the world, to be drawn.

use std::sync::Arc;

use nalgebra::Vector3;
use specs::{Builder, World, WorldExt};

use super::config::DistantMountain;
use super::mountain::{sheets, Footing};
use crate::components::{ModelInstance, Position, Renderable};
use crate::model::{MeshPrimitive, Model, ModelPart};
use crate::rendering::colour::Colour;
use crate::rendering::material::{Material, MaterialId, SurfaceFinish};
use crate::shape::Shape;

/// Their finish: matte, as bare stone is.
const FINISH: SurfaceFinish = SurfaceFinish {
    roughness: 0.95,
    metallic: 0.0,
};

/// Their stone, linear: a dark blue slate, which the haze lightens.
const STONE: Colour = Colour {
    r: 0.11,
    g: 0.125,
    b: 0.16,
    a: 1.0,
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
        let meshes = sheets(asked, footing)
            .into_iter()
            .map(|sheet| MeshPrimitive::new(sheet.colour(STONE).mesh(), material))
            .collect();
        let model = Arc::new(Model::single_level(vec![ModelPart::new(meshes)]));
        let (x, y, z) = asked.at;
        world
            .create_entity()
            .with(Position(Vector3::new(x, y, z)))
            .with(ModelInstance::new(model))
            .with(Renderable)
            .build();
    }
}
