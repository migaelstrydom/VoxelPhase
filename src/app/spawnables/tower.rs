//! Tower spawnable — N identical boxes stacked vertically.

use nalgebra::{Point3, Vector3};
use serde::Deserialize;
use specs::Entity;

use super::box_object::{box_sculpted, crate_surface_at, BoxLook, LooseBox};
use super::shared::orientation::Yaw;
use super::shared::textures::seed_from_position;
use super::{MaterialCtx, Spawnable};
use crate::core::error::EngineResult;
use crate::level::BoxStyle;
use crate::rendering::material::MaterialId;
use crate::sculpture::Sculpture;

#[derive(Deserialize)]
pub struct TowerDef {
    pub base: (f32, f32, f32),
    pub box_half_extents: (f32, f32, f32),
    pub count: u32,
    /// Rotation about `+Y`, in degrees.
    #[serde(default)]
    pub yaw: f32,
    #[serde(default = "TowerDef::default_density")]
    pub density: f32,
}

impl TowerDef {
    pub fn default_density() -> f32 {
        50.0
    }

    /// How its `block`th box looks, from the bottom.
    fn look(&self, block: usize) -> BoxLook {
        BoxLook::new(
            BoxStyle::Random,
            seed_from_position(self.base, block as u32),
        )
    }
}

impl Spawnable for TowerDef {
    fn material_count(&self) -> usize {
        self.count as usize
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let mut mats = Vec::with_capacity(self.count as usize);
        for block in 0..self.count as usize {
            let surface = crate_surface_at(self.density);
            let look = self.look(block);
            mats.push(look.material(surface, ctx.textures, ctx.materials)?);
        }
        Ok(mats)
    }

    fn sculpt_looks(&self) {
        let (x, y, z) = self.box_half_extents;
        box_sculpted(Vector3::new(x, y, z));
    }

    fn spawn(&self, world: &mut specs::World, materials: &[MaterialId]) -> Vec<Entity> {
        let he = Vector3::new(
            self.box_half_extents.0,
            self.box_half_extents.1,
            self.box_half_extents.2,
        );
        let yaw = Yaw::degrees(self.yaw);
        let mut entities = Vec::with_capacity(self.count as usize);
        let mut y = self.base.1;

        for i in 0..self.count as usize {
            y += he.y;
            let pos = Point3::new(self.base.0, y, self.base.2);
            let loose = LooseBox {
                centre: pos,
                half_extents: he,
                yaw,
                material: materials[i],
                surface: crate_surface_at(self.density),
                burns: self.look(i).burns(),
            };
            entities.push(loose.spawn(world));

            y += he.y;
        }

        entities
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`). None of its own: its boxes
/// are `box_object`'s plain box.
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    Vec::new()
}
