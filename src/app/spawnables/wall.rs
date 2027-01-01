//! BoxWall spawnable — grid of boxes, optionally staggered.

use nalgebra::Vector3;
use serde::Deserialize;
use specs::Entity;

use super::box_object::{
    box_burns, box_sculpted, crate_surface_at, create_box_material_for_style, LooseBox,
};
use super::shared::orientation::Yaw;
use super::shared::textures::seed_from_position;
use super::{MaterialCtx, Spawnable};
use crate::core::error::EngineResult;
use crate::level::BoxStyle;
use crate::rendering::material::MaterialId;
use crate::sculpture::Sculpture;

#[derive(Deserialize)]
pub struct BoxWallDef {
    pub base: (f32, f32, f32),
    pub box_half_extents: (f32, f32, f32),
    /// Number of boxes along the wall's own `+X`.
    pub columns: u32,
    /// Number of courses stacked upward.
    pub rows: u32,
    /// Rotation about `+Y`, in degrees. The one field that decides which way
    /// the wall faces.
    #[serde(default)]
    pub yaw: f32,
    #[serde(default = "BoxWallDef::default_density")]
    pub density: f32,
    #[serde(default)]
    pub stagger: bool,
}

impl BoxWallDef {
    pub fn default_density() -> f32 {
        50.0
    }
}

impl Spawnable for BoxWallDef {
    fn material_count(&self) -> usize {
        (self.columns * self.rows) as usize
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let count = self.material_count();
        let mut mats = Vec::with_capacity(count);
        for block in 0..count {
            mats.push(create_box_material_for_style(
                BoxStyle::Random,
                crate_surface_at(self.density),
                seed_from_position(self.base, block as u32),
                ctx.textures,
                ctx.materials,
            )?);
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
        let box_w = he.x * 2.0;
        let box_h = he.y * 2.0;
        // The wall is authored running along its own +X. Yaw turns the whole
        // course of it, so a wall in a quarter-turned segment faces the way the
        // segment does rather than keeping its world orientation.
        let yaw = Yaw::degrees(self.yaw);

        let mut entities = Vec::with_capacity(self.material_count());
        let mut mat_idx = 0;

        for row in 0..self.rows {
            let y = self.base.1 + he.y + row as f32 * box_h;
            let x_offset = if self.stagger && row % 2 == 1 {
                he.x
            } else {
                0.0
            };
            let start_x = self.base.0 - (self.columns as f32 - 1.0) * he.x + x_offset;

            for col in 0..self.columns {
                let x = start_x + col as f32 * box_w;
                let pos = yaw.place(
                    self.base,
                    Vector3::new(x - self.base.0, y - self.base.1, 0.0),
                );
                let loose = LooseBox {
                    centre: pos,
                    half_extents: he,
                    yaw,
                    material: materials[mat_idx],
                    surface: crate_surface_at(self.density),
                    burns: box_burns(
                        BoxStyle::Random,
                        seed_from_position(self.base, mat_idx as u32),
                    ),
                };
                entities.push(loose.spawn(world));

                mat_idx += 1;
            }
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
