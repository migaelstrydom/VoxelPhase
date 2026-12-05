//! Stack spawnable — vertical stack of mixed items, auto-computing Y positions.

use serde::Deserialize;
use specs::Entity;

use super::beach_ball::BeachBallDef;
use super::box_object::{
    create_box_material_for_style, CrateDef, HeavyCrateDef, PlankDef, CRATE_SURFACE,
    HEAVY_CRATE_SURFACE, PLANK_HALF_THICKNESS, PLANK_SURFACE,
};
use super::capsule::CapsuleDef;
use super::shared::textures::seed_from_position;
use super::{MaterialCtx, Spawnable};
use crate::core::error::EngineResult;
use crate::level::BoxStyle;
use crate::rendering::material::MaterialId;

#[derive(Deserialize)]
pub struct StackDef {
    pub base: (f32, f32, f32),
    pub items: Vec<StackItemDef>,
    /// Rotation about `+Y`, in degrees. The stack is vertical, so this reaches
    /// only the items that have an axis of their own — the planks.
    #[serde(default)]
    pub yaw: f32,
}

/// Items that can appear inside a Stack.
#[derive(Deserialize)]
pub enum StackItemDef {
    Crate { size: f32 },
    HeavyCrate { size: f32 },
    Plank { length: f32, width: f32 },
    BeachBall,
    Capsule { half_height: f32, radius: f32 },
}

impl StackItemDef {
    /// Half-height below the center point for placement.
    fn half_height_below(&self) -> f32 {
        match self {
            StackItemDef::Crate { size } => *size,
            StackItemDef::HeavyCrate { size } => *size,
            StackItemDef::Plank { .. } => PLANK_HALF_THICKNESS,
            StackItemDef::BeachBall => 0.5,
            StackItemDef::Capsule { half_height, .. } => *half_height,
        }
    }

    /// Half-height above the center point for placement.
    fn half_height_above(&self) -> f32 {
        self.half_height_below()
    }

    fn material_count(&self) -> usize {
        match self {
            StackItemDef::Crate { .. }
            | StackItemDef::HeavyCrate { .. }
            | StackItemDef::Plank { .. }
            | StackItemDef::Capsule { .. } => 1,
            StackItemDef::BeachBall => 1,
        }
    }
}

impl Spawnable for StackDef {
    fn material_count(&self) -> usize {
        self.items.iter().map(|i| i.material_count()).sum()
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let mut mats = Vec::new();
        for (index, item) in self.items.iter().enumerate() {
            let seed = seed_from_position(self.base, index as u32);
            match item {
                StackItemDef::Crate { .. } => {
                    mats.push(create_box_material_for_style(
                        BoxStyle::WoodenCrate,
                        CRATE_SURFACE,
                        seed,
                        ctx.textures,
                        ctx.materials,
                    )?);
                }
                StackItemDef::HeavyCrate { .. } => {
                    mats.push(create_box_material_for_style(
                        BoxStyle::Metal,
                        HEAVY_CRATE_SURFACE,
                        seed,
                        ctx.textures,
                        ctx.materials,
                    )?);
                }
                StackItemDef::Plank { .. } => {
                    mats.push(create_box_material_for_style(
                        BoxStyle::WoodenCrate,
                        PLANK_SURFACE,
                        seed,
                        ctx.textures,
                        ctx.materials,
                    )?);
                }
                StackItemDef::BeachBall => {
                    let bb = BeachBallDef {
                        pos: (0.0, 0.0, 0.0),
                    };
                    mats.extend(bb.create_materials(ctx)?);
                }
                StackItemDef::Capsule { .. } => {
                    let cap = CapsuleDef {
                        pos: (0.0, 0.0, 0.0),
                        half_height: 0.5,
                        radius: 0.25,
                        density: 50.0,
                        restitution: 0.2,
                        friction: 0.6,
                    };
                    mats.extend(cap.create_materials(ctx)?);
                }
            }
        }
        Ok(mats)
    }

    fn sculpt_looks(&self) {
        for def in self.item_defs() {
            def.sculpt_looks();
        }
    }

    fn spawn(&self, world: &mut specs::World, materials: &[MaterialId]) -> Vec<Entity> {
        let mut entities = Vec::new();
        let mut mat_offset = 0;
        for (item, def) in self.items.iter().zip(self.item_defs()) {
            let count = item.material_count();
            entities.extend(def.spawn(world, &materials[mat_offset..mat_offset + count]));
            mat_offset += count;
        }
        entities
    }
}

impl StackDef {
    /// Each item as the spawnable it stands as, in order from the bottom,
    /// stacked from the base.
    fn item_defs(&self) -> Vec<Box<dyn Spawnable>> {
        let mut defs: Vec<Box<dyn Spawnable>> = Vec::with_capacity(self.items.len());
        let mut y = self.base.1;
        for item in &self.items {
            y += item.half_height_below();
            let pos = (self.base.0, y, self.base.2);
            defs.push(match item {
                StackItemDef::Crate { size } => Box::new(CrateDef { pos, size: *size }),
                StackItemDef::HeavyCrate { size } => Box::new(HeavyCrateDef { pos, size: *size }),
                StackItemDef::Plank { length, width } => Box::new(PlankDef {
                    pos,
                    length: *length,
                    width: *width,
                    yaw: self.yaw,
                }),
                StackItemDef::BeachBall => Box::new(BeachBallDef { pos }),
                StackItemDef::Capsule {
                    half_height,
                    radius,
                } => Box::new(CapsuleDef {
                    pos,
                    half_height: *half_height,
                    radius: *radius,
                    density: 50.0,
                    restitution: 0.2,
                    friction: 0.6,
                }),
            });
            y += item.half_height_above();
        }
        defs
    }
}
