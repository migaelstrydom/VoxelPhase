//! A coral head: a block of the glazed blue coral Bosch builds his fountains
//! and pavilions from, its every face packed with polyp cups. The garden's
//! own stone, grown rather than cut: light enough to float, and so brittle
//! that a hard knock shatters it.
//!
//! ```text
//!   CoralDef ──▶ RoundedBox, rounded as grown things are ──▶ sculpture
//!       ├──▶ materials: Corallites over blue glaze's mottle; its porous
//!       │    core (CoralCore) where it breaks
//!       ├──▶ body + box collider (CORAL)
//!       └──▶ BrittleSolid: shatters into several pieces at a light blow
//! ```

use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World};

use super::polyps::{CoralCore, Corallites};
use crate::app::spawnables::shared::loose_block::{Cracking, LooseBlock};
use crate::app::spawnables::shared::orientation::Yaw;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::cleave::CleaveRule;
use crate::collision::convex_hull::cube_hull;
use crate::core::error::EngineResult;
use crate::fracture::BreakFace;
use crate::physics::ColliderDesc;
use crate::rendering::colour::Colour;
use crate::rendering::grain::GrainSpec;
use crate::rendering::material::{MaterialId, SurfaceFinish};
use crate::rendering::pattern;
use crate::rendering::substance::palette::Palette;
use crate::rendering::substance::{self, ColliderSubstance, Substance};
use crate::sculpture::{millimetres, Part, SculptCache, Sculpted, Sculpture, Slot};
use crate::shape::RoundedBox;

/// Bosch's glazed blue: the pale, glossy cerulean of his fountain of life,
/// fired and fragile, a cool note against the garden's warm ground. Its density is a
/// gameplay value: porous enough to float.
pub const CORAL: Substance = Substance {
    finish: SurfaceFinish {
        roughness: 0.18,
        metallic: 0.0,
    },
    palette: Palette::from_base_const(Colour::new(0.48, 0.66, 0.88, 1.0), 0.1)
        .with_accent(Colour::new(0.42, 0.48, 0.8, 1.0)),
    grain: GrainSpec::NONE,
    grain_by_uv: false,
    ..substance::LIMESTONE.with_coefficients(0.15, 0.5, 700.0)
};

/// Where it breaks: its skeleton under the glaze, the glaze's blue gone
/// pale and chalky, porous (`CoralCore`).
const CORE: Substance = Substance {
    finish: SurfaceFinish {
        roughness: 0.85,
        metallic: 0.0,
    },
    palette: Palette::from_base_const(Colour::new(0.7, 0.8, 0.92, 1.0), 0.06)
        .with_accent(Colour::new(0.5, 0.62, 0.84, 1.0)),
    grain: GrainSpec::NONE,
    grain_by_uv: false,
    ..substance::LIMESTONE
};

/// How it shatters: at a blow of `SHATTER_SPEED` times its mass (a fall of
/// half a metre), into as many as `PIECES`, the cuts slanting as far as
/// `TILT`, none smaller than `MIN_PIECE`, m³.
const SHATTER_SPEED: f32 = 3.0;
const PIECES: u32 = 5;
const TILT: f32 = 35.0;
const MIN_PIECE: f32 = 0.002;

const TEXTURE_SIZE: u32 = 512;
const BREAK_TEXTURE_SIZE: u32 = 256;
const SEED: u32 = 707;

/// How round its edges are, as a share of the half-edge: grown, not cut.
const ROUNDING: f32 = 0.28;

const SKIN: Slot = Slot(0);
const BREAK: usize = 1;

#[derive(Deserialize)]
pub struct CoralDef {
    /// Centre of the block.
    pub pos: (f32, f32, f32),
    /// Edge length, in metres.
    #[serde(default = "CoralDef::default_size")]
    pub size: f32,
    /// Rotation about `+Y`, in degrees.
    #[serde(default)]
    pub yaw: f32,
}

impl CoralDef {
    pub fn default_size() -> f32 {
        0.7
    }

    fn half(&self) -> f32 {
        self.size * 0.5
    }
}

impl Spawnable for CoralDef {
    fn validate(&self) -> Result<(), String> {
        if self.size > 0.0 {
            Ok(())
        } else {
            Err(format!(
                "a coral block needs a size above zero, not {}",
                self.size
            ))
        }
    }

    fn material_count(&self) -> usize {
        2
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        Ok(vec![
            ctx.carved(&CORAL, &pattern::MOTTLE, SEED, TEXTURE_SIZE, &Corallites)?,
            ctx.carved(
                &CORE,
                &pattern::MOTTLE,
                SEED,
                BREAK_TEXTURE_SIZE,
                &CoralCore,
            )?,
        ])
    }

    fn sculpt_looks(&self) {
        coral_sculpted(self.half());
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let half = self.half();
        let half_extents = Vector3::repeat(half);
        let hull = Arc::new(cube_hull(half_extents));
        let look = Arc::new(
            coral_sculpted(half)
                .looks(&materials[..BREAK])
                .swap_remove(0),
        );
        let mass = CORAL.physics.density * hull.compute_volume();
        let (entity, collider) = LooseBlock {
            centre: Point3::new(self.pos.0, self.pos.1, self.pos.2),
            rotation: Yaw::degrees(self.yaw).rotation(),
            collider: ColliderDesc::box_shape(half_extents).of(&CORAL),
            look: look.clone(),
        }
        .spawn(world);
        let cracking = Cracking {
            hull,
            look,
            rule: shattering(mass),
            breaks: BreakFace {
                material: materials[BREAK],
                colour: Colour::WHITE.to_vec4(),
                texture_span: 0.5,
            },
            collider: |hull| ColliderDesc::convex_hull(hull).of(&CORAL),
        };
        vec![cracking.onto(entity, collider).build()]
    }
}

/// How a block of `mass` shatters.
fn shattering(mass: f32) -> CleaveRule {
    CleaveRule {
        threshold: mass * SHATTER_SPEED,
        pieces: PIECES,
        tilt: TILT,
        min_volume: MIN_PIECE,
    }
}

/// The block [`sculpture`] makes, sculpted once a run for each size.
fn coral_sculpted(half: f32) -> Arc<Sculpted> {
    static SCULPTED: LazyLock<SculptCache<i32>> = LazyLock::new(SculptCache::new);
    SCULPTED.get(millimetres(half), || sculpture(half))
}

/// The block about its centre, its cups once across each face.
fn sculpture(half: f32) -> Sculpture {
    let body = RoundedBox::new(Vector3::repeat(half), ROUNDING * half).uv_scale(0.5 / half);
    Sculpture::new().part(Part::new().shape(body, SKIN))
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![("coral", sculpture(CoralDef::default_size() * 0.5))]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::spawnables::shared::loose_block::testing::{dropped, Landed};

    fn coral(drop: f32) -> CoralDef {
        CoralDef {
            pos: (0.0, CoralDef::default_size() * 0.5 + drop, 0.0),
            size: CoralDef::default_size(),
            yaw: 0.0,
        }
    }

    /// Set down, it stays whole.
    #[test]
    fn set_down_it_stays_whole() {
        assert_eq!(dropped(&coral(0.02), 60).pieces, 1);
    }

    /// A fall a stone block would shrug off shatters it into more than two,
    /// every piece drawn.
    #[test]
    fn a_short_fall_shatters_it() {
        let Landed {
            pieces, all_drawn, ..
        } = dropped(&coral(1.5), 120);
        assert!(pieces > 2, "{pieces} pieces");
        assert!(all_drawn);
    }

    /// It floats.
    #[test]
    fn it_is_lighter_than_water() {
        assert!(CORAL.physics.density < 1000.0);
    }
}
