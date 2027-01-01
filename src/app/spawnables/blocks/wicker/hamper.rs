//! A wicker hamper: a box woven of willow, the garden's own basketwork. The
//! lightest of the blocks: a blast throws it far, fire takes it, and water
//! runs through its walls, so it floats on its own but goes under with the
//! hero on it. Timber is the raft; wicker is not.
//!
//! ```text
//!   WickerDef ──▶ RoundedBox, slightly swollen ──▶ sculpture (one per size)
//!       ├──▶ material: the Weave over willow's mottle
//!       ├──▶ body + box collider (WICKER), whose bulk displaces only its
//!       │    six walls and catches a blast as a porous thing does
//!       └──▶ Firewood: how fire takes it
//! ```

use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, Vector3};
use serde::Deserialize;
use specs::{Entity, World};

use super::weave::Weave;
use crate::app::spawnables::shared::firewood::{BurnsApart, Firewood};
use crate::app::spawnables::shared::orientation::Yaw;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::collision::ConvexShape;
use crate::core::error::EngineResult;
use crate::physics::{BulkShape, ColliderDesc, Volume};
use crate::rendering::colour::Colour;
use crate::rendering::grain::GrainSpec;
use crate::rendering::material::{MaterialId, SurfaceFinish};
use crate::rendering::pattern;
use crate::rendering::substance::palette::Palette;
use crate::rendering::substance::{self, ColliderSubstance, Substance};
use crate::sculpture::{millimetres, Part, SculptCache, Sculpted, Sculpture, Slot};
use crate::shape::RoundedBox;

/// Peeled willow: pale straw, matte, clearly paler than timber at any
/// distance, as the lightest block should read. Its density is the whole hamper's,
/// walls and the air inside them, at a gameplay value: a 0.9 m hamper
/// weighs about 30 kg.
pub const WICKER: Substance = Substance {
    finish: SurfaceFinish {
        roughness: 0.82,
        metallic: 0.0,
    },
    palette: Palette::from_base_const(Colour::new(0.88, 0.76, 0.52, 1.0), 0.14)
        .with_accent(Colour::new(0.74, 0.6, 0.36, 1.0)),
    grain: GrainSpec::NONE,
    grain_by_uv: false,
    ..substance::PINE.with_coefficients(0.3, 0.7, 40.0)
};

/// How thick the willow of each wall is, as water sees it, as a share of
/// the hamper's edge: thin enough that the hero standing on a floating
/// hamper pushes it under.
const WALL: f32 = 0.022;

/// How much of a blast's push a woven wall catches: much of it blows
/// through.
const SOLIDITY: f32 = 0.5;

const TEXTURE_SIZE: u32 = 512;
const SEED: u32 = 606;

/// How round its edges are, and how far its faces bow out, as shares of the
/// half-edge: a basket's edges are bent rods, its sides give.
const ROUNDING: f32 = 0.24;
const SWELL: f32 = 0.07;

const WILLOW: Slot = Slot(0);

#[derive(Deserialize)]
pub struct WickerDef {
    /// Centre of the hamper.
    pub pos: (f32, f32, f32),
    /// Edge length, in metres.
    #[serde(default = "WickerDef::default_size")]
    pub size: f32,
    /// Rotation about `+Y`, in degrees.
    #[serde(default)]
    pub yaw: f32,
}

impl WickerDef {
    pub fn default_size() -> f32 {
        0.9
    }

    fn half(&self) -> f32 {
        self.size * 0.5
    }
}

/// What water and blasts see of a hamper of half-edge `half`: its six walls,
/// the willow they are woven of, and none of the air they hold.
fn walls(half: f32) -> BulkShape {
    let thick = WALL * 2.0 * half;
    let slab = |axis: usize, sign: f32| {
        let mut extents = Vector3::repeat(half);
        extents[axis] = thick * 0.5;
        let mut at = Vector3::zeros();
        at[axis] = sign * (half - thick * 0.5);
        Volume::at(
            ConvexShape::Box {
                half_extents: extents,
            },
            at,
        )
    };
    let slabs = (0..3)
        .flat_map(|axis| [1.0, -1.0].map(|sign| slab(axis, sign)))
        .collect();
    BulkShape::displacing(slabs).porous(SOLIDITY)
}

impl Spawnable for WickerDef {
    fn validate(&self) -> Result<(), String> {
        if self.size > 0.0 {
            Ok(())
        } else {
            Err(format!(
                "a wicker hamper needs a size above zero, not {}",
                self.size
            ))
        }
    }

    fn material_count(&self) -> usize {
        1
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        Ok(vec![ctx.carved(
            &WICKER,
            &pattern::MOTTLE,
            SEED,
            TEXTURE_SIZE,
            &Weave,
        )?])
    }

    fn sculpt_looks(&self) {
        wicker_sculpted(self.half());
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let half = self.half();
        let look = Arc::new(wicker_sculpted(half).looks(materials).swap_remove(0));
        let hamper = Firewood {
            centre: Point3::new(self.pos.0, self.pos.1, self.pos.2),
            rotation: Yaw::degrees(self.yaw).rotation(),
            shape: ConvexShape::Box {
                half_extents: Vector3::repeat(half),
            },
            look,
            bulk: Some(walls(half)),
            burns: BurnsApart {
                inside: materials[0],
                made_of: |shape: ColliderDesc| shape.of(&WICKER),
            },
        };
        vec![hamper.spawn(world)]
    }
}

/// The hamper [`sculpture`] makes, sculpted once a run for each size.
fn wicker_sculpted(half: f32) -> Arc<Sculpted> {
    static SCULPTED: LazyLock<SculptCache<i32>> = LazyLock::new(SculptCache::new);
    SCULPTED.get(millimetres(half), || sculpture(half))
}

/// The hamper about its centre, the weave once across each face.
fn sculpture(half: f32) -> Sculpture {
    let body = RoundedBox::new(Vector3::repeat(half), ROUNDING * half)
        .swollen(SWELL * half)
        .uv_scale(0.5 / half);
    Sculpture::new().part(Part::new().shape(body, WILLOW))
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![("wicker", sculpture(WickerDef::default_size() * 0.5))]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Afloat on its own, its walls bear it; with the hero (70 kg) aboard,
    /// they cannot.
    #[test]
    fn it_floats_but_not_with_the_hero_on_it() {
        let half = WickerDef::default_size() * 0.5;
        let mass = WICKER.physics.density * (2.0 * half).powi(3);
        let displaced: f32 = 1000.0
            * match walls(half).mass() {
                Some(_) => unreachable!("the walls declare no mass of their own"),
                None => {
                    let thick = WALL * 2.0 * half;
                    6.0 * (2.0 * half).powi(2) * thick
                }
            };
        assert!(
            displaced > mass,
            "afloat: {displaced} kg displaced, {mass} kg"
        );
        assert!(displaced < mass + 70.0, "it bears the hero: {displaced} kg");
    }
}
