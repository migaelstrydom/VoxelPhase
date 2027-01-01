//! A timber: a squared baulk of oak, hewn along its sides with the adze and
//! sawn across its ends. Reason's, not the garden's: worked timber, as the
//! hero hews a raft (Odysseus did), its tool work honest and legible. The block to push and to float: light enough for
//! the hero to shove, buoyant enough to carry him.
//!
//! ```text
//!   TimberDef ──▶ FacedCube: ends (±X) and the sides whose texture runs
//!                 across the grain (±Z) split off ──▶ sculpture (one per size)
//!       ├──▶ materials: three cuts of TimberFace over the oak's mottle
//!       └──▶ Firewood: body + box collider (TIMBER), and how fire takes it
//! ```

use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, Vector3};
use serde::Deserialize;
use specs::{Entity, World};

use super::grain::{Grain, TimberFace};
use crate::app::spawnables::blocks::faced::FacedCube;
use crate::app::spawnables::shared::firewood::{BurnsApart, Firewood};
use crate::app::spawnables::shared::orientation::Yaw;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::collision::ConvexShape;
use crate::core::error::EngineResult;
use crate::physics::ColliderDesc;
use crate::rendering::colour::Colour;
use crate::rendering::grain::GrainSpec;
use crate::rendering::material::MaterialId;
use crate::rendering::pattern;
use crate::rendering::substance::palette::Palette;
use crate::rendering::substance::{self, ColliderSubstance, Substance};
use crate::sculpture::{millimetres, SculptCache, Sculpted, Sculpture, Slot};

/// Oak, at a gameplay density: a metre cube weighs 150 kg, about what the
/// hero can shove, and floats with most of it clear of the water, room
/// to spare for him standing on it. Its grain is cut into each face's
/// texture, which knows which way the baulk runs; the substance's own grain
/// would run one way on every face. Weathered silver-tan, lighter than the
/// library's oak: timber that has been in the water greys, a grey block reads
/// lighter than a saturated one, and a dark one's shaded faces go black in
/// the garden's light.
pub const TIMBER: Substance = Substance {
    palette: Palette::from_base_const(Colour::new(0.62, 0.52, 0.4, 1.0), 0.16)
        .with_accent(Colour::new(0.46, 0.37, 0.27, 1.0)),
    grain: GrainSpec::NONE,
    grain_by_uv: false,
    ..substance::OAK.with_coefficients(0.25, 0.6, 150.0)
};

const TEXTURE_SIZE: u32 = 512;

/// One stand of oak for every timber.
const SEED: u32 = 505;

/// How far each arris is cut back, as a share of the half-edge: worn, and
/// wide enough to catch the light at a distance.
const BEVEL_FRACTION: f32 = 0.08;

/// Slots, in the order of its materials: the sides whose texture runs along
/// the grain (±Y), the sides that run across it (±Z), the ends (±X).
const ALONG_V: Slot = Slot(0);
const ALONG_U: Slot = Slot(1);
const END: Slot = Slot(2);
const MATERIAL_COUNT: usize = 3;

#[derive(Deserialize)]
pub struct TimberDef {
    /// Centre of the block.
    pub pos: (f32, f32, f32),
    /// Edge length, in metres.
    #[serde(default = "TimberDef::default_size")]
    pub size: f32,
    /// Rotation about `+Y`, in degrees. The grain runs along `+X` turned by it.
    #[serde(default)]
    pub yaw: f32,
}

impl TimberDef {
    pub fn default_size() -> f32 {
        1.0
    }

    fn half(&self) -> f32 {
        self.size * 0.5
    }
}

impl Spawnable for TimberDef {
    fn validate(&self) -> Result<(), String> {
        if self.size > 0.0 {
            Ok(())
        } else {
            Err(format!(
                "a timber needs a size above zero, not {}",
                self.size
            ))
        }
    }

    fn material_count(&self) -> usize {
        MATERIAL_COUNT
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        [Grain::AlongV, Grain::AlongU, Grain::End]
            .into_iter()
            .map(|grain| {
                ctx.carved(
                    &TIMBER,
                    &pattern::MOTTLE,
                    SEED,
                    TEXTURE_SIZE,
                    &TimberFace(grain),
                )
            })
            .collect()
    }

    fn sculpt_looks(&self) {
        timber_sculpted(self.half());
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let half = self.half();
        let look = Arc::new(timber_sculpted(half).looks(materials).swap_remove(0));
        let baulk = Firewood {
            centre: Point3::new(self.pos.0, self.pos.1, self.pos.2),
            rotation: Yaw::degrees(self.yaw).rotation(),
            shape: ConvexShape::Box {
                half_extents: Vector3::repeat(half),
            },
            look,
            bulk: None,
            burns: BurnsApart {
                inside: materials[END.0],
                made_of: |shape: ColliderDesc| shape.of(&TIMBER),
            },
        };
        vec![baulk.spawn(world)]
    }
}

/// The block [`sculpture`] makes, sculpted once a run for each size.
fn timber_sculpted(half: f32) -> Arc<Sculpted> {
    static SCULPTED: LazyLock<SculptCache<i32>> = LazyLock::new(SculptCache::new);
    SCULPTED.get(millimetres(half), || sculpture(half))
}

/// The baulk about its centre, running along X.
fn sculpture(half: f32) -> Sculpture {
    FacedCube {
        half,
        bevel: BEVEL_FRACTION,
        rest: ALONG_V,
        faces: vec![
            (Vector3::x(), END),
            (-Vector3::x(), END),
            (Vector3::z(), ALONG_U),
            (-Vector3::z(), ALONG_U),
        ],
    }
    .sculpture()
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![("timber", sculpture(TimberDef::default_size() * 0.5))]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// It floats, with room to carry the hero.
    #[test]
    fn a_timber_floats_with_room_to_spare() {
        let mass = TIMBER.physics.density;
        let carries = 1000.0 - mass;
        assert!(
            carries > 70.0 * 3.0,
            "a metre of timber carries {carries} kg"
        );
    }

    /// The ends and the two kinds of side each get their own material.
    #[test]
    fn its_ends_and_sides_are_split_off() {
        let sculpted = sculpture(0.5).sculpt();
        let slots: Vec<Slot> = sculpted.meshes_at(0).map(|(_, slot, _)| slot).collect();
        for slot in [ALONG_V, ALONG_U, END] {
            assert!(slots.contains(&slot), "{slot:?} has no mesh");
        }
    }
}
