//! A block of flesh-stone: the pink, undefined material of Bosch's garden
//! pavilions, swollen as if grown. As heavy as water, it neither floats nor
//! sinks but hangs where it is put; struck hard it splits and leaks as it
//! rolls, struck harder or blasted it bursts as the giant fruit do, at bars
//! of its own for its weight.
//!
//! ```text
//!   FleshStoneDef ──▶ RoundedBox, well rounded and swollen, its faces split
//!                     by which way they face ──▶ sculpture
//!       ├──▶ materials: sides and crown (FleshFace over mottle), flesh
//!       ├──▶ body + box collider (FLESH_STONE)
//!       └──▶ Burstable: its juice (JuicyLooks) the pieces, stains and
//!            spray a burst leaves
//! ```

use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World};

use super::rind::FleshFace;
use crate::app::spawnables::shared::juicy::JuicyLooks;
use crate::app::spawnables::shared::loose_block::LooseBlock;
use crate::app::spawnables::shared::orientation::Yaw;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::burst::{BurstThresholds, Burstable};
use crate::core::error::EngineResult;
use crate::physics::ColliderDesc;
use crate::rendering::colour::Colour;
use crate::rendering::grain::GrainSpec;
use crate::rendering::material::{MaterialId, SurfaceFinish};
use crate::rendering::pattern;
use crate::rendering::substance::palette::Palette;
use crate::rendering::substance::{self, ColliderSubstance, Substance};
use crate::sculpture::{millimetres, Mottle, Part, SculptCache, Sculpted, Sculpture, Slot};
use crate::shape::RoundedBox;
use crate::stains::StainKind;

/// Its skin: a pale, warm shell pink with a porcelain-wax gloss, half of
/// what makes Bosch's pink read as unreal. Its density is
/// water's: put in a pool it hangs where it is.
pub const FLESH_STONE: Substance = Substance {
    finish: SurfaceFinish {
        roughness: 0.3,
        metallic: 0.0,
    },
    palette: Palette::from_base_const(Colour::new(0.95, 0.7, 0.64, 1.0), 0.06)
        .with_accent(Colour::new(0.9, 0.62, 0.58, 1.0)),
    grain: GrainSpec::NONE,
    grain_by_uv: false,
    ..substance::LIMESTONE.with_coefficients(0.2, 0.7, 1000.0)
};

/// Inside: a deeper, wetter rose.
const FLESH: Substance = Substance {
    finish: SurfaceFinish {
        roughness: 0.25,
        metallic: 0.0,
    },
    palette: Palette::from_base_const(Colour::new(0.78, 0.34, 0.36, 1.0), 0.1),
    ..FLESH_STONE
};

/// The colours the burst's pieces are painted, skin and flesh, and its juice
/// in the air, linear.
const SKIN_PAINT: Colour = Colour::new(0.95, 0.7, 0.64, 1.0);
const FLESH_PAINT: Colour = Colour::new(0.78, 0.34, 0.36, 1.0);
const SPRAY: Vector3<f32> = Vector3::new(0.5, 0.12, 0.1);

/// How hard a blow must be to split or burst it, as the change of velocity
/// it gave the block. A blast's impulse goes by the area it strikes, and a
/// block takes from a grenade a fraction of the speed a giant fruit does
/// (about 2 m/s at 1 m, 1.5 at 2 m, 0.9 at 3 m, 0.3 at 4 m): its blast bars
/// are set by those, so that a grenade bursts it within about 2 m and splits
/// it to about 3 m, as it does a fruit. A knock bursts it from a fall of
/// about 2 m.
const THRESHOLDS: BurstThresholds = BurstThresholds {
    split: 3.5,
    burst: 6.0,
    blast_split: 0.7,
    blast_burst: 1.3,
};

const TEXTURE_SIZE: u32 = 512;
const FLESH_TEXTURE_SIZE: u32 = 128;
const SEED: u32 = 808;

/// How round its edges are, and how far its faces swell, as shares of the
/// half-edge: grown, and taut as a full pod, the honest sign that it could
/// burst.
const ROUNDING: f32 = 0.3;
const SWELL: f32 = 0.12;

/// Slots, in the order of its materials, then the flesh's.
const UP_V: Slot = Slot(0);
const UP_U: Slot = Slot(1);
const CROWN: Slot = Slot(2);
const FLESH_MATERIAL: usize = 3;

#[derive(Deserialize)]
pub struct FleshStoneDef {
    /// Centre of the block.
    pub pos: (f32, f32, f32),
    /// Edge length, in metres.
    #[serde(default = "FleshStoneDef::default_size")]
    pub size: f32,
    /// Rotation about `+Y`, in degrees.
    #[serde(default)]
    pub yaw: f32,
}

impl FleshStoneDef {
    pub fn default_size() -> f32 {
        0.8
    }

    fn half(&self) -> f32 {
        self.size * 0.5
    }

    /// How it looks inside and out when it bursts, in `materials`.
    fn juicy_looks(&self, materials: &[MaterialId]) -> JuicyLooks {
        JuicyLooks {
            skin: (SKIN_PAINT, materials[UP_V.0]),
            flesh: (FLESH_PAINT, materials[FLESH_MATERIAL]),
            beaded: false,
            mottle: Mottle {
                frequency: 1.5 / self.half(),
                value: 0.12,
                warmth: 0.2,
                seed: 7,
            },
            stain: StainKind::Cherry,
            spray: SPRAY,
        }
    }
}

impl Spawnable for FleshStoneDef {
    fn validate(&self) -> Result<(), String> {
        if self.size > 0.0 {
            Ok(())
        } else {
            Err(format!(
                "a flesh-stone block needs a size above zero, not {}",
                self.size
            ))
        }
    }

    fn material_count(&self) -> usize {
        FLESH_MATERIAL + 1
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        Ok(vec![
            ctx.carved(
                &FLESH_STONE,
                &pattern::MOTTLE,
                SEED,
                TEXTURE_SIZE,
                &FleshFace::UpV,
            )?,
            ctx.carved(
                &FLESH_STONE,
                &pattern::MOTTLE,
                SEED,
                TEXTURE_SIZE,
                &FleshFace::UpU,
            )?,
            ctx.carved(
                &FLESH_STONE,
                &pattern::MOTTLE,
                SEED,
                TEXTURE_SIZE,
                &FleshFace::Crown,
            )?,
            ctx.patterned(&FLESH, &pattern::MOTTLE, SEED, FLESH_TEXTURE_SIZE)?,
        ])
    }

    fn sculpt_looks(&self) {
        flesh_sculpted(self.half());
        self.juicy_looks(&[MaterialId(0); FLESH_MATERIAL + 1])
            .pieces_sculpted(self.half())
            .for_each(drop);
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let half = self.half();
        let look = Arc::new(
            flesh_sculpted(half)
                .looks(&materials[..FLESH_MATERIAL])
                .swap_remove(0),
        );
        let (entity, _) = LooseBlock {
            centre: Point3::new(self.pos.0, self.pos.1, self.pos.2),
            rotation: Yaw::degrees(self.yaw).rotation(),
            collider: ColliderDesc::box_shape(Vector3::repeat(half)).of(&FLESH_STONE),
            look,
        }
        .spawn(world);
        let juice = self.juicy_looks(materials).juice(half);
        let burstable = Burstable {
            thresholds: THRESHOLDS,
            ..Burstable::new(juice, half)
        };
        vec![entity.with(burstable).build()]
    }
}

/// The block [`sculpture`] makes, sculpted once a run for each size.
fn flesh_sculpted(half: f32) -> Arc<Sculpted> {
    static SCULPTED: LazyLock<SculptCache<i32>> = LazyLock::new(SculptCache::new);
    SCULPTED.get(millimetres(half), || sculpture(half))
}

/// The block about its centre, its skin once across each face. A face's
/// texture runs by its own axes (`RoundedBox`): the ±X sides' `v` runs
/// along Z and their `u` up, the ±Z sides' `v` up, the crown's neither.
fn sculpture(half: f32) -> Sculpture {
    let body = RoundedBox::new(Vector3::repeat(half), ROUNDING * half)
        .swollen(SWELL * half)
        .uv_scale(0.5 / half);
    let crowned = |middle: Vector3<f32>| middle.y.abs() >= middle.x.abs().max(middle.z.abs());
    let up_u = |middle: Vector3<f32>| middle.x.abs() > middle.z.abs();
    Sculpture::new().part(
        Part::new()
            .shape(body, UP_V)
            .split(UP_V, crowned, CROWN)
            .split(UP_V, up_u, UP_U),
    )
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![(
        "flesh_stone",
        sculpture(FleshStoneDef::default_size() * 0.5),
    )]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::spawnables::shared::loose_block::testing::dropped;

    /// As heavy as water: it neither floats nor sinks.
    #[test]
    fn it_is_as_heavy_as_water() {
        assert_eq!(FLESH_STONE.physics.density, 1000.0);
    }

    /// Set down, it stands whole and drawn.
    #[test]
    fn it_stands_as_one_block() {
        let block = FleshStoneDef {
            pos: (0.0, 0.42, 0.0),
            size: FleshStoneDef::default_size(),
            yaw: 0.0,
        };
        let landed = dropped(&block, 30);
        assert_eq!((landed.pieces, landed.all_drawn), (1, true));
    }

    /// The change of velocity a grenade `distance` from the side of a block
    /// at rest gives it.
    fn blast_from(distance: f32) -> f32 {
        use crate::explosion::Explosion;
        use crate::physics::{PhysicsConfig, PhysicsWorld, RigidBodyDesc};

        let half = FleshStoneDef::default_size() * 0.5;
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let body =
            world.create_body(RigidBodyDesc::dynamic().position(Point3::new(0.0, half, 0.0)));
        world
            .attach_collider(
                body,
                ColliderDesc::box_shape(Vector3::repeat(half)).of(&FLESH_STONE),
            )
            .expect("attaches");
        let blast = Explosion::new(Point3::new(-(half + distance), 0.3, 0.0)).physics_impulse();
        world.apply_blast(body, &blast);
        world.body(body).expect("a body").linear_velocity().norm()
    }

    /// A grenade bursts a block within about 2 m of it, splits one a little
    /// further off, and leaves one well clear whole.
    #[test]
    fn a_grenade_bursts_it_close_and_splits_it_further_off() {
        let at = |d: f32| blast_from(d);
        assert!(at(2.0) > THRESHOLDS.blast_burst);
        assert!(at(3.0) > THRESHOLDS.blast_split && at(3.0) < THRESHOLDS.blast_burst);
        assert!(at(4.0) < THRESHOLDS.blast_split);
    }
}
