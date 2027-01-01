//! A column drum: one of the fluted marble discs a Greek column was stacked
//! from, fallen. The same marble as the ashlar, but round: lying on its side
//! it rolls, the one heavy thing the hero can get moving.
//!
//! ```text
//!   DrumDef ──▶ FlutedDrum, its beds split into their own slot ──▶
//!               sculpture (one per size), about its axis, +Y
//!       ├──▶ materials: shaft (plain marble), beds (DrumBed), the break
//!       ├──▶ body + prism collider (MARBLE), its axis turned to lie along
//!       │    X unless it stands
//!       └──▶ BrittleSolid: cracks in two on a long fall
//! ```

use std::f32::consts::FRAC_PI_2;
use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, UnitQuaternion, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World};

use super::dressing::DrumBed;
use crate::app::spawnables::blocks::marble::{self, MARBLE};
use crate::app::spawnables::shared::loose_block::{Cracking, LooseBlock};
use crate::app::spawnables::shared::orientation::Yaw;
use crate::app::spawnables::stone::stone_cleaving;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::collision::convex_hull::prism_hull;
use crate::core::error::EngineResult;
use crate::physics::ColliderDesc;
use crate::rendering::material::MaterialId;
use crate::rendering::substance::ColliderSubstance;
use crate::sculpture::{millimetres, Part, SculptCache, Sculpted, Sculpture, Slot};
use crate::shape::FlutedDrum;

/// Sides of its collider: enough that it rolls smoothly rather than
/// lurching from face to face.
const COLLIDER_SIDES: u16 = 40;

/// Flutes round it (a Doric column's twenty), and how deep each is sunk, as
/// a share of the radius.
const FLUTES: u32 = 20;
const FLUTE_DEPTH: f32 = 0.035;

/// How far the arris round each bed is cut back, as a share of the radius:
/// where two drums meet, a hairline.
const CHAMFER: f32 = 0.02;

/// About how far one repeat of the marble's texture reaches round the
/// shaft, m: as far as across an ashlar's face, so their veins match.
const MARBLE_SPAN: f32 = 0.8;

const SHAFT_TEXTURE_SIZE: u32 = 512;
const BED_TEXTURE_SIZE: u32 = 256;

/// Slots, in the order of its materials, then the break's.
const SHAFT: Slot = Slot(0);
const BEDS: Slot = Slot(1);
const BREAK: usize = 2;
const MATERIAL_COUNT: usize = 3;

#[derive(Deserialize)]
pub struct DrumDef {
    /// Centre of the drum.
    pub pos: (f32, f32, f32),
    /// Radius, m.
    #[serde(default = "DrumDef::default_radius")]
    pub radius: f32,
    /// Length along its axis, m.
    #[serde(default = "DrumDef::default_length")]
    pub length: f32,
    /// Rotation about `+Y`, in degrees. Lying, its axis runs along `+X`
    /// turned by it.
    #[serde(default)]
    pub yaw: f32,
    /// Standing on a bed, as it stood in its column, rather than lying on
    /// its side ready to roll.
    #[serde(default)]
    pub standing: bool,
}

impl DrumDef {
    pub fn default_radius() -> f32 {
        0.5
    }

    pub fn default_length() -> f32 {
        0.5
    }

    fn rotation(&self) -> UnitQuaternion<f32> {
        let yaw = Yaw::degrees(self.yaw).rotation();
        if self.standing {
            yaw
        } else {
            yaw * UnitQuaternion::from_axis_angle(&Vector3::z_axis(), FRAC_PI_2)
        }
    }
}

impl Spawnable for DrumDef {
    fn validate(&self) -> Result<(), String> {
        if self.radius > 0.0 && self.length > 0.0 {
            Ok(())
        } else {
            Err(format!(
                "a drum needs a radius and length above zero, not {} and {}",
                self.radius, self.length
            ))
        }
    }

    fn material_count(&self) -> usize {
        MATERIAL_COUNT
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        Ok(vec![
            ctx.patterned(&MARBLE, marble::PATTERN, marble::SEED, SHAFT_TEXTURE_SIZE)?,
            ctx.carved(
                &MARBLE,
                marble::PATTERN,
                marble::SEED,
                BED_TEXTURE_SIZE,
                &DrumBed,
            )?,
            marble::break_material(ctx)?,
        ])
    }

    fn sculpt_looks(&self) {
        drum_sculpted(self.radius, self.length);
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let half_length = self.length * 0.5;
        let hull = Arc::new(prism_hull(COLLIDER_SIDES, self.radius, half_length));
        let look = Arc::new(
            drum_sculpted(self.radius, self.length)
                .looks(&materials[..BREAK])
                .swap_remove(0),
        );
        let mass = MARBLE.physics.density * hull.compute_volume();
        let (entity, collider) = LooseBlock {
            centre: Point3::new(self.pos.0, self.pos.1, self.pos.2),
            rotation: self.rotation(),
            collider: ColliderDesc::convex_hull(hull.clone()).of(&MARBLE),
            look: look.clone(),
        }
        .spawn(world);
        let cracking = Cracking {
            hull,
            look,
            rule: stone_cleaving(mass),
            breaks: marble::breaks(materials[BREAK]),
            collider: |hull| ColliderDesc::convex_hull(hull).of(&MARBLE),
        };
        vec![cracking.onto(entity, collider).build()]
    }
}

/// The drum [`sculpture`] makes, sculpted once a run for each size.
fn drum_sculpted(radius: f32, length: f32) -> Arc<Sculpted> {
    static SCULPTED: LazyLock<SculptCache<[i32; 2]>> = LazyLock::new(SculptCache::new);
    SCULPTED.get([millimetres(radius), millimetres(length)], || {
        sculpture(radius, length)
    })
}

/// The drum about its centre, its axis +Y, its beds in their own slot.
fn sculpture(radius: f32, length: f32) -> Sculpture {
    let half = length * 0.5;
    let chamfer = CHAMFER * radius;
    let drum = FlutedDrum::new(radius, half, FLUTES, FLUTE_DEPTH * radius)
        .chamfer(chamfer)
        .texture_span(MARBLE_SPAN);
    let bed = half - chamfer * 0.1;
    Sculpture::new().part(Part::new().shape(drum, SHAFT).split(
        SHAFT,
        move |middle| middle.y.abs() > bed,
        BEDS,
    ))
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![(
        "column_drum",
        sculpture(DrumDef::default_radius(), DrumDef::default_length()),
    )]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::spawnables::shared::loose_block::testing::{dropped, Landed};

    fn drum(drop: f32) -> DrumDef {
        DrumDef {
            pos: (0.0, DrumDef::default_radius() + drop, 0.0),
            radius: DrumDef::default_radius(),
            length: DrumDef::default_length(),
            yaw: 0.0,
            standing: false,
        }
    }

    /// Lying, its axis is level: it rolls about it.
    #[test]
    fn a_lying_drum_s_axis_is_level() {
        let axis = drum(0.0).rotation() * Vector3::y();
        assert!(axis.y.abs() < 1e-6, "{axis:?}");
    }

    /// From a height it cracks in two, each half drawn.
    #[test]
    fn a_long_fall_cracks_a_drum() {
        let Landed {
            pieces, all_drawn, ..
        } = dropped(&drum(4.0), 150);
        assert_eq!(pieces, 2);
        assert!(all_drawn);
    }

    /// The ground stopped the drum as it would have stopped either half, so
    /// neither half is thrown back up when it cracks: it rises no faster
    /// than the drum's own bounce would send it.
    #[test]
    fn a_cracked_drum_s_halves_are_not_thrown_up() {
        let landed = dropped(&drum(4.0), 150);
        assert_eq!(landed.pieces, 2);
        assert!(
            landed.fastest_rise < 1.0,
            "a half rose at {} m/s",
            landed.fastest_rise
        );
    }

    /// Its beds are drawn in their own slot.
    #[test]
    fn its_beds_are_drawn() {
        let sculpted = sculpture(0.5, 0.5).sculpt();
        let slots: Vec<Slot> = sculpted.meshes_at(0).map(|(_, slot, _)| slot).collect();
        assert!(slots.contains(&SHAFT) && slots.contains(&BEDS));
    }
}
