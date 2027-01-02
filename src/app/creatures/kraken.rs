//! Kraken: one arm of whatever lives past the edge of the sea. All of it
//! that is ever seen: a tapering arm, crimson along its back and pale
//! beneath, with two rows of suckers down its inner side.
//!
//! It is in no level file: a level with a sea has one (`Level::kraken`). What
//! it does is `crate::kraken`, which bends the arm; here it is sculpted
//! straight, its root at the origin, running up +Y, its suckers on +Z.

use std::f32::consts::FRAC_PI_2;

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use specs::{Builder, Entity, World, WorldExt};

use super::look::{Likeness, Painted};
use super::palette::{self, Paint, BESTIARY};
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::components::{Position, ProceduralMesh, Renderable};
use crate::core::error::EngineResult;
use crate::kraken::{girth_at, ArmRig, Kraken, ARM_LENGTH};
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;
use crate::sculpture::{Mottle, Part, Sculpture, Slot, Spot, Tint};
use crate::shape::{Lathe, Sweep};
use crate::utils::math::smoothstep;

/// Its slots, and the bestiary paint each is drawn in.
const HIDE: Slot = Slot(0);
const SUCKER: Slot = Slot(1);
const PAINTS: [Paint; 2] = [Paint::Skin, Paint::Shell];

/// Its look, sculpted once a run.
static LOOK: Likeness = Likeness::new(sculpture, &PAINTS);

/// Its back and its underside, and its suckers (linear).
const BACK: Vector3<f32> = Vector3::new(0.3, 0.035, 0.05);
const UNDERSIDE: Vector3<f32> = Vector3::new(0.78, 0.44, 0.34);
const CUP: Colour = Colour::new(0.86, 0.66, 0.54, 1.0);

/// Sides round the arm, and points along it: enough to wind tightly.
const SIDES: u32 = 18;
const STATIONS: usize = 72;

/// The share of the arm its suckers start at, and the least they get to, m.
const SUCKERS_FROM: f32 = 0.3;
const SMALLEST: f32 = 0.014;
/// A sucker's radius and how far round the arm from its middle each row
/// runs: a share of the arm's girth, and radians.
const SUCKER_SIZE: f32 = 0.36;
const ROW_ANGLE: f32 = 0.42;

/// The unevenness of its hide: broad clouds, and blotches over them.
const CLOUDS: Mottle = Mottle {
    frequency: 1.3,
    value: 0.7,
    warmth: 0.3,
    seed: 131,
};
const BLOTCHES: Mottle = Mottle {
    frequency: 5.0,
    value: 0.9,
    warmth: 0.25,
    seed: 132,
};

/// Crimson over its back, pale under it, the line between the two ragged.
fn countershade() -> impl Tint {
    Painted(|spot: &Spot, _paint: Vector3<f32>| {
        let ragged = 0.12 * (spot.pos.y * 9.0).sin() * (spot.pos.y * 3.7).cos();
        let under = smoothstep(0.05, 0.6, spot.normal.z + ragged);
        BACK.lerp(&UNDERSIDE, under)
    })
}

/// A sucker of `radius`, opening up +Y: a thick rim round a cup.
fn sucker(radius: f32) -> Lathe {
    let profile = [
        (1.0, -0.5),
        (1.08, 0.1),
        (0.92, 0.34),
        (0.7, 0.26),
        (0.42, 0.0),
        (0.0, -0.06),
    ];
    Lathe::new(profile.map(|(r, y)| (r * radius, y * radius)).to_vec(), 10).colour(CUP)
}

/// The arm, straight.
fn sculpture() -> Sculpture {
    let path = (0..=STATIONS)
        .map(|station| {
            let along = station as f32 / STATIONS as f32;
            (Vector3::y() * (along * ARM_LENGTH), girth_at(along))
        })
        .collect();
    let mut part = Part::new().shape(Sweep::through(path).sides(SIDES).rings(2), HIDE);

    let mut height = SUCKERS_FROM * ARM_LENGTH;
    let mut side = 1.0;
    loop {
        let girth = girth_at(height / ARM_LENGTH);
        let radius = SUCKER_SIZE * girth;
        if radius < SMALLEST {
            break;
        }
        // Alternately in one row and the other, each close above the last.
        let round = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), side * ROW_ANGLE);
        let out = round * Vector3::z();
        let at = Isometry3::from_parts(
            Translation3::from(Vector3::y() * height + out * girth),
            round * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), FRAC_PI_2),
        );
        part = part.shape_at(sucker(radius), at, SUCKER);
        height += 1.25 * radius;
        side = -side;
    }
    Sculpture::new().part(
        part.tint(HIDE, countershade())
            .tint(HIDE, CLOUDS)
            .tint(HIDE, BLOTCHES),
    )
}

/// Every look this file makes, for the catalogue (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![("kraken", sculpture())]
}

/// The kraken of a level's sea.
pub struct KrakenDef;

impl Spawnable for KrakenDef {
    fn material_count(&self) -> usize {
        Paint::ALL.len()
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        Ok(ctx.palette(BESTIARY, palette::materials))
    }

    fn sculpt_looks(&self) {
        LOOK.sculpted();
    }

    /// Down in the deep, where nothing of it is drawn: it comes up where
    /// somebody swims.
    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let arm = LOOK.model(materials).parts()[0].primitives.clone();
        vec![world
            .create_entity()
            .with(Position(Vector3::zeros()))
            .with(Kraken::default())
            .with(ArmRig::new(arm))
            .with(ProceduralMesh::default())
            .with(Renderable)
            .build()]
    }
}
