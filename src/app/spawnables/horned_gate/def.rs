//! The gate as a level places it: its materials, and where its pieces stand.

use std::sync::LazyLock;

use nalgebra::{Isometry3, UnitQuaternion, Vector3};
use serde::Deserialize;
use specs::{Entity, World};

use super::layout::{PLINTH_OUT, PLINTH_RADIUS};
use super::stones::Mason;
use crate::app::spawnables::masonry::{sculpture, Piece, Rock, Stone};
use crate::app::spawnables::shared::gilt::gilt;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::core::error::EngineResult;
use crate::rendering::colour::Colour;
use crate::rendering::material::{MaterialId, SurfaceFinish};
use crate::rendering::pattern;
use crate::rendering::substance::palette::Palette;
use crate::rendering::substance::{self, Substance};
use crate::sculpture::{millimetres, SculptCache, Sculpture, Slot};

const TEXTURE_SIZE: u32 = 256;
/// Fixed, so that every gate is of one quarry's stone and shares its texture.
const LAPIS_SEED: u32 = 404;

const LAPIS_SLOT: Slot = Slot(0);
const GILT_SLOT: Slot = Slot(1);
const MATERIAL_COUNT: usize = 2;

/// Matte lapis, as if painted in tempera: a deep blue clouded with a
/// brighter one, veined in bluish white and flecked with pyrite.
const LAPIS: Substance = Substance {
    name: "lapis",
    finish: SurfaceFinish {
        roughness: 0.65,
        metallic: 0.0,
    },
    palette: Palette::from_base_const(Colour::new(0.06, 0.12, 0.45, 1.0), 0.3)
        .with_light(Colour::new(0.48, 0.54, 0.69, 1.0))
        .with_dark(Colour::new(0.12, 0.22, 0.66, 1.0))
        .with_accent(Colour::new(0.7, 0.5, 0.16, 1.0)),
    ..substance::LIMESTONE.with_coefficients(0.1, 0.75, 2700.0)
};

/// Lapis, as masonry: paler and chalky where it has just broken.
pub(super) const LAPIS_ROCK: Rock = Rock {
    substance: LAPIS,
    slot: LAPIS_SLOT,
    fresh: Colour::new(2.4, 2.2, 1.6, 1.0),
};
/// The same stone under gilding.
pub(super) const GILDED: Rock = Rock {
    slot: GILT_SLOT,
    ..LAPIS_ROCK
};

/// A horned gate. Its arch spans along x before it is turned by `yaw`, so
/// the way through it runs along z.
#[derive(Deserialize)]
pub struct HornedGateDef {
    /// The middle of the way through, on the ground, which must be level
    /// under both plinths.
    pub pos: (f32, f32, f32),
    /// Rotation about +Y, degrees.
    #[serde(default)]
    pub yaw: f32,
    /// Its size against the usual one, 14.7 m high.
    #[serde(default = "HornedGateDef::default_size")]
    pub size: f32,
}

/// Which of a gate's pieces, and its size in millimetres to the metre.
type Key = (usize, i32);

/// The gate's pieces sculpted: gates of one size share them, and so do the
/// two legs of each.
static PIECES: LazyLock<SculptCache<Key>> = LazyLock::new(SculptCache::new);

impl HornedGateDef {
    pub fn default_size() -> f32 {
        1.0
    }

    /// Half the ground a gate of `size` covers, along x and z.
    pub fn half_footprint(size: f32) -> (f32, f32) {
        ((PLINTH_OUT + PLINTH_RADIUS) * size, PLINTH_RADIUS * size)
    }

    /// Its pieces, drawn in `materials`, and where the frame each is
    /// described in stands: the two legs, then the crown.
    fn pieces(&self, materials: &[MaterialId]) -> Vec<(Piece, Isometry3<f32>)> {
        let mason = Mason { size: self.size };
        let piece = |index: usize, stones: Vec<Stone>| {
            let key = (index, millimetres(self.size));
            let sculpted = PIECES.get(key, || sculpture(&stones));
            Piece::new(&sculpted, stones, materials)
        };
        let (x, y, z) = self.pos;
        let turned = |degrees: f32| {
            let turn = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), degrees.to_radians());
            Isometry3::from_parts(Vector3::new(x, y, z).into(), turn)
        };
        // The gate is the same turned about, so one leg serves for both.
        let legs = [0.0, 180.0].into_iter().flat_map(|about| {
            let leg = mason.leg().into_iter().enumerate();
            leg.map(move |(index, stones)| (index, stones, self.yaw + about))
        });
        let crown = (mason.leg().len(), mason.crown(), self.yaw);
        legs.chain([crown])
            .map(|(index, stones, yaw)| (piece(index, stones), turned(yaw)))
            .collect()
    }
}

impl Spawnable for HornedGateDef {
    fn validate(&self) -> Result<(), String> {
        if self.size > 0.0 {
            Ok(())
        } else {
            Err(format!(
                "a horned gate's size must be positive, not {}",
                self.size
            ))
        }
    }

    fn material_count(&self) -> usize {
        MATERIAL_COUNT
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        Ok(vec![
            ctx.patterned(&LAPIS, &pattern::LAPIS, LAPIS_SEED, TEXTURE_SIZE)?,
            ctx.materials.register(gilt()),
        ])
    }

    fn sculpt_looks(&self) {
        // The materials the pieces are drawn in do not enter their sculptures.
        self.pieces(&[MaterialId(0); MATERIAL_COUNT]);
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let breaks = LAPIS_ROCK.breaks(materials[LAPIS_SLOT.0]);
        self.pieces(materials)
            .into_iter()
            .map(|(piece, at)| piece.spawn(world, at, breaks))
            .collect()
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`). A gate's pieces, of one leg
/// and the crown.
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    const NAMES: [&str; 7] = [
        "horned_gate_foot",
        "horned_gate_cap",
        "horned_gate_drum_1",
        "horned_gate_drum_2",
        "horned_gate_drum_3",
        "horned_gate_drum_4",
        "horned_gate_drum_5",
    ];
    let mason = Mason { size: 1.0 };
    let leg = mason.leg();
    assert_eq!(leg.len(), NAMES.len(), "a piece of the leg has no name");
    NAMES
        .into_iter()
        .zip(leg)
        .chain([("horned_gate_crown", mason.crown())])
        .map(|(name, stones)| (name, sculpture(&stones)))
        .collect()
}
