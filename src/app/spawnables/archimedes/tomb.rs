//! Archimedes' tomb, as Cicero found it in the brambles outside Syracuse: a
//! small column with a sphere and a cylinder on top.
//!
//! ```text
//!     ┌○┐     the sphere in its cylinder, open to show it
//!     ─┬─
//!      │      the column
//!    ▁▄█▄▁    three steps
//! ```

use std::f32::consts::TAU;
use std::sync::{Arc, LazyLock};

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use serde::Deserialize;
use specs::{Entity, World};

use super::quarry::{self, GILDED_STONE, MATERIAL_COUNT, STONE, STONE_SLOT};
use crate::app::spawnables::masonry::{sculpture, Piece, Solid, Stone};
use crate::app::spawnables::shared::gilt::GOLD;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::core::error::EngineResult;
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;
use crate::sculpture::{SculptCache, Sculpted, Sculpture};
use crate::shape::{Ellipsoid, Ovoid};

/// The steps, from the ground: half their width and how high each is, m.
const STEPS: [f32; 3] = [1.1, 0.85, 0.6];
const STEP: f32 = 0.2;
/// The column's height with its capital, over the steps, m.
const COLUMN: f32 = 1.5;
/// The sphere's radius, m, and the plates its cylinder is closed with: how
/// thick they are.
const SPHERE: f32 = 0.36;
const PLATE: f32 = 0.05;
/// The rods that draw the cylinder's side: how many, and half their width, m.
const RODS: usize = 8;
const ROD: f32 = 0.016;
/// Sides and rings of the solid the sphere collides as.
const BALL_SIDES: u32 = 14;
const BALL_RINGS: usize = 7;

/// The tomb, standing on level ground.
#[derive(Deserialize)]
pub struct ArchimedesTombDef {
    /// The middle of its foot, on the ground.
    pub pos: (f32, f32, f32),
    /// Rotation about +Y, degrees.
    #[serde(default)]
    pub yaw: f32,
}

static PIECES: LazyLock<SculptCache<usize>> = LazyLock::new(SculptCache::new);

/// The flat-faced ball the sphere collides as, its middle at the origin.
fn ball() -> Solid {
    let levels: Vec<(f32, f32)> = (0..BALL_RINGS)
        .map(|ring| {
            let up = (ring as f32 + 0.5) / BALL_RINGS as f32 * 0.5 * TAU;
            (-SPHERE * up.cos(), SPHERE * up.sin())
        })
        .collect();
    Solid::round(&levels, BALL_SIDES)
}

/// Its pieces, from the ground up: the steps, the column, the emblem.
fn pieces() -> Vec<Vec<Stone>> {
    let steps = STEPS.iter().enumerate().map(|(i, &half)| {
        let foot = i as f32 * STEP;
        let block = Solid::block(
            Vector3::new(-half, foot, -half),
            Vector3::new(half, foot + STEP, half),
        );
        vec![Stone::plain(STONE, &block).cracking()]
    });
    let foot = STEPS.len() as f32 * STEP;
    let top = foot + COLUMN;
    let turned = |levels: &[(f32, f32)]| Solid::round(levels, 16);
    let column = vec![
        Stone::plain(STONE, &turned(&[(foot, 0.36), (foot + 0.14, 0.32)])),
        Stone::plain(STONE, &turned(&[(foot + 0.14, 0.27), (top - 0.22, 0.22)]))
            .joined()
            .cracking(),
        Stone::plain(STONE, &turned(&[(top - 0.22, 0.22), (top - 0.08, 0.36)])).joined(),
        Stone::plain(
            STONE,
            &Solid::block(
                Vector3::new(-0.44, top - 0.08, -0.44),
                Vector3::new(0.44, top, 0.44),
            ),
        )
        .joined(),
    ];
    steps.chain([column, emblem(top)]).collect()
}

/// The sphere in its cylinder, standing at `foot`: one part.
fn emblem(foot: f32) -> Vec<Stone> {
    let gold = Colour::new(GOLD.x, GOLD.y, GOLD.z, 1.0);
    let gilded = |solid: Solid| Stone::new(GILDED_STONE, &solid).drawn(&solid, gold);
    let (low, high) = (foot + PLATE, foot + PLATE + 2.0 * SPHERE);
    let out = SPHERE + 2.0 * ROD;
    let plate = |y: f32| Solid::round(&[(y, out + ROD), (y + PLATE, out + ROD)], 24);
    let middle = Vector3::y() * (low + SPHERE);
    let sphere = Ovoid::new(Ellipsoid::ball(SPHERE, middle), Colour::WHITE).segments(48);
    let rods = (0..RODS).map(|i| {
        let (sin, cos) = (i as f32 * TAU / RODS as f32).sin_cos();
        let at = Vector3::new(cos, 0.0, sin) * out;
        let half = Vector3::new(ROD, 0.0, ROD);
        Solid::block(
            at - half + Vector3::y() * low,
            at + half + Vector3::y() * high,
        )
    });
    [gilded(plate(foot))]
        .into_iter()
        .chain([Stone::new(STONE, &ball().moved(middle))
            .dressed(sphere, Isometry3::identity(), STONE_SLOT)
            .joined()])
        .chain(rods.map(|rod| gilded(rod).joined()))
        .chain([gilded(plate(high)).joined()])
        .collect()
}

impl ArchimedesTombDef {
    /// Half the ground it covers, each way.
    pub fn half_footprint() -> f32 {
        STEPS[0]
    }

    fn sculpted(index: usize, stones: &[Stone]) -> Arc<Sculpted> {
        PIECES.get(index, || sculpture(stones))
    }
}

impl Spawnable for ArchimedesTombDef {
    fn material_count(&self) -> usize {
        MATERIAL_COUNT
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        quarry::materials(ctx)
    }

    fn sculpt_looks(&self) {
        for (index, stones) in pieces().iter().enumerate() {
            Self::sculpted(index, stones);
        }
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let (x, y, z) = self.pos;
        let turn = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), self.yaw.to_radians());
        let at = Isometry3::from_parts(Translation3::new(x, y, z), turn);
        let breaks = STONE.breaks(materials[STONE_SLOT.0]);
        let pieces = pieces().into_iter().enumerate();
        pieces
            .map(|(index, stones)| {
                let sculpted = Self::sculpted(index, &stones);
                Piece::new(&sculpted, stones, materials).spawn(world, at, breaks)
            })
            .collect()
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    [
        "archimedes_tomb_foot",
        "archimedes_tomb_step",
        "archimedes_tomb_plinth",
        "archimedes_tomb_column",
        "archimedes_tomb_emblem",
    ]
    .into_iter()
    .zip(pieces())
    .map(|(name, stones)| (name, sculpture(&stones)))
    .collect()
}
