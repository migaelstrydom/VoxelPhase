//! The level file's description of a massif: ground modelled from masses and
//! hollows (`VolumeFeature::Massif`, built by `terrain::massif`).

use serde::Deserialize;

use super::data::{MaterialLayer, VoxelMaterialId};

/// One part of a massif.
#[derive(Deserialize)]
pub enum MassifPart {
    /// A body of ground: a level top inside an outline, a rounded shoulder,
    /// a side that may swell out, and a belly hung underneath.
    ///
    /// ```text
    ///   top ─────────────╮
    ///                     ╰╮        shoulder
    ///                        ╲      swell
    ///   rim ─────────────────╯
    ///                     _╱        belly, level `taper` inland
    ///   bottom ──────────╱
    /// ```
    Mass {
        /// Where the mass stands, seen from above: the top's edge, before the
        /// shoulder rounds it.
        outline: OutlineDef,
        /// Height of the level top, m: exact everywhere farther than
        /// `shoulder` inland.
        top: f32,
        /// Radius of the rounded edge between the top and the side, m. Zero is
        /// a crisp lip a player can catch; a metre or more is a soft one they
        /// cannot.
        #[serde(default)]
        shoulder: f32,
        /// How far the side leans out past the outline by the rim, where the
        /// mass is widest, m.
        #[serde(default)]
        swell: f32,
        /// Height at which the side turns under into the belly, m.
        rim: f32,
        /// Height of the belly at its lowest, m.
        bottom: f32,
        /// Distance inland over which the belly falls from `rim` to `bottom`,
        /// m. Zero is a flat underside at `bottom`.
        #[serde(default)]
        taper: f32,
        /// A ramp every height of the mass rises along; `None` keeps the top
        /// level.
        #[serde(default)]
        slope: Option<SlopeDef>,
    },
    /// A pit carved out of the massif's masses, open to the sky: walls
    /// straight down its outline to a level floor.
    Hollow {
        /// The pit's mouth, seen from above.
        outline: OutlineDef,
        /// Height of the level floor, m.
        floor: f32,
        /// Radius of the rounding where the floor meets the walls, m.
        #[serde(default)]
        corner: f32,
        /// A ramp the floor rises along; `None` keeps it level.
        #[serde(default)]
        slope: Option<SlopeDef>,
    },
}

/// A ramp in plan, which a part's heights rise along: as authored up to
/// `from`, rising by `rise` between `from` and `to`, and risen beyond. It runs
/// across the whole plan, square to the line from `from` to `to`, so one mass
/// can be a low terrace, a ramp and a high terrace. Everything rises with the
/// top: the rim and the belly too.
#[derive(Deserialize)]
pub struct SlopeDef {
    /// Where the rise starts, (x, z).
    pub from: (f32, f32),
    /// Where it ends, (x, z).
    pub to: (f32, f32),
    /// How far heights rise from `from` to `to`, m; below zero they fall.
    pub rise: f32,
}

/// A closed curve in plan, authored as a few control points.
#[derive(Deserialize)]
pub struct OutlineDef {
    /// Control points (x, z), in order around the curve. At least three.
    pub points: Vec<(f32, f32)>,
    /// Keep the polygon's corners. Without it the corners are cut until
    /// round: the curve touches the middle of every side and runs inside
    /// every corner.
    #[serde(default)]
    pub sharp: bool,
    /// How far noise moves the curve in and out, m.
    #[serde(default)]
    pub warp: f32,
    /// Seed of the warp's noise.
    #[serde(default)]
    pub seed: u32,
}

/// Soft swellings over a massif's flanks and belly. Tops a player can stand
/// on are left as authored.
#[derive(Deserialize)]
pub struct ReliefDef {
    /// Most the surface moves in or out, m.
    pub amplitude: f32,
    /// Breadth of the broadest swellings, m.
    pub wavelength: f32,
    /// Seed of the noise.
    #[serde(default)]
    pub seed: u32,
}

/// What a massif is made of: layers by depth under each way its surface
/// faces, and a core under them all.
#[derive(Deserialize)]
#[serde(default)]
pub struct Skin {
    /// Under ground that faces up enough to stand on.
    pub top: Vec<MaterialLayer>,
    /// Under the sides, from steep slopes to overhangs.
    pub side: Vec<MaterialLayer>,
    /// Under the belly and anything else that faces down.
    pub under: Vec<MaterialLayer>,
    /// Deeper than every layer.
    pub core: VoxelMaterialId,
    /// How far the boundaries between layers waver, m: each boundary moves
    /// deeper and shallower by up to this, and the line where the sides'
    /// layers give way to the underside's moves with it, so the bands lie in
    /// loose painted strokes rather than along the voxels. Turf takes only a
    /// little of it, and never reaches down a face too steep to hold it.
    /// Zero keeps every boundary exact.
    pub waver: f32,
}

impl Default for Skin {
    /// Turf over earth on top, earth down the sides, pale stone under the
    /// belly, and earth inside: diggable throughout.
    fn default() -> Self {
        let layer = |depth, material| MaterialLayer { depth, material };
        Self {
            top: vec![layer(0.5, VoxelMaterialId::Grass)],
            side: Vec::new(),
            under: vec![layer(1.5, VoxelMaterialId::Limestone)],
            core: VoxelMaterialId::Dirt,
            waver: 0.8,
        }
    }
}
