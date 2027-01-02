//! Pure data types for level file deserialization.
//!
//! These structs map directly to the RON level file format.
//!
//! # Coordinate frames
//!
//! A level is a set of **segments**, each authored entirely in its own local
//! frame. `Terrain` extents, anchors and objects are all segment-local as
//! written, and `player_spawn` is local to the root segment.
//!
//! [`load_level`] resolves the placement tree and then **rewrites the
//! world-space quantities in place**: `Level::frames` is filled in, and every
//! object position and the player spawn are lifted into world coordinates.
//! Terrain extents are deliberately *not* rewritten — generation is local, which
//! is what makes a segment relocatable.
//!
//! [`load_level`]: super::loader::load_level

use nalgebra::Point3;
use serde::Deserialize;

use crate::camera::OpeningView;
use crate::collision::AABB;
use crate::distant_mountains::{DistantMountain, Footing};
use crate::fracture::DebrisBudget;
use crate::meadow::MeadowConfig;
use crate::objective::AfterDeath;
use crate::plants::{CypressSpec, LollipopSpec};
use crate::terrain::{GroundSpot, SegmentFrame};
use crate::trampoline::TrampolineShape;

use super::daylight::Daylight;
use super::footprint::{Footprint, Support};
use super::massif::{MassifPart, ReliefDef, Skin};

use crate::app::creatures::{
    BellCarrierDef, EggWalkerDef, FerryFishDef, FishDef, FishWalkerDef, FlyingFishDef,
    HeartCritterDef, KrakenDef, MusselDef, PeeperDef, PiperDef, RollerDef, ShieldbackDef,
    StalkerDef, TurtleDef,
};
use crate::app::spawnables::{
    AppleDef, AppleKind, ArchimedesTombDef, AshlarDef, BalanceDef, BananaDef, BarrelDef,
    BeachBallDef, BoxDef, BoxWallDef, BrazierDef, CapsuleDef, CoralDef, CrateDef, CypressDef,
    DeckLook, DodecahedronDef, DolosDef, DominoDef, DrumDef, FencePostDef, FleshStoneDef,
    FountainDef, FramedWindowDef, FruitDef, FruitKind, GlassSheetDef, GlazedOrbDef, GlowingOrbDef,
    HeavyCrateDef, HexPrismDef, HoneycombWallDef, HornedGateDef, HouseDef, HoverSledDef, IceBoxDef,
    IceWallDef, IcosahedronDef, IglooDef, JackDef, JarDef, JarKind, JengaDef, MenhirDef, Metal,
    MetalCubeDef, MovingPlatformDef, OctahedronDef, OutcropDef, OutcropForm, OutcropStone,
    OysterShellDef, PearlDef, PendulumDef, PlankBridgeDef, PlankDef, PlatonicSolidDef,
    PlayWheelDef, PomegranateDef, Proposition, PumpDef, PyramidDef, RockDef, ScrollDef, SeesawDef,
    ShrubDef, Spawnable, StackDef, StackItemDef, TableDef, TempleDef, TetrahedronDef, TimberDef,
    TowerDef, TrampolineDef, TreeDef, TrilithonDef, TurnedSolid, TurnedStoneDef, VoussoirArchDef,
    WickerDef, BARREL_RADIUS, BEACH_BALL_RADIUS,
};
use crate::geometry::PlatonicSolid;
use crate::platform::{DeckSuspension, RouteLoop};
use crate::terrain::MossPatch;

/// Top-level level description.
#[derive(Deserialize)]
pub struct Level {
    pub name: String,

    /// The areas the level is built from, in declaration order.
    pub segments: Vec<SegmentDef>,

    /// How segments are positioned. Exactly one entry must be a `Root`; every
    /// other segment needs exactly one `Join`.
    pub placements: Vec<Placement>,

    /// Anchor pairs that meet but derive nothing — the shortcut back to an
    /// earlier area, the second bridge across a chasm. Assertions, checked by
    /// `level_check`, never used to place anything.
    #[serde(default)]
    pub connections: Vec<Connection>,

    /// Authored in the root segment's local frame; rewritten to world
    /// coordinates by `load_level`.
    pub player_spawn: (f32, f32, f32),

    /// Where the camera looks as the level begins. Its bearing is authored
    /// and rewritten as `player_spawn` is.
    #[serde(default)]
    pub opening_view: OpeningView,

    /// Water configuration. If omitted, no water system is created.
    #[serde(default)]
    pub water: Option<WaterConfig>,

    /// Where the sun stands, and the colour of the light and the air.
    #[serde(default)]
    pub daylight: Daylight,

    /// How many pieces of each break are kept once it has been seen.
    #[serde(default)]
    pub debris: DebrisBudget,

    /// What the player still has of the level's solids after a death.
    #[serde(default)]
    pub after_death: AfterDeath,

    /// What grows on the level's lawns. If omitted, they are bare turf.
    #[serde(default)]
    pub meadow: Option<MeadowConfig>,

    /// Mountains on the horizon, drawn and nothing more. Authored in the root
    /// segment's local frame; rewritten to world coordinates by `load_level`.
    #[serde(default)]
    pub distant_mountains: Vec<DistantMountain>,

    /// World frame of each segment, parallel to `segments`.
    ///
    /// Derived from `placements` by `load_level`; empty on a `Level` that was
    /// deserialized directly without going through the loader.
    #[serde(skip)]
    pub frames: Vec<SegmentFrame>,
}

impl Level {
    /// What the level's distant mountains stand on: its sea, if it has one.
    pub fn distant_footing(&self) -> Footing {
        match self.sea() {
            Some(_) => Footing::Sea,
            None => Footing::Air,
        }
    }

    /// What keeps the edge of the level's sea, if it has one.
    pub fn kraken(&self) -> Option<KrakenDef> {
        self.sea().map(|_| KrakenDef)
    }

    fn sea(&self) -> Option<&OceanConfig> {
        self.water.as_ref()?.ocean.as_ref()
    }

    /// Every object in the level, paired with the index of its owning segment.
    pub fn objects(&self) -> impl Iterator<Item = (usize, &LevelObject)> {
        self.segments
            .iter()
            .enumerate()
            .flat_map(|(i, s)| s.objects.iter().map(move |o| (i, o)))
    }

    /// Total object count across every segment.
    pub fn object_count(&self) -> usize {
        self.segments.iter().map(|s| s.objects.len()).sum()
    }

    /// Index of a segment by name.
    pub fn segment_index(&self, name: &str) -> Option<usize> {
        self.segments.iter().position(|s| s.name == name)
    }

    /// World frame of a segment, once placement has been resolved.
    pub fn frame(&self, index: usize) -> SegmentFrame {
        self.frames
            .get(index)
            .copied()
            .unwrap_or_else(SegmentFrame::identity)
    }
}

/// One authored area: a coordinate frame's worth of terrain, anchors and
/// objects, all in that frame's local coordinates.
#[derive(Deserialize)]
pub struct SegmentDef {
    /// Unique within the level. Anchors are referred to as `segment.anchor`.
    pub name: String,
    /// Terrain generated in this segment's local frame.
    pub terrain: Terrain,
    /// Named local frames, for joining segments to each other.
    #[serde(default)]
    pub anchors: Vec<AnchorDef>,
    /// Objects authored in this segment's local frame.
    #[serde(default)]
    pub objects: Vec<LevelObject>,
    /// Where moss grows on this segment's stone.
    #[serde(default)]
    pub moss: Vec<MossPatch>,
    /// Whether this segment's objects are authored out of rest on purpose: a
    /// lab whose bodies start pressed into walls to test that contacts push
    /// them back out. `level_check` still simulates them but does not report
    /// them as not at rest.
    #[serde(default)]
    pub unsettled: bool,
}

/// A named local frame within a segment.
///
/// The anchor's local `+X` points **outward**, out of the segment — see
/// `terrain::anchor` for the diagram. `yaw` must be a multiple of 90°.
#[derive(Deserialize)]
pub struct AnchorDef {
    pub name: String,
    /// Segment-local position.
    pub pos: (f32, f32, f32),
    /// Segment-local yaw in degrees, a multiple of 90°. Defaults to 0, which
    /// faces outward along local `+X`.
    #[serde(default)]
    pub yaw: f32,
}

/// How one segment gets its world frame.
///
/// Placement is a spanning tree: exactly one `Root`, and one `Join` per
/// remaining segment. Two placements for the same segment is over-determined
/// and rejected; none is an orphan and rejected; a loop is a cycle and rejected.
/// Anything else that connects two anchors is a [`Connection`], not a placement.
#[derive(Deserialize)]
pub enum Placement {
    /// The one segment placed at an explicit world transform.
    Root {
        segment: String,
        #[serde(default)]
        origin: (f32, f32, f32),
        /// World yaw in degrees, a multiple of 90°.
        #[serde(default)]
        yaw: f32,
    },
    /// Snap this segment's `anchor` onto an already-placed `to` anchor,
    /// separated by `gap` metres.
    Join {
        segment: String,
        /// Anchor on `segment`.
        anchor: String,
        /// The anchor to mate with, as `segment.anchor`.
        to: String,
        /// Separation along the parent anchor's outward direction, in metres.
        gap: f32,
        /// Request continuous terrain across the join rather than a gap.
        ///
        /// **Not implemented** — rejected at load. Marching cubes reads an
        /// unallocated neighbour as air, so a welded boundary chunk emits a cap
        /// surface sealing the join. Cross-segment halo sampling is separate
        /// work; until it exists, express continuous structures as spawnables.
        #[serde(default)]
        weld: bool,
    },
}

/// An assertion that two anchors meet, deriving nothing.
///
/// `level_check` verifies the two anchors really do end up `gap` apart and
/// facing each other, and measures `gap` against the player's jump reach.
#[derive(Deserialize)]
pub struct Connection {
    /// `segment.anchor`.
    pub from: String,
    /// `segment.anchor`.
    pub to: String,
    /// Expected separation in metres.
    pub gap: f32,
}

/// An axis-aligned box, authored as two corners.
#[derive(Deserialize, Clone, Copy)]
pub struct Extent {
    pub min: (f32, f32, f32),
    pub max: (f32, f32, f32),
}

impl Extent {
    pub fn to_aabb(self) -> AABB {
        AABB::new(
            Point3::new(self.min.0, self.min.1, self.min.2),
            Point3::new(self.max.0, self.max.1, self.max.2),
        )
    }
}

/// Terrain description: a heightfield plus optional volumetric features.
#[derive(Deserialize)]
pub struct Terrain {
    /// Edge length of one voxel, in world units. Used directly — chunk depth is
    /// fixed by the chunk definition, so this is not scaled by any extent.
    pub voxel_size: f32,
    /// The region terrain is generated within. Chunks are allocated on demand,
    /// so an extent larger than the content costs storage only where filled.
    pub bounds: Extent,
    /// Base surface height before any features are applied.
    pub base_height: f32,
    /// Material layering by depth below the surface.
    #[serde(default)]
    pub material_layers: Vec<MaterialLayer>,
    /// Material layering by where a column's surface lies: the first band
    /// that holds the column lays its layers in place of `material_layers`,
    /// as bare rock on cliffs and sand under a coast line. A column no band
    /// holds takes `material_layers`. Heightfield only: volumes keep
    /// `material_layers`.
    #[serde(default)]
    pub surface_bands: Vec<SurfaceBand>,
    /// Encode the heightfield's surface by its distance across the slope
    /// rather than straight down, so slopes steeper than one in one mesh as
    /// smooth faces instead of half-voxel steps. A column flat on one side, at
    /// a brink or a wall's foot, is not on a slope and is encoded straight
    /// down. On unless a level turns it off.
    #[serde(default = "default_smooth_slopes")]
    pub smooth_slopes: bool,
    /// Thickness of the indestructible bedrock band at the bottom of `bounds`.
    ///
    /// The floor of the world rather than a durability tier: it exists so the
    /// player cannot dig out of the level. Everything above it yields to a big
    /// enough charge. Zero leaves the level open at the bottom.
    #[serde(default = "default_bedrock_thickness")]
    pub bedrock_thickness: f32,
    /// Heightfield features — modify surface height at each (x, z) column.
    pub features: Vec<TerrainFeature>,
    /// Volumetric features — place or carve voxels in 3D (evaluated after heightfield).
    #[serde(default)]
    pub volumes: Vec<VolumeFeature>,
    /// What the heightfield hangs on. Empty, every column is solid from the
    /// floor of `bounds` up to its surface, and the land is a slab filling
    /// them. Given, a column is solid only from the underside these shapes
    /// make up to its surface, and only inside their outlines: the land is an
    /// island in the air, with nothing around or below it. See
    /// `terrain::underside`.
    #[serde(default)]
    pub underside: Vec<UndersideFeature>,
}

/// Shapes a terrain's land hangs on, each inside its own outline. Where two
/// overlap, the solid is the union of what each holds.
#[derive(Deserialize)]
pub enum UndersideFeature {
    /// The rock under a floating island: a sheer side on its outline, from
    /// the surface down to `rim`, then a belly curving in and down to
    /// `bottom`.
    ///
    /// ```text
    ///      surface ──┐                        ┌── surface
    ///   rim ─────────┤                        ├──
    ///                 ╲                      ╱
    ///                  ╲_      taper ▸     _╱
    ///   bottom ──────────╲______________╱
    /// ```
    Keel {
        /// Closed outline in (x, z), in order around the island: its edge.
        /// Beyond it there is no ground at all.
        outline: Vec<(f32, f32)>,
        /// Absolute height of the underside on the outline. The island's side
        /// runs from the surface down to it, so the surface there less `rim`
        /// is how thick the island's edge is.
        rim: f32,
        /// Absolute height of the underside at its deepest.
        bottom: f32,
        /// Distance inland over which the underside falls from `rim` to
        /// `bottom`, steepest at the rim and level at the end. Past it the
        /// underside is flat; as long as the island's half-width it hangs to
        /// a belly under the middle.
        taper: f32,
        /// How far noise moves the outline in and out (m). With a landmass's
        /// own outline, `warp` and `seed`, the keel's edge is that landmass's
        /// coast.
        #[serde(default)]
        warp: f32,
        /// How rough the underside is (m): ribs and gullies this far in and
        /// out down its flanks, crags this far up and down under its belly.
        /// A rib reaching the outline leaves a sheer face under the coast,
        /// as deep as the belly falls over the rib's reach: keep it well
        /// short of `taper` for a belly without walls.
        #[serde(default)]
        roughness: f32,
        /// Radius of the coast's lip (m): the surface rolls over into the
        /// side along a quarter circle this wide and this deep, where without
        /// one they meet at a sharp edge. Keep it under the edge's thickness
        /// (the surface on the coast less `rim`).
        #[serde(default)]
        shoulder: f32,
        /// Noise seed for warp and crags.
        #[serde(default)]
        seed: u32,
        /// What the underside is made of: the solid nearer it than the
        /// surface. The surface's own layers lay the rest.
        #[serde(default = "default_keel_material")]
        material: VoxelMaterialId,
    },
}

/// Material of a keel that does not state one.
fn default_keel_material() -> VoxelMaterialId {
    VoxelMaterialId::Rock
}

/// Two voxels of bedrock at a 1.0 voxel size — enough that a charge cannot
/// reach through it from above.
fn default_bedrock_thickness() -> f32 {
    2.0
}

fn default_smooth_slopes() -> bool {
    true
}

/// Maps a depth range below the terrain surface to a voxel material.
#[derive(Deserialize)]
pub struct MaterialLayer {
    /// Maximum depth (from surface) at which this material appears — the
    /// layer's lower boundary, not its thickness. The first layer deeper than a
    /// sample wins, so a list whose depths do not increase leaves every layer
    /// after the first unreachable, silently.
    pub depth: f32,
    pub material: VoxelMaterialId,
}

/// The surface layers of the columns whose surface meets a band's conditions:
/// every condition given must hold.
#[derive(Deserialize)]
pub struct SurfaceBand {
    /// Absolute height the column's surface must lie below.
    #[serde(default)]
    pub below: Option<f32>,
    /// Slope (rise over run) the column's surface must exceed, as on a cliff,
    /// where soil would not stay.
    #[serde(default)]
    pub steeper_than: Option<f32>,
    /// Depth (m) a `Channel` or `Basin` must have cut the column's surface
    /// down by: a watercourse's bed and the lower part of its banks, laid
    /// unlike the ground it was cut into wherever that lies.
    #[serde(default)]
    pub cut_deeper_than: Option<f32>,
    /// Layers by depth, as `Terrain::material_layers`.
    pub layers: Vec<MaterialLayer>,
}

impl SurfaceBand {
    /// Whether a surface at `height` with `slope`, cut down `cut` m by
    /// watercourses, lies in this band.
    pub fn holds(&self, height: f32, slope: f32, cut: f32) -> bool {
        self.below.is_none_or(|below| height < below)
            && self.steeper_than.is_none_or(|steepest| slope > steepest)
            && self.cut_deeper_than.is_none_or(|deepest| cut > deepest)
    }
}

/// Voxel material identifiers matching the engine's `VoxelMaterial` enum.
#[derive(Deserialize, Clone, Copy)]
pub enum VoxelMaterialId {
    Grass,
    Dirt,
    Rock,
    Ite,
    Limestone,
    Slate,
    Sand,
}

/// Heightfield features operate on 2D (xz) coordinates, modifying the terrain
/// surface height additively.
#[derive(Deserialize)]
pub enum TerrainFeature {
    /// Inverted dome — subtracts height.
    Crater {
        center: (f32, f32),
        radius: f32,
        depth: f32,
    },
    /// Flat rectangular region set to a fixed height.
    Plateau {
        min: (f32, f32),
        max: (f32, f32),
        height: f32,
    },
    /// Thin raised strip along a line segment.
    Wall {
        from: (f32, f32),
        to: (f32, f32),
        height: f32,
        thickness: f32,
    },
    /// Linear height gradient between two points.
    Ramp {
        from: (f32, f32),
        to: (f32, f32),
        start_height: f32,
        end_height: f32,
        width: f32,
        /// Width of the ramp's flat middle, where it holds its height
        /// exactly; beyond it the ramp blends into the ground by a cosine
        /// out to `width`. Zero blends from the centreline: a V in cross
        /// section. Cut into higher ground, a flat middle is a channel's bed.
        #[serde(default)]
        flat_width: f32,
    },
    /// FBM noise layer for natural surface variation.
    TerrainRoughness {
        frequency: f32,
        amplitude: f32,
        octaves: u32,
        seed: u32,
    },
    // --- Landforms --------------------------------------------------------
    //
    // Shapes with natural outlines, set in absolute heights. A landmass only
    // ever raises the ground and a channel or basin only ever lowers it, so
    // they compose by order like union and carve. See `terrain::landform`.
    /// Land rising inside an outline: a coast and the country behind it.
    Landmass {
        /// Closed outline in (x, z), in order around the land. The coast
        /// stands at `shore_height` on it.
        outline: Vec<(f32, f32)>,
        /// Absolute height on the outline.
        shore_height: f32,
        /// Absolute height inland, once the land has risen.
        height: f32,
        /// Distance inland over which the land rises from `shore_height` to
        /// `height`. A short rise is a cliff.
        rise: f32,
        /// Distance outside the outline over which the coast falls back to
        /// the ground. Zero ends the land in a wall at the outline.
        #[serde(default)]
        skirt: f32,
        /// How far noise moves the outline in and out (m): coves and
        /// headlands finer than the outline's own points.
        #[serde(default)]
        warp: f32,
        /// Amplitude of rolling relief inland (m), fading to none at the coast.
        #[serde(default)]
        relief: f32,
        /// Noise seed for warp and relief.
        #[serde(default)]
        seed: u32,
    },
    /// Ground rolling up to a crest and down again, with no edge anywhere:
    /// a dome, a long hill, a ridge. It meets the ground at its foot level
    /// and its crest round, so swells side by side make rolling country.
    Swell {
        /// The hill's backbone in (x, crest height, z): one point is a dome,
        /// more a long hill whose crest runs between their heights. Crest
        /// heights are absolute, as a landmass's are.
        spine: Vec<(f32, f32, f32)>,
        /// Distance in plan from the spine to the foot, m. The steepest
        /// flank is about `1.54 × rise / width` (`landform::SWELL_STEEPEST`).
        width: f32,
        /// Makes one flank steeper than the other: the reach on the side
        /// the vector points to is shortened by its length (at most 0.85),
        /// and smoothly less round the sides.
        #[serde(default)]
        lean: Option<(f32, f32)>,
        /// How far noise moves the foot in and out (m), so no swell is
        /// drawn with a compass.
        #[serde(default)]
        warp: f32,
        /// Noise seed for the warp.
        #[serde(default)]
        seed: u32,
    },
    /// A watercourse cut along a polyline: a river bed, a gully, a ravine.
    Channel {
        /// Centreline in (x, bed height, z). The bed runs linearly between
        /// points, so two points close together at different heights make a
        /// fall.
        points: Vec<(f32, f32, f32)>,
        /// Full width of the flat bed.
        width: f32,
        /// Horizontal width of each bank, over which the cut rises back to
        /// the ground. A narrow bank is a steep wall.
        bank: f32,
        /// How far noise moves the channel's edges (m).
        #[serde(default)]
        warp: f32,
        /// Noise seed for the warp.
        #[serde(default)]
        seed: u32,
    },
    /// A hollow with a level floor and an irregular rim: a tarn, a plunge pool.
    Basin {
        center: (f32, f32),
        /// Mean radius of the rim, where the hollow meets the ground. The
        /// floor is level over the inner half.
        radius: f32,
        /// Absolute height of the floor.
        floor: f32,
        /// How far noise moves the rim in and out (m).
        #[serde(default)]
        warp: f32,
        /// Noise seed for the warp.
        #[serde(default)]
        seed: u32,
    },
}

/// A point on a depth-vs-threshold curve for cave generation.
///
/// The carve threshold is linearly interpolated between consecutive points.
/// At a given depth below the surface, if the 3D noise value exceeds the
/// interpolated threshold, the voxel is carved to air.
#[derive(Deserialize, Clone)]
pub struct CaveDepthPoint {
    /// Depth below the terrain surface.
    pub depth: f32,
    /// Noise threshold at this depth (0.0 = carve everything, 1.0 = carve nothing).
    pub threshold: f32,
}

/// Spatial region that controls where caves are generated.
///
/// Caves are strongest within `radius` of the center point, then fade out
/// over the `falloff` distance by blending the carve threshold toward 1.0
/// (no carving). Outside `radius + falloff`, no caves are generated.
#[derive(Deserialize, Clone)]
pub struct CaveRegion {
    /// Center of the cave region in world coordinates (x, y, z).
    pub center: (f32, f32, f32),
    /// Radius within which caves are at full strength.
    pub radius: f32,
    /// Distance beyond `radius` over which caves fade to nothing.
    pub falloff: f32,
}

/// An opening into a cave: a passage bored from a point in the open to the
/// cave region's centre, its walls roughened by the cave's own noise.
#[derive(Deserialize, Clone)]
pub struct CaveMouth {
    /// Where the passage starts: a point outside the terrain, so the passage
    /// breaks through whatever face lies between it and the cave.
    pub from: (f32, f32, f32),
    /// Half the opening's width.
    pub half_width: f32,
    /// Half the opening's height. Taller than wide reads as a sea cave's
    /// cleft; wider than tall, as a low arch.
    pub half_height: f32,
}

/// Volumetric features operate in 3D, directly placing or carving voxels.
/// Applied as a second pass after the heightfield.
#[derive(Deserialize)]
pub enum VolumeFeature {
    /// Floating solid mass with optional noisy edges for an organic look.
    Island {
        center: (f32, f32, f32),
        half_extents: (f32, f32, f32),
        edge_noise: f32,
    },
    /// Curved bridge between two 3D points.
    Arch {
        from: (f32, f32, f32),
        to: (f32, f32, f32),
        radius: f32,
        thickness: f32,
    },
    /// Vertical column rising from the heightfield surface.
    Pillar {
        center: (f32, f32),
        /// Absolute Y of the column's top, **not** its length. A pillar on a
        /// bench at y = 6 given `height: 12` stands 6 m tall, not 12.
        height: f32,
        radius: f32,
    },
    /// Horizontal bore that carves through existing terrain.
    Tunnel {
        center: (f32, f32),
        direction: (f32, f32),
        length: f32,
        radius: f32,
        depth: f32,
    },
    /// 3D noise-driven cave carving with depth-dependent threshold.
    ///
    /// Carves overhangs near the surface, cave networks at medium depth,
    /// and leaves deep rock solid. The `depth_curve` controls the carve
    /// threshold at each depth below the heightfield surface.
    Caves {
        /// Noise sample frequency — lower values produce larger caverns.
        frequency: f32,
        /// Number of FBM octaves — more octaves add finer wall detail.
        octaves: u32,
        /// Noise seed for reproducibility.
        seed: u32,
        /// Piecewise-linear curve mapping depth below surface to carve threshold.
        /// Must be sorted by depth ascending. Noise values above the threshold
        /// at a given depth will be carved.
        depth_curve: Vec<CaveDepthPoint>,
        /// Optional spatial region with soft falloff. If omitted, caves span
        /// the entire terrain.
        #[serde(default)]
        region: Option<CaveRegion>,
        /// Material layering for cave surfaces, by depth from the cave wall.
        /// If empty, falls back to the terrain's material layers.
        #[serde(default)]
        material_layers: Vec<MaterialLayer>,
        /// Downward bias applied below the local cave midpoint to flatten
        /// cave floors, making them more walkable. 0.0 = no flattening.
        #[serde(default)]
        floor_bias: f32,
        /// Openings bored from the open into the region's centre: how a cave
        /// meets a cliff face, a hillside or the sea, rather than staying
        /// wherever the noise happens to leave it. Requires `region`.
        #[serde(default)]
        mouths: Vec<CaveMouth>,
    },
    /// Solid rock lip extending horizontally from a cliff edge, creating
    /// a dramatic overhang. Pairs with a `Landmass` whose short `rise` is a
    /// cliff.
    Overhang {
        /// Start of the cliff edge line (xz).
        from: (f32, f32),
        /// End of the cliff edge line (xz).
        to: (f32, f32),
        /// Y level of the overhang (typically the cliff's `high_height`).
        height: f32,
        /// How far the lip extends outward from the cliff edge.
        depth: f32,
        /// Vertical thickness of the lip at the cliff edge.
        thickness: f32,
        /// Direction (xz) the lip extends toward (away from the cliff top).
        /// Does not need to be normalised.
        direction: (f32, f32),
        /// Noise amplitude for organic underside roughness. 0.0 = smooth.
        #[serde(default)]
        noise: f32,
        /// Noise seed for underside roughness.
        #[serde(default = "default_overhang_seed")]
        noise_seed: u32,
    },

    /// Ground modelled as clay: masses melted together where they meet and
    /// hollows carved out of them, every walkable top at its authored height.
    /// See `level::massif` and `docs/MASSIFS.md`.
    Massif {
        /// Masses and hollows. Every mass is joined before any hollow is cut.
        parts: Vec<MassifPart>,
        /// Width of the fillet where two masses meet, and of the rounding
        /// round a hollow's rim, m.
        #[serde(default)]
        blend: f32,
        /// Width of the fillet between the masses' bellies, m, reached
        /// [`terrain::massif::FUSE_DEPTH`] below the lowest rim: wider than
        /// `blend`, it melts the undersides into one without fattening the
        /// seams between the tops. No wider than `blend` changes nothing.
        ///
        /// [`terrain::massif::FUSE_DEPTH`]: crate::terrain::massif::FUSE_DEPTH
        #[serde(default)]
        fuse: f32,
        /// Soft swellings over the flanks and belly.
        #[serde(default)]
        relief: Option<ReliefDef>,
        /// What it is made of, by which way its surface faces.
        #[serde(default)]
        skin: Skin,
    },

    // --- Traversal primitives ---------------------------------------------
    //
    // Everything above shapes landscape. Everything below shapes a *route*:
    // deliberate, walkable geometry authored against the player's reach. They
    // are volume features rather than a category of their own because that
    // gets them segment-local generation, destructibility, physics through
    // `StaticGeometry` and rendering for free — see
    // `terrain::traversal` for the fields themselves.
    /// A walkable deck swept along a polyline: catwalk, bridge, cliff ledge,
    /// spiral ramp. Waypoints carry their own heights, so a route that climbs
    /// while it turns is one `Path` rather than a construction of many.
    Path {
        /// Waypoints in segment-local coordinates. At least two. Each `y` is
        /// the **walking surface**, not the middle of the deck.
        points: Vec<(f32, f32, f32)>,
        /// Full width of the deck.
        width: f32,
        /// How far the deck extends below its walking surface.
        #[serde(default = "default_deck_thickness")]
        thickness: f32,
        /// Cross-section shape.
        #[serde(default)]
        profile: PathProfile,
        #[serde(default = "default_route_material")]
        material: VoxelMaterialId,
    },

    /// A free-standing slab at a height — the atom of a jump sequence.
    Platform {
        /// Centre of the walking surface; its `y` is the surface height.
        center: (f32, f32, f32),
        /// Half-extents of the deck along local x and z.
        half_extents: (f32, f32),
        /// How far the slab extends below its walking surface.
        #[serde(default = "default_deck_thickness")]
        thickness: f32,
        #[serde(default = "default_route_material")]
        material: VoxelMaterialId,
    },

    /// Discrete steps between two heights.
    ///
    /// Not a ramp: the rise per step is what the player has to clear, and that
    /// is a number `level_check` can hold against the jump apex.
    Staircase {
        /// Foot of the flight: the level the first riser rises *from*.
        from: (f32, f32, f32),
        /// Head of the flight: the surface level of the last tread. Only its
        /// height and horizontal position are used; the run is the horizontal
        /// distance between the two.
        to: (f32, f32, f32),
        /// Full width of the treads.
        width: f32,
        /// Number of treads. The rise per step is `(to.y - from.y) / steps`.
        steps: u32,
        /// How far the flight extends below the lower of the two ends.
        #[serde(default = "default_deck_thickness")]
        thickness: f32,
        #[serde(default = "default_route_material")]
        material: VoxelMaterialId,
    },

    /// A vertical bore, for a tower or a descent, with an optional helical
    /// ledge spiralling down its wall.
    Shaft {
        /// Bore centre in local (x, z).
        center: (f32, f32),
        /// Bottom of the bore.
        from_y: f32,
        /// Top of the bore.
        to_y: f32,
        /// Bore radius.
        radius: f32,
        /// The route down the inside. Without one the shaft is a hole.
        #[serde(default)]
        ledge: Option<ShaftLedge>,
        #[serde(default = "default_route_material")]
        material: VoxelMaterialId,
    },
}

fn default_overhang_seed() -> u32 {
    99
}

/// Deck thickness used when a traversal primitive does not state one.
///
/// Thick enough to read as a structure from below at 0.5 m voxels rather than
/// as a floating sheet.
fn default_deck_thickness() -> f32 {
    1.0
}

/// Material used when a traversal primitive does not state one.
fn default_route_material() -> VoxelMaterialId {
    VoxelMaterialId::Rock
}

/// What a traversal primitive claims, in the terms an offline check can act on.
///
/// The mirror of [`LevelObject::describe`]: the primitives vary in shape, but
/// every check `level_check` runs over them reduces to one of these four
/// numbers, and keeping the reduction next to the format stops the check and
/// the generator drifting apart about what a "width" is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TraversalInfo {
    /// The RON variant name, e.g. `"Path"`.
    pub kind: &'static str,
    /// The narrowest authored dimension, in metres. Decides whether the
    /// primitive can read cleanly at its segment's voxel resolution.
    pub finest_detail: f32,
    /// Width of the surface the player walks on, where the primitive has one.
    pub walkable_width: Option<f32>,
    /// Height gained in a single move, where the primitive asks the player to
    /// climb — a staircase's rise per step.
    pub step_rise: Option<f32>,
}

impl VolumeFeature {
    /// Describe this feature if it is a traversal primitive.
    ///
    /// `None` for the landscape features: they shape ground, and nothing here
    /// is meaningful for them.
    pub fn traversal_info(&self) -> Option<TraversalInfo> {
        let info = match self {
            VolumeFeature::Path {
                width, thickness, ..
            } => TraversalInfo {
                kind: "Path",
                finest_detail: width.min(*thickness),
                walkable_width: Some(*width),
                step_rise: None,
            },

            VolumeFeature::Platform {
                half_extents,
                thickness,
                ..
            } => {
                let (x, z) = (half_extents.0 * 2.0, half_extents.1 * 2.0);
                TraversalInfo {
                    kind: "Platform",
                    finest_detail: x.min(z).min(*thickness),
                    walkable_width: Some(x.min(z)),
                    step_rise: None,
                }
            }

            VolumeFeature::Staircase {
                from,
                to,
                width,
                steps,
                thickness,
                ..
            } => {
                let steps = (*steps).max(1) as f32;
                TraversalInfo {
                    kind: "Staircase",
                    // Width and thickness only. The rise and the tread run are
                    // the *pattern*, not the resolution: a one-metre riser at
                    // one-metre voxels is a perfectly good single-voxel step,
                    // and folding it in here would demand a rise no player
                    // could climb.
                    finest_detail: width.min(*thickness),
                    walkable_width: Some(*width),
                    step_rise: Some((to.1 - from.1).abs() / steps),
                }
            }

            VolumeFeature::Shaft { radius, ledge, .. } => {
                let bore = radius * 2.0;
                match ledge {
                    Some(l) => TraversalInfo {
                        kind: "Shaft",
                        finest_detail: bore.min(l.width).min(l.thickness),
                        walkable_width: Some(l.width),
                        step_rise: None,
                    },
                    None => TraversalInfo {
                        kind: "Shaft",
                        finest_detail: bore,
                        walkable_width: None,
                        step_rise: None,
                    },
                }
            }

            _ => return None,
        };
        Some(info)
    }
}

/// Cross-section of a swept [`VolumeFeature::Path`].
#[derive(Deserialize, Clone, Copy, Default, Debug, PartialEq, Eq)]
pub enum PathProfile {
    /// Rectangular: square edges, the read of a built catwalk.
    #[default]
    Flat,
    /// Flat walking surface over a semi-elliptical underside: the read of a
    /// stone bridge, or of a ledge weathered out of a cliff.
    Rounded,
}

/// The helical ledge running down the inside of a [`VolumeFeature::Shaft`].
#[derive(Deserialize, Clone, Copy)]
pub struct ShaftLedge {
    /// Walkable width, measured inward from the bore wall. Must not exceed the
    /// bore radius.
    pub width: f32,
    /// Vertical thickness of the ledge slab.
    pub thickness: f32,
    /// Height gained per full turn. Sets how steep the descent is: at a 6 m
    /// bore radius, a 4 m pitch is a gentle spiral and a 12 m pitch is a
    /// scramble.
    pub pitch: f32,
    /// Local yaw in degrees at which the helix passes through `from_y`.
    #[serde(default)]
    pub start_angle: f32,
}

/// Visual style for box textures.
#[derive(Debug, Deserialize, Clone, Copy, Default, PartialEq, Eq)]
pub enum BoxStyle {
    WoodenCrate,
    Cardboard,
    Metal,
    Gift,
    Stone,
    Brick,
    Warning,
    #[default]
    Random,
}

/// Objects that can be placed in a level.
///
/// Each variant maps to a RON-compatible format. The [`LevelObject::to_spawnable`]
/// method converts any variant into a boxed [`Spawnable`] implementation.
/// To add a new object type:
/// 1. Create its `*Def` struct with a `Spawnable` impl in `src/app/spawnables/`.
/// 2. Add a variant here with the same fields.
/// 3. Add a conversion arm in `to_spawnable()`.
#[derive(Deserialize)]
pub enum LevelObject {
    /// Giant oyster's pearl: a pale ball that rolls, bounces and floats.
    /// `pos` is its centre.
    Pearl {
        pos: (f32, f32, f32),
    },
    /// Cupped half of a giant oyster's shell: rocks, floats as a boat, slides
    /// down what is steep. `pos` is its middle.
    OysterShell {
        pos: (f32, f32, f32),
        /// Which way it lies, degrees about `+Y`: at 0 its beak is to −X.
        #[serde(default)]
        yaw: f32,
        /// Lying on its lip, its rough side up.
        #[serde(default)]
        overturned: bool,
    },
    /// Sealed jar of wine, an amphora or a pithos: rolls in a curve, leaks
    /// when knocked, shatters into sherds. `pos` is its middle.
    Jar {
        pos: (f32, f32, f32),
        #[serde(default)]
        kind: JarKind,
        /// Which way it lies, or its handles face, degrees about `+Y`.
        #[serde(default)]
        yaw: f32,
        /// Foot to lip, m; its kind's own if not given.
        #[serde(default)]
        height: Option<f32>,
        /// Standing on its foot rather than lying on its side.
        #[serde(default)]
        standing: bool,
    },
    /// Curved fruit: swept mesh, capsule-chain collider, very low friction.
    Banana {
        pos: (f32, f32, f32),
        #[serde(default = "BananaDef::default_length")]
        length: f32,
        #[serde(default = "BananaDef::default_thickness")]
        thickness: f32,
        #[serde(default = "BananaDef::default_curvature")]
        curvature: f32,
        #[serde(default = "BananaDef::default_ripeness")]
        ripeness: f32,
        #[serde(default = "BananaDef::default_density")]
        density: f32,
        #[serde(default = "BananaDef::default_restitution")]
        restitution: f32,
        #[serde(default = "BananaDef::default_friction")]
        friction: f32,
    },
    /// Sealed wooden barrel, hollow: floats high and rolls on its belly.
    Barrel {
        pos: (f32, f32, f32),
    },
    BeachBall {
        pos: (f32, f32, f32),
    },
    /// A giant garden fruit: floats, and comes to rest stalk up.
    Fruit {
        pos: (f32, f32, f32),
        kind: FruitKind,
        /// Radius of the sphere it collides as, m.
        #[serde(default = "FruitDef::default_radius")]
        radius: f32,
        /// The solid shut inside it, let out where it bursts.
        #[serde(default)]
        holds: Option<PlatonicSolid>,
    },
    /// A giant apple: hard and crisp, it bounces where softer fruit splits,
    /// and snaps into wedges. Nothing breaks a golden one.
    Apple {
        pos: (f32, f32, f32),
        #[serde(default)]
        kind: AppleKind,
        /// Radius of the sphere it collides as, m.
        #[serde(default = "AppleDef::default_radius")]
        radius: f32,
    },
    /// A giant pomegranate: rolls and floats, crown up. A firm knock cracks
    /// it open; a hard one bursts it into rind and seeds.
    Pomegranate {
        pos: (f32, f32, f32),
        /// Radius of the sphere it collides as, m.
        #[serde(default = "PomegranateDef::default_radius")]
        radius: f32,
    },
    /// A lapis orb banded and studded in gilt: floats, finial up.
    GlazedOrb {
        pos: (f32, f32, f32),
        /// Radius of the sphere it collides as, m.
        #[serde(default = "GlazedOrbDef::default_radius")]
        radius: f32,
    },
    /// Self-illuminated sphere with beach-ball physics. Subject for lighting work.
    GlowingOrb {
        pos: (f32, f32, f32),
        /// Surface and glow tint. Defaults to cyan.
        #[serde(default)]
        colour: Option<(f32, f32, f32)>,
        /// Emitted luminance. Hue-independent: the same value is the same
        /// brightness for any `colour`, and blooms above the bloom threshold.
        #[serde(default)]
        glow: Option<f32>,
    },
    /// One of the Platonic solids the player takes. Hangs where it is
    /// authored; nothing can move it. Every one in the level must be taken
    /// before its goal can be reached.
    Solid {
        /// Where its middle hangs.
        pos: (f32, f32, f32),
        /// Which of the five.
        kind: PlatonicSolid,
    },
    /// A page of Euclid's *Elements*: a papyrus roll held open on a figure,
    /// hanging where it is authored and turning. Taken by walking into it;
    /// no level needs it.
    Scroll {
        /// Where the middle of its open sheet hangs.
        pos: (f32, f32, f32),
        /// Whose figure it carries.
        proposition: Proposition,
    },
    /// The bronze tripod brazier that ends the level: lit by arriving at it
    /// with every solid taken. A heavy body like any other, and knocked
    /// over, it can no longer be lit.
    Brazier {
        /// Ground point under the middle of its three feet.
        pos: (f32, f32, f32),
        /// Horizontal distance from `pos` that counts as arriving.
        #[serde(default = "BrazierDef::default_radius")]
        radius: f32,
    },
    /// Raw box with full control over dimensions, appearance, and physics.
    Box {
        pos: (f32, f32, f32),
        half_extents: (f32, f32, f32),
        /// Rotation about `+Y` in degrees, within the segment's frame.
        #[serde(default)]
        yaw: f32,
        #[serde(default)]
        style: BoxStyle,
        #[serde(default = "BoxDef::default_density")]
        density: f32,
        #[serde(default = "BoxDef::default_restitution")]
        restitution: f32,
        #[serde(default = "BoxDef::default_friction")]
        friction: f32,
    },
    /// Wooden board, 0.6 m thick. Defaults: style=WoodenCrate, density=20.
    Plank {
        pos: (f32, f32, f32),
        length: f32,
        width: f32,
        /// Rotation about `+Y` in degrees, within the segment's frame.
        #[serde(default)]
        yaw: f32,
    },
    /// Standard crate. Defaults: style=WoodenCrate, density=50.
    Crate {
        pos: (f32, f32, f32),
        /// Cube half-extent.
        size: f32,
    },
    /// Dense crate. Defaults: style=Metal, density=150.
    HeavyCrate {
        pos: (f32, f32, f32),
        size: f32,
    },
    /// Block of ice: bevelled, see-through, light and very slippery. Any
    /// rectangular-prism proportions, from a cube to a frozen paving slab.
    IceBox {
        pos: (f32, f32, f32),
        /// Half-extents, before the edges are cut back.
        #[serde(default = "IceBoxDef::default_half_extents")]
        half_extents: (f32, f32, f32),
        /// Rotation about `+Y`, in degrees.
        #[serde(default)]
        yaw: f32,
    },
    /// Cube of one solid metal at its real density, with its element stamped
    /// on its `+Z` face.
    MetalCube {
        pos: (f32, f32, f32),
        #[serde(default)]
        metal: Metal,
        /// Edge length, in metres.
        #[serde(default = "MetalCubeDef::default_size")]
        size: f32,
        /// Rotation about `+Y`, in degrees.
        #[serde(default)]
        yaw: f32,
    },
    /// Dressed marble block from a fallen temple: heavy, it sinks, and
    /// cracks in two on a long fall. A Greek letter is cut in its `+Z` face.
    Ashlar {
        pos: (f32, f32, f32),
        /// Edge length, in metres.
        #[serde(default = "AshlarDef::default_size")]
        size: f32,
        /// Rotation about `+Y`, in degrees.
        #[serde(default)]
        yaw: f32,
        /// The mason's letter, a Greek capital; picked from where it stands
        /// when none is named.
        #[serde(default)]
        mark: Option<char>,
    },
    /// Squared oak baulk, its grain along `+X`: light enough to push, and it
    /// floats with room to carry the player. Burns.
    Timber {
        pos: (f32, f32, f32),
        /// Edge length, in metres.
        #[serde(default = "TimberDef::default_size")]
        size: f32,
        /// Rotation about `+Y`, in degrees.
        #[serde(default)]
        yaw: f32,
    },
    /// Woven willow hamper: light, thrown far by a blast, burns. Water runs
    /// through its walls: it floats, but goes under with the player on it.
    Wicker {
        pos: (f32, f32, f32),
        /// Edge length, in metres.
        #[serde(default = "WickerDef::default_size")]
        size: f32,
        /// Rotation about `+Y`, in degrees.
        #[serde(default)]
        yaw: f32,
    },
    /// Fluted marble drum of a fallen column: heavy, it sinks, and lying on
    /// its side (its axis along `+X`) it rolls. Cracks on a long fall.
    ColumnDrum {
        pos: (f32, f32, f32),
        #[serde(default = "DrumDef::default_radius")]
        radius: f32,
        /// Length along its axis, m.
        #[serde(default = "DrumDef::default_length")]
        length: f32,
        /// Rotation about `+Y`, in degrees.
        #[serde(default)]
        yaw: f32,
        /// Standing on an end rather than lying ready to roll.
        #[serde(default)]
        standing: bool,
    },
    /// Block of Bosch's glazed blue coral: floats, and shatters at a light
    /// blow (half a metre's fall) into several pieces.
    Coral {
        pos: (f32, f32, f32),
        /// Edge length, in metres.
        #[serde(default = "CoralDef::default_size")]
        size: f32,
        /// Rotation about `+Y`, in degrees.
        #[serde(default)]
        yaw: f32,
    },
    /// Block of Bosch's pink flesh-stone: as heavy as water, it hangs where
    /// it is put in a pool; struck hard it splits and leaks, harder it bursts.
    FleshStone {
        pos: (f32, f32, f32),
        /// Edge length, in metres.
        #[serde(default = "FleshStoneDef::default_size")]
        size: f32,
        /// Rotation about `+Y`, in degrees.
        #[serde(default)]
        yaw: f32,
    },
    /// Wall of ice bricks in a running bond. Loose bricks: it can be knocked
    /// down.
    IceWall {
        /// Centre of the wall's bottom edge.
        base: (f32, f32, f32),
        #[serde(default = "IceWallDef::default_brick")]
        brick_half_extents: (f32, f32, f32),
        /// Bricks per course.
        columns: u32,
        /// Courses stacked upward.
        rows: u32,
        /// Rotation about `+Y` in degrees; the wall runs along its own `+X`.
        #[serde(default)]
        yaw: f32,
        /// Offset alternate courses by half a brick. Off gives stack bond.
        #[serde(default = "IceWallDef::default_stagger")]
        stagger: bool,
    },
    /// A pane of glass that cracks where it is hit and drops the shards.
    /// Lying, fixed (welded to the world along its long edges) and given a
    /// `bearing` below a person's weight it is a floor over a drop that gives
    /// way under anyone who stops on it; loose it falls and shatters on
    /// whatever it lands on.
    GlassSheet {
        /// Centre of the pane.
        pos: (f32, f32, f32),
        /// Width along the pane's `+X`, and height (up, or along `+Z` when
        /// lying).
        #[serde(default = "GlassSheetDef::default_size")]
        size: (f32, f32),
        #[serde(default = "GlassSheetDef::default_thickness")]
        thickness: f32,
        /// Rotation about `+Y` in degrees.
        #[serde(default)]
        yaw: f32,
        /// Flat like a floor rather than upright like a window.
        #[serde(default)]
        lying: bool,
        /// Welded to the world along its two long edges. Off gives a loose
        /// sheet that topples and shatters.
        #[serde(default = "GlassSheetDef::default_fixed")]
        fixed: bool,
        /// Contact spike in N·s that cracks the glass.
        #[serde(default = "GlassSheetDef::default_impact_threshold")]
        impact_threshold: f32,
        /// Blast loading in N·s/m² that frees a shard.
        #[serde(default = "GlassSheetDef::default_blast_threshold")]
        blast_threshold: f32,
        /// Newtons the pane bears indefinitely; zero never tires.
        #[serde(default)]
        bearing: f32,
        /// Seconds a cell lasts at twice its bearing.
        #[serde(default = "GlassSheetDef::default_endurance")]
        endurance: f32,
    },
    /// A free-standing gothic window: marble tracery on a slate base, with
    /// three panes that craze where they are hit. One loose body, so it can
    /// be knocked over, and a fall shatters the glass.
    FramedWindow {
        /// Centre of the base slab's underside.
        pos: (f32, f32, f32),
        /// Rotation about `+Y` in degrees; the glass faces `+Z` at zero.
        #[serde(default)]
        yaw: f32,
        /// Width of the glazed opening.
        #[serde(default = "FramedWindowDef::default_width")]
        width: f32,
        /// Height of the opening's straight sides below the arch.
        #[serde(default = "FramedWindowDef::default_height")]
        height: f32,
        #[serde(default = "FramedWindowDef::default_thickness")]
        thickness: f32,
        /// Contact spike in N·s that cracks a pane.
        #[serde(default = "FramedWindowDef::default_impact_threshold")]
        impact_threshold: f32,
        /// Blast impulse in N·s that frees a shard.
        #[serde(default = "FramedWindowDef::default_blast_threshold")]
        blast_threshold: f32,
        /// Impulse in N·s that pulls a shard out of the stone.
        #[serde(default = "FramedWindowDef::default_frame_grip")]
        frame_grip: f32,
    },
    /// Corbelled dome of ice blocks with a doorway. Fixed, not loose — ice is
    /// far too slippery for a dome of it to stand on its own.
    Igloo {
        /// Centre of the igloo's floor.
        pos: (f32, f32, f32),
        /// Outer radius of the dome, which is also its height.
        #[serde(default = "IglooDef::default_radius")]
        radius: f32,
        #[serde(default = "IglooDef::default_wall_thickness")]
        wall_thickness: f32,
        /// Height of one course, measured along the dome's surface.
        #[serde(default = "IglooDef::default_block_height")]
        block_height: f32,
        /// Width of the doorway. Zero for a sealed dome.
        #[serde(default = "IglooDef::default_door_width")]
        door_width: f32,
        #[serde(default = "IglooDef::default_door_height")]
        door_height: f32,
        /// Rotation about `+Y` in degrees; the doorway faces its own `+X`.
        #[serde(default)]
        yaw: f32,
        /// Blast impulse, in N·s at a block, that tears that block free.
        #[serde(default = "IglooDef::default_fracture_threshold")]
        fracture_threshold: f32,
    },
    /// Vertical stack — auto-computes Y positions bottom-up from base.
    Stack {
        base: (f32, f32, f32),
        items: Vec<StackItem>,
        /// Rotation about `+Y` in degrees, applied to every item that has an
        /// axis (the planks).
        #[serde(default)]
        yaw: f32,
    },
    /// Shorthand for N identical boxes stacked vertically.
    Tower {
        base: (f32, f32, f32),
        box_half_extents: (f32, f32, f32),
        count: u32,
        /// Rotation about `+Y` in degrees. Meaningful whenever the boxes are
        /// not cubes.
        #[serde(default)]
        yaw: f32,
        #[serde(default = "TowerDef::default_density")]
        density: f32,
    },
    /// Grid of boxes, optionally staggered for a brick-like pattern.
    BoxWall {
        base: (f32, f32, f32),
        box_half_extents: (f32, f32, f32),
        columns: u32,
        rows: u32,
        /// Rotation about `+Y` in degrees — which way the wall faces.
        #[serde(default)]
        yaw: f32,
        #[serde(default = "BoxWallDef::default_density")]
        density: f32,
        #[serde(default)]
        stagger: bool,
    },
    /// Prefab house structure built from boxes.
    House {
        pos: (f32, f32, f32),
        half_extents: (f32, f32, f32),
    },
    /// Capsule (cylinder + hemisphere caps).
    Capsule {
        pos: (f32, f32, f32),
        half_height: f32,
        radius: f32,
        #[serde(default = "CapsuleDef::default_density")]
        density: f32,
        #[serde(default = "CapsuleDef::default_restitution")]
        restitution: f32,
        #[serde(default = "CapsuleDef::default_friction")]
        friction: f32,
    },
    /// Standing stone anchored to terrain. Released when terrain is destroyed.
    /// A carved fountain tower standing in a lake, which lifts the lake's
    /// water and throws it from spouts round its upper bulb. Its spire,
    /// bulb, column and arms break off at their necks.
    Fountain {
        /// The bed it stands on.
        pos: GroundSpot,
        /// Its size against the 6.4 m tower of scale 1.
        #[serde(default = "FountainDef::default_scale")]
        scale: f32,
        /// The most water it moves, m³/s.
        #[serde(default = "FountainDef::default_rate")]
        rate: f32,
        /// How fast its water leaves a spout, m/s.
        #[serde(default = "FountainDef::default_jet_speed")]
        jet_speed: f32,
    },
    /// A sculpted garden rock of a form from the catalogue (`OutcropForm`:
    /// `Dome`, `Egg`, `Spires`, `Horns`), welded into the ground; a blast
    /// breaks its spikes, horns and ring off, bites into a dome or an egg,
    /// and bursts the glass in its openings.
    Outcrop {
        /// The ground it stands on: the lowest round its footprint there, its
        /// sides over any that falls away steeply.
        pos: GroundSpot,
        /// Which form, and what is chosen of it, e.g. `Spires(spikes: 5)`.
        form: OutcropForm,
        /// Its size against the form at scale 1.
        #[serde(default = "OutcropDef::default_scale")]
        scale: f32,
        /// Rotation about `+Y` in degrees, within the segment's frame.
        #[serde(default)]
        yaw: f32,
        /// What varies it from others of its form; by default one taken
        /// from where it stands.
        #[serde(default)]
        seed: Option<u32>,
        /// The stone it is carved from: its colour, mottle, grain and
        /// roughness, e.g. `stone: (colour: (0.3, 0.32, 0.28))`, to match
        /// the ground round it or stand apart from it.
        #[serde(default)]
        stone: OutcropStone,
    },
    /// A stone bulb with a standpipe, welded into the bed of a pond, that
    /// lifts the pond's water and throws it from spouts round the pipe's head.
    Pump {
        /// The bed it stands on.
        pos: GroundSpot,
        #[serde(default = "PumpDef::default_radius")]
        radius: f32,
        /// Height of the pipe's head above the bed, m.
        #[serde(default = "PumpDef::default_height")]
        height: f32,
        /// The most water it moves, m³/s.
        #[serde(default = "PumpDef::default_rate")]
        rate: f32,
        /// How fast its water leaves a spout, m/s.
        #[serde(default = "PumpDef::default_jet_speed")]
        jet_speed: f32,
    },
    Menhir {
        /// The ground it stands on.
        pos: GroundSpot,
        #[serde(default = "MenhirDef::default_half_height")]
        half_height: f32,
        #[serde(default = "MenhirDef::default_bottom_radius")]
        bottom_radius: f32,
        #[serde(default = "MenhirDef::default_top_radius")]
        top_radius: f32,
        #[serde(default = "MenhirDef::default_density")]
        density: f32,
    },
    /// Small field stone bedded in the terrain, a different shape per seed.
    /// Released when terrain is destroyed.
    Rock {
        /// The ground it is bedded in.
        pos: GroundSpot,
        #[serde(default = "RockDef::default_size")]
        size: f32,
        #[serde(default)]
        seed: Option<u32>,
        #[serde(default = "RockDef::default_bury")]
        bury: f32,
        #[serde(default = "RockDef::default_density")]
        density: f32,
    },
    /// Shrub — a ball of leaves. Rooted, nothing collides with it: bodies
    /// wade through its leaves, and a blast tears it loose. Loose, it is a
    /// clump on a light core that tumbles and stops.
    Shrub {
        /// The ground it stands on.
        pos: GroundSpot,
        /// Radius of the clump, in metres.
        #[serde(default = "ShrubDef::default_radius")]
        radius: f32,
        /// Whether it starts torn loose.
        #[serde(default)]
        loose: bool,
        /// Its height overall, in metres: taller than its width a column,
        /// lower a mound. Absent, a round shrub.
        #[serde(default)]
        height: Option<f32>,
    },
    /// Tree — a lollipop: a slender, solid trunk under one round crown of
    /// leaves, or a fork of branches under several. Its leaves drag what
    /// passes through them as a shrub's do; a blast does not tear them off.
    Tree {
        /// The ground the trunk grows from.
        pos: GroundSpot,
        /// Height from the ground to the top of its leaves, in metres.
        #[serde(default = "TreeDef::default_height")]
        height: f32,
        /// Radius of the main crown, in metres.
        #[serde(default = "TreeDef::default_crown_radius")]
        crown_radius: f32,
        /// How many crowns.
        #[serde(default = "TreeDef::default_crowns")]
        crowns: usize,
    },
    /// Cypress — one tall, narrow crown of leaves on a short, solid trunk.
    /// Its crown breaks off under a blast close to it, loose as a shrub.
    Cypress {
        /// The ground the trunk grows from.
        pos: GroundSpot,
        /// Height from the ground to the top of its leaves, in metres.
        #[serde(default = "CypressDef::default_height")]
        height: f32,
        /// Radius of the crown at its widest, in metres.
        #[serde(default = "CypressDef::default_radius")]
        radius: f32,
    },
    /// Vertical post anchored to terrain. Released when terrain is destroyed.
    FencePost {
        /// The ground it stands on.
        pos: GroundSpot,
        #[serde(default = "FencePostDef::default_half_height")]
        half_height: f32,
        #[serde(default = "FencePostDef::default_radius")]
        radius: f32,
        #[serde(default = "FencePostDef::default_density")]
        density: f32,
    },
    /// Roller — a rolling boulder creature that hunts the player.
    ///
    /// Not a prop: it carries a brain and hit points, and it will come after
    /// whoever placed it. See `src/app/creatures/`.
    Roller {
        /// The ground it stands on.
        pos: GroundSpot,
        #[serde(default = "RollerDef::default_radius")]
        radius: f32,
        #[serde(default = "RollerDef::default_speed")]
        speed: f32,
        #[serde(default = "RollerDef::default_spin_up_time")]
        spin_up_time: f32,
        #[serde(default = "RollerDef::default_sight_range")]
        sight_range: f32,
    },
    /// Heart critter — a small creature that runs from the player and
    /// restores hit points to whoever catches it. See `src/app/creatures/`.
    HeartCritter {
        /// The ground it stands on.
        pos: GroundSpot,
        #[serde(default = "HeartCritterDef::default_speed")]
        speed: f32,
        #[serde(default = "HeartCritterDef::default_flee_range")]
        flee_range: f32,
        #[serde(default = "HeartCritterDef::default_reward")]
        reward: f32,
    },
    /// Fish — a small fish that darts away from the player. Starts in
    /// the water over its position; nothing spawns where there is none.
    /// See `src/app/creatures/`.
    Fish {
        /// The bed of the water it starts in.
        pos: GroundSpot,
        #[serde(default = "FishDef::default_flee_range")]
        flee_range: f32,
    },
    /// Turtle — a sea turtle cruising just under the surface. Starts in the
    /// water over its position. See `src/app/creatures/`.
    Turtle {
        /// The bed of the water it starts in.
        pos: GroundSpot,
        #[serde(default = "TurtleDef::default_flee_range")]
        flee_range: f32,
    },
    /// Shieldback — a low pale shield trailing cobalt streamers, gliding
    /// over the floor of the shallows. Starts on the floor of the water
    /// over its position. See `src/app/creatures/`.
    Shieldback {
        /// The bed it starts on.
        pos: GroundSpot,
        #[serde(default = "ShieldbackDef::default_flee_range")]
        flee_range: f32,
    },
    /// Peeper — a one-eyed stalker on stilts that pecks at whoever it
    /// notices. Fragile and killable, unlike the roller.
    /// See `src/app/creatures/`.
    Peeper {
        /// The ground it stands on.
        pos: GroundSpot,
        #[serde(default = "PeeperDef::default_speed")]
        speed: f32,
        #[serde(default = "PeeperDef::default_sight_range")]
        sight_range: f32,
        #[serde(default = "PeeperDef::default_peck_damage")]
        peck_damage: f32,
    },
    /// Stalker — a tall bird-headed figure on stilts that chases at a walk and
    /// pecks from a long way off.
    /// See `src/app/creatures/`.
    Stalker {
        /// The ground it stands on.
        pos: GroundSpot,
    },
    /// EggWalker — a cracked eggshell on two legs: quick, weak, and meant to come
    /// several at a time.
    /// See `src/app/creatures/`.
    EggWalker {
        /// The ground it stands on.
        pos: GroundSpot,
    },
    /// FishWalker — a fish on a man's legs that follows its quarry into water.
    /// See `src/app/creatures/`.
    FishWalker {
        /// The ground it stands on.
        pos: GroundSpot,
    },
    /// BellCarrier — a small thing under a bronze bell that nothing can hurt; it is
    /// dealt with by where it is made to walk.
    /// See `src/app/creatures/`.
    BellCarrier {
        /// The ground it stands on.
        pos: GroundSpot,
    },
    /// Piper — a bagpipe that squats where it is put and lobs bombs at whoever
    /// it can see.
    /// See `src/app/creatures/`.
    Piper {
        /// The ground it stands on.
        pos: GroundSpot,
    },
    /// FlyingFish — a winged fish that holds a height over the ground and stoops on
    /// whoever is in the open.
    /// See `src/app/creatures/`.
    FlyingFish {
        /// The ground it stands on.
        pos: GroundSpot,
        /// How far from there it hunts, m; without one, wherever it sees
        /// someone.
        #[serde(default)]
        territory: Option<f32>,
    },
    /// Mussel — a great shell lying open that snaps shut on whoever steps into it.
    /// See `src/app/creatures/`.
    Mussel {
        /// The ground it stands on.
        pos: GroundSpot,
    },
    /// Pendulum — terrain-anchored frame with a swinging ball.
    Pendulum {
        /// The ground it stands on.
        pos: GroundSpot,
        #[serde(default = "PendulumDef::default_frame_height")]
        frame_height: f32,
        #[serde(default = "PendulumDef::default_arm_length")]
        arm_length: f32,
        #[serde(default = "PendulumDef::default_rope_length")]
        rope_length: f32,
        #[serde(default = "PendulumDef::default_ball_radius")]
        ball_radius: f32,
        #[serde(default = "PendulumDef::default_ball_density")]
        ball_density: f32,
    },
    /// Powered platform shuttling between two authored points under its own
    /// motor. Unanchored: a blast can shove it off its route and it flies back,
    /// but stripping its drive drops it out of the sky for good.
    MovingPlatform {
        /// The patrol, in order. The platform spawns on the first. Explicit Y —
        /// the travel is authored, not derived from the ground under it. Two
        /// waypoints is a shuttle; more than two corner at each one.
        waypoints: Vec<(f32, f32, f32)>,
        /// Turn around at the end of the list, or wrap and go again.
        #[serde(default = "MovingPlatformDef::default_looping")]
        looping: RouteLoop,
        #[serde(default = "MovingPlatformDef::default_half_extents")]
        half_extents: (f32, f32, f32),
        #[serde(default = "MovingPlatformDef::default_speed")]
        speed: f32,
        /// Spin-up time in seconds, and with it how tightly the platform
        /// corners. See `MovingPlatformDef::spin_up`.
        #[serde(default = "MovingPlatformDef::default_spin_up")]
        spin_up: f32,
        /// Deck density in kg/m³. With `half_extents` this is the mass, which
        /// decides both how hard the platform pushes and how much a blast
        /// moves it. See `MovingPlatformDef::density`.
        #[serde(default = "MovingPlatformDef::default_density")]
        density: f32,
        /// How far the deck tips under a player on its edge, and how fast the
        /// ring that follows dies away.
        #[serde(default = "MovingPlatformDef::default_suspension")]
        suspension: DeckSuspension,
        /// The solid that rides on its deck.
        #[serde(default)]
        carries: Option<PlatonicSolid>,
        /// What its deck looks like: `Striped`, or `Thistle`, a flying
        /// thistle that plays the same. See `MovingPlatformDef::look`.
        #[serde(default)]
        look: DeckLook,
    },
    /// FerryFish — a flatfish the size of a cart that swims through the air along
    /// a patrol, a moving platform the player rides on its back. See
    /// `src/app/creatures/ferry_fish/`.
    FerryFish {
        /// The patrol, where its middle passes, in order. Explicit Y, as a
        /// platform's. It starts on the first, facing the second.
        waypoints: Vec<(f32, f32, f32)>,
        /// Wrap and go round again, or turn around at the end of the list.
        #[serde(default = "FerryFishDef::default_looping")]
        looping: RouteLoop,
        #[serde(default = "FerryFishDef::default_speed")]
        speed: f32,
        /// Spin-up time in seconds, and with it how wide it corners.
        #[serde(default = "FerryFishDef::default_spin_up")]
        spin_up: f32,
        /// How far its back tips under a player on its edge.
        #[serde(default = "FerryFishDef::default_suspension")]
        suspension: DeckSuspension,
    },
    /// Spinning playground wheel anchored to terrain. Spins freely around Y.
    PlayWheel {
        /// The ground it stands on.
        pos: GroundSpot,
        #[serde(default = "PlayWheelDef::default_radius")]
        radius: f32,
        #[serde(default = "PlayWheelDef::default_thickness")]
        thickness: f32,
        #[serde(default = "PlayWheelDef::default_density")]
        density: f32,
        #[serde(default = "PlayWheelDef::default_hub_height")]
        hub_height: f32,
    },
    /// Seesaw — tilting beam with seats, anchored at fulcrum.
    Seesaw {
        /// The ground it stands on.
        pos: GroundSpot,
        #[serde(default = "SeesawDef::default_beam_half_length")]
        beam_half_length: f32,
        #[serde(default = "SeesawDef::default_beam_half_width")]
        beam_half_width: f32,
        #[serde(default = "SeesawDef::default_beam_half_thickness")]
        beam_half_thickness: f32,
        #[serde(default = "SeesawDef::default_fulcrum_height")]
        fulcrum_height: f32,
        #[serde(default = "SeesawDef::default_density")]
        density: f32,
    },
    /// Regular tetrahedron with ConvexHull collider.
    Tetrahedron {
        pos: (f32, f32, f32),
        #[serde(default = "TetrahedronDef::default_size")]
        size: f32,
        #[serde(default = "TetrahedronDef::default_density")]
        density: f32,
        #[serde(default = "TetrahedronDef::default_restitution")]
        restitution: f32,
        #[serde(default = "TetrahedronDef::default_friction")]
        friction: f32,
    },
    /// Regular octahedron with ConvexHull collider.
    Octahedron {
        pos: (f32, f32, f32),
        #[serde(default = "OctahedronDef::default_size")]
        size: f32,
        #[serde(default = "OctahedronDef::default_density")]
        density: f32,
        #[serde(default = "OctahedronDef::default_restitution")]
        restitution: f32,
        #[serde(default = "OctahedronDef::default_friction")]
        friction: f32,
    },
    /// Regular dodecahedron with ConvexHull collider.
    Dodecahedron {
        pos: (f32, f32, f32),
        #[serde(default = "DodecahedronDef::default_size")]
        size: f32,
        #[serde(default = "DodecahedronDef::default_density")]
        density: f32,
        #[serde(default = "DodecahedronDef::default_restitution")]
        restitution: f32,
        #[serde(default = "DodecahedronDef::default_friction")]
        friction: f32,
    },
    /// Hexagonal prism with ConvexHull collider.
    HexPrism {
        pos: (f32, f32, f32),
        #[serde(default = "HexPrismDef::default_radius")]
        radius: f32,
        #[serde(default = "HexPrismDef::default_half_height")]
        half_height: f32,
        #[serde(default = "HexPrismDef::default_density")]
        density: f32,
        #[serde(default = "HexPrismDef::default_restitution")]
        restitution: f32,
        #[serde(default = "HexPrismDef::default_friction")]
        friction: f32,
    },
    /// Honeycomb wall — tiled hexagonal prisms in a honeycomb grid.
    HoneycombWall {
        base: (f32, f32, f32),
        #[serde(default = "HoneycombWallDef::default_columns")]
        columns: u32,
        /// Rotation about `+Y` in degrees — which way the wall faces.
        #[serde(default)]
        yaw: f32,
        #[serde(default = "HoneycombWallDef::default_rows")]
        rows: u32,
        #[serde(default = "HexPrismDef::default_radius")]
        radius: f32,
        #[serde(default = "HexPrismDef::default_half_height")]
        half_height: f32,
        #[serde(default = "HexPrismDef::default_density")]
        density: f32,
    },
    /// Regular icosahedron with ConvexHull collider.
    Icosahedron {
        pos: (f32, f32, f32),
        #[serde(default = "IcosahedronDef::default_size")]
        size: f32,
        #[serde(default = "IcosahedronDef::default_density")]
        density: f32,
        #[serde(default = "IcosahedronDef::default_restitution")]
        restitution: f32,
        #[serde(default = "IcosahedronDef::default_friction")]
        friction: f32,
    },
    /// Hover sled — a plastic hull riding four force-field pods, steered by
    /// where its rider stands.
    HoverSled {
        /// Ground point under its middle; it spawns hovering over it.
        pos: (f32, f32, f32),
        /// Rotation about `+Y` in degrees, within the segment's frame: 0
        /// points its nose along `+X`.
        #[serde(default)]
        yaw: f32,
    },
    /// Trampoline — a round bed on coil springs, sprung from a hoop on legs.
    Trampoline {
        /// Ground point under its centre, where its feet stand.
        pos: (f32, f32, f32),
        /// Rotation about `+Y` in degrees, within the segment's frame.
        #[serde(default)]
        yaw: f32,
        /// Radius of the hoop's centreline, in metres.
        #[serde(default = "TrampolineDef::default_radius")]
        radius: f32,
    },
    /// Table — compound body (top slab + 4 legs).
    Table {
        pos: (f32, f32, f32),
        /// Rotation about `+Y` in degrees, within the segment's frame.
        #[serde(default)]
        yaw: f32,
        /// Half-extents of the table top (x, y_thickness, z).
        #[serde(default = "TableDef::default_top_half_extents")]
        top_half_extents: (f32, f32, f32),
        /// Half-extents of each leg.
        #[serde(default = "TableDef::default_leg_half_extents")]
        leg_half_extents: (f32, f32, f32),
        #[serde(default = "TableDef::default_density")]
        density: f32,
        #[serde(default = "TableDef::default_restitution")]
        restitution: f32,
        #[serde(default = "TableDef::default_friction")]
        friction: f32,
    },
    /// Pyramid — square-based pyramid of sandstone blocks.
    Pyramid {
        base: (f32, f32, f32),
        block_half_extents: (f32, f32, f32),
        /// Number of blocks along each side of the bottom layer.
        base_width: u32,
        #[serde(default = "PyramidDef::default_density")]
        density: f32,
    },
    /// Dolos — concrete breakwater armour unit. Central shank with two
    /// perpendicular flukes, one at each end.
    Dolos {
        /// Ground point under it, where its lowest point rests.
        pos: (f32, f32, f32),
        /// Rotation about `+Y` in degrees, within the segment's frame.
        #[serde(default)]
        yaw: f32,
        #[serde(default = "DolosDef::default_shank_length")]
        shank_length: f32,
        #[serde(default = "DolosDef::default_fluke_length")]
        fluke_length: f32,
        #[serde(default = "DolosDef::default_thickness")]
        thickness: f32,
        #[serde(default = "DolosDef::default_density")]
        density: f32,
        #[serde(default = "DolosDef::default_restitution")]
        restitution: f32,
        #[serde(default = "DolosDef::default_friction")]
        friction: f32,
    },
    /// Domino row — tall thin blocks spaced for chain toppling.
    Domino {
        base: (f32, f32, f32),
        /// Direction the row extends in (x, z).
        direction: (f32, f32),
        #[serde(default = "DominoDef::default_count")]
        count: u32,
        #[serde(default = "DominoDef::default_spacing")]
        spacing: f32,
        #[serde(default = "DominoDef::default_half_extents")]
        half_extents: (f32, f32, f32),
        #[serde(default = "DominoDef::default_density")]
        density: f32,
    },
    /// Voussoir arch — semicircular masonry arch with abutment pillars.
    VoussoirArch {
        base: (f32, f32, f32),
        #[serde(default = "VoussoirArchDef::default_inner_radius")]
        inner_radius: f32,
        #[serde(default = "VoussoirArchDef::default_thickness")]
        thickness: f32,
        #[serde(default = "VoussoirArchDef::default_depth")]
        depth: f32,
        #[serde(default = "VoussoirArchDef::default_num_voussoirs")]
        num_voussoirs: u32,
        #[serde(default = "VoussoirArchDef::default_abutment_height")]
        abutment_height: f32,
        #[serde(default = "VoussoirArchDef::default_density")]
        density: f32,
        #[serde(default = "VoussoirArchDef::default_friction")]
        friction: f32,
    },
    /// Jack — classic six-pointed metal toy. Three perpendicular bars.
    Jack {
        pos: (f32, f32, f32),
        #[serde(default = "JackDef::default_length")]
        length: f32,
        #[serde(default = "JackDef::default_thickness")]
        thickness: f32,
        #[serde(default = "JackDef::default_density")]
        density: f32,
        #[serde(default = "JackDef::default_restitution")]
        restitution: f32,
        #[serde(default = "JackDef::default_friction")]
        friction: f32,
    },
    /// Jenga tower — alternating layers of three planks rotated 90°.
    Jenga {
        base: (f32, f32, f32),
        #[serde(default = "JengaDef::default_layers")]
        layers: u32,
        #[serde(default = "JengaDef::default_block_half_length")]
        block_half_length: f32,
        #[serde(default = "JengaDef::default_density")]
        density: f32,
        #[serde(default = "JengaDef::default_friction")]
        friction: f32,
    },
    /// Plank bridge — rustic destructible bridge with two beams and cross-planks.
    PlankBridge {
        pos: (f32, f32, f32),
        #[serde(default = "PlankBridgeDef::default_length")]
        length: f32,
        #[serde(default = "PlankBridgeDef::default_beam_spacing")]
        beam_spacing: f32,
        #[serde(default = "PlankBridgeDef::default_plank_count")]
        plank_count: u32,
        #[serde(default = "PlankBridgeDef::default_beam_half_extents")]
        beam_half_extents: (f32, f32, f32),
        #[serde(default = "PlankBridgeDef::default_plank_half_extents")]
        plank_half_extents: (f32, f32, f32),
        #[serde(default = "PlankBridgeDef::default_density")]
        density: f32,
        #[serde(default)]
        yaw: f32,
        #[serde(default = "PlankBridgeDef::default_fracture_threshold")]
        fracture_threshold: f32,
        #[serde(default = "PlankBridgeDef::default_contact_threshold")]
        contact_threshold: f32,
    },
    /// Neolithic trilithon — two uprights with a lintel.
    Trilithon {
        pos: (f32, f32, f32),
        /// Rotation about `+Y` in degrees — which way the doorway faces.
        #[serde(default)]
        yaw: f32,
        #[serde(default = "TrilithonDef::default_upright_half_height")]
        upright_half_height: f32,
        #[serde(default = "TrilithonDef::default_upright_half_width")]
        upright_half_width: f32,
        #[serde(default = "TrilithonDef::default_upright_half_depth")]
        upright_half_depth: f32,
        #[serde(default = "TrilithonDef::default_gap")]
        gap: f32,
        #[serde(default = "TrilithonDef::default_lintel_half_thickness")]
        lintel_half_thickness: f32,
        #[serde(default = "TrilithonDef::default_lintel_overhang")]
        lintel_overhang: f32,
        #[serde(default = "TrilithonDef::default_density")]
        density: f32,
    },
    /// Horned gate: two lapis horns meeting in a pointed arch, loose masonry.
    HornedGate {
        pos: (f32, f32, f32),
        #[serde(default)]
        yaw: f32,
        #[serde(default = "HornedGateDef::default_size")]
        size: f32,
    },
    /// A balance to weigh stones in: a beam on a frame, a pan at each end.
    Balance {
        pos: (f32, f32, f32),
        #[serde(default)]
        yaw: f32,
        #[serde(default)]
        lean: f32,
    },
    /// A sphere, a cone or a cylinder of one bore, to weigh against each
    /// other.
    TurnedStone {
        pos: (f32, f32, f32),
        solid: TurnedSolid,
        #[serde(default = "TurnedStoneDef::default_radius")]
        radius: f32,
    },
    /// Archimedes' tomb: a column with a sphere in a cylinder on it.
    ArchimedesTomb {
        pos: (f32, f32, f32),
        #[serde(default)]
        yaw: f32,
    },
    /// Classical Greek Doric temple with peristyle colonnade.
    Temple {
        pos: (f32, f32, f32),
        #[serde(default = "TempleDef::default_column_height")]
        column_height: f32,
        #[serde(default = "TempleDef::default_front_columns")]
        front_columns: u32,
        #[serde(default = "TempleDef::default_side_columns")]
        side_columns: u32,
    },
    /// Any free object, dropped straight down from where it is authored until
    /// it touches something: the terrain, or an object placed before it.
    ///
    /// ```ron
    /// Dropped(Octahedron(pos: (30.0, 3.0, -30.0), size: 1.5)),
    /// ```
    ///
    /// The authored height is where the fall starts, which is how an author
    /// picks the surface: from inside a temple it lands on the floor, from
    /// above it on the roof. The whole object falls as one and stops where
    /// its real colliders first touch; an object of one body is first turned
    /// the least it takes onto a face it can rest on. A drop into water falls
    /// to the bed and, if the water holds it up, rises to float at its draft.
    /// Dropped objects are placed after every other object, in file order, so
    /// a drop lands on the structures around it and on the drops before it.
    /// See `level::drop`.
    Dropped(Box<LevelObject>),
}

/// How much ground a stack covers, taken from its widest item.
///
/// The bottom item is what actually touches the terrain, but the ones above it
/// are what fall off if the ground steps away — and an author who stacks a long
/// plank on a small crate means the plank to be over solid ground. The widest is
/// therefore the honest answer, and it is the conservative one.
fn stack_ground_half_extents(items: &[StackItem]) -> (f32, f32) {
    items
        .iter()
        .map(|item| match item {
            StackItem::Crate { size } | StackItem::HeavyCrate { size } => (*size, *size),
            StackItem::Plank { length, width } => (length * 0.5, width * 0.5),
            StackItem::BeachBall => (BEACH_BALL_RADIUS, BEACH_BALL_RADIUS),
            StackItem::Capsule { radius, .. } => (*radius, *radius),
        })
        .fold((0.0_f32, 0.0_f32), |acc, (x, z)| {
            (acc.0.max(x), acc.1.max(z))
        })
}

/// Where a level object is authored, as far as validation and schematics are
/// concerned.
///
/// Spawnables vary enormously in what they build, but every one of them is
/// placed either at an explicit point or by being stood on the terrain. A free
/// object's height is exactly what was authored. An anchored one's is the
/// terrain's: a height authored for it only says which ground is meant, and is
/// wrong when no ground is near it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ObjectPlacement {
    /// Authored at an explicit position.
    Free(Point3<f32>),
    /// Authored on the ground: the spawner takes the height from the terrain
    /// surface the spot names.
    TerrainAnchored(GroundSpot),
    /// Authored at the point its fall starts from; the spawner drops it onto
    /// whatever is below, so its height is derived rather than authored.
    Dropped(Point3<f32>),
}

impl ObjectPlacement {
    /// Horizontal position, which both forms have.
    pub fn xz(&self) -> (f32, f32) {
        match self {
            ObjectPlacement::Free(p) | ObjectPlacement::Dropped(p) => (p.x, p.z),
            ObjectPlacement::TerrainAnchored(spot) => spot.xz(),
        }
    }
}

/// How an object responds to the yaw of the segment it is authored in.
///
/// See [`LevelObject::orientability`] for the audit this encodes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Orientable {
    /// A quarter turn changes nothing observable.
    Symmetric,
    /// Carries a yaw, which the segment's turn is added to.
    Turns,
    /// Has a meaningful axis but no yaw yet: it keeps its world orientation
    /// while its segment turns around it.
    Fixed,
}

/// An object's variant name and authored placement.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ObjectInfo {
    /// The RON variant name, e.g. `"BeachBall"`.
    pub kind: &'static str,
    pub placement: ObjectPlacement,
    /// The ground it covers, not just the point it was authored at.
    pub footprint: Footprint,
    /// Whether that ground is expected to be continuous under it.
    pub support: Support,
}

impl LevelObject {
    /// The name of every kind of object a level can place: this enum's
    /// variants, as its own deserializer lists them when asked for one
    /// that is not among them, but for `Dropped`, which wraps an object
    /// of another kind.
    pub fn kinds() -> Vec<&'static str> {
        match ron::from_str::<LevelObject>("NoSuchKind()") {
            Err(ron::error::SpannedError {
                code: ron::Error::NoSuchEnumVariant { expected, .. },
                ..
            }) => expected
                .iter()
                .copied()
                .filter(|&kind| kind != "Dropped")
                .collect(),
            other => unreachable!(
                "a kind that is none of the variants is refused with their names, not {:?}",
                other.err()
            ),
        }
    }

    /// Variant name and authored placement, for validation and schematics.
    ///
    /// Deliberately exhaustive rather than derived: adding a spawnable should
    /// force a decision about whether it is free-standing or terrain-anchored,
    /// because getting that wrong silently mis-validates every level using it.
    pub fn describe(&self) -> ObjectInfo {
        use ObjectPlacement::{Free, TerrainAnchored};

        let point = |p: &(f32, f32, f32)| Free(Point3::new(p.0, p.1, p.2));

        let (kind, placement) = match self {
            LevelObject::Jar { pos, .. } => ("Jar", point(pos)),
            LevelObject::OysterShell { pos, .. } => ("OysterShell", point(pos)),
            LevelObject::Banana { pos, .. } => ("Banana", point(pos)),
            LevelObject::Barrel { pos } => ("Barrel", point(pos)),
            LevelObject::BeachBall { pos } => ("BeachBall", point(pos)),
            LevelObject::Pearl { pos } => ("Pearl", point(pos)),
            LevelObject::Apple { pos, .. } => ("Apple", point(pos)),
            LevelObject::Pomegranate { pos, .. } => ("Pomegranate", point(pos)),
            LevelObject::Fruit { pos, .. } => ("Fruit", point(pos)),
            LevelObject::GlazedOrb { pos, .. } => ("GlazedOrb", point(pos)),
            LevelObject::GlowingOrb { pos, .. } => ("GlowingOrb", point(pos)),
            LevelObject::Solid { pos, .. } => ("Solid", point(pos)),
            LevelObject::Scroll { pos, .. } => ("Scroll", point(pos)),
            LevelObject::Brazier { pos, .. } => ("Brazier", point(pos)),
            LevelObject::Box { pos, .. } => ("Box", point(pos)),
            LevelObject::Plank { pos, .. } => ("Plank", point(pos)),
            LevelObject::Crate { pos, .. } => ("Crate", point(pos)),
            LevelObject::HeavyCrate { pos, .. } => ("HeavyCrate", point(pos)),
            LevelObject::IceBox { pos, .. } => ("IceBox", point(pos)),
            LevelObject::MetalCube { pos, .. } => ("MetalCube", point(pos)),
            LevelObject::Ashlar { pos, .. } => ("Ashlar", point(pos)),
            LevelObject::FleshStone { pos, .. } => ("FleshStone", point(pos)),
            LevelObject::Coral { pos, .. } => ("Coral", point(pos)),
            LevelObject::ColumnDrum { pos, .. } => ("ColumnDrum", point(pos)),
            LevelObject::Wicker { pos, .. } => ("Wicker", point(pos)),
            LevelObject::Timber { pos, .. } => ("Timber", point(pos)),
            LevelObject::IceWall { base, .. } => ("IceWall", point(base)),
            LevelObject::GlassSheet { pos, .. } => ("GlassSheet", point(pos)),
            LevelObject::FramedWindow { pos, .. } => ("FramedWindow", point(pos)),
            LevelObject::Igloo { pos, .. } => ("Igloo", point(pos)),
            LevelObject::Stack { base, .. } => ("Stack", point(base)),
            LevelObject::Tower { base, .. } => ("Tower", point(base)),
            LevelObject::BoxWall { base, .. } => ("BoxWall", point(base)),
            LevelObject::House { pos, .. } => ("House", point(pos)),
            LevelObject::Capsule { pos, .. } => ("Capsule", point(pos)),
            LevelObject::Menhir { pos, .. } => ("Menhir", TerrainAnchored(*pos)),
            LevelObject::Pump { pos, .. } => ("Pump", TerrainAnchored(*pos)),
            LevelObject::Fountain { pos, .. } => ("Fountain", TerrainAnchored(*pos)),
            LevelObject::Outcrop { pos, .. } => ("Outcrop", TerrainAnchored(*pos)),
            LevelObject::Rock { pos, .. } => ("Rock", TerrainAnchored(*pos)),
            LevelObject::FencePost { pos, .. } => ("FencePost", TerrainAnchored(*pos)),
            LevelObject::Shrub { pos, .. } => ("Shrub", TerrainAnchored(*pos)),
            LevelObject::Tree { pos, .. } => ("Tree", TerrainAnchored(*pos)),
            LevelObject::Cypress { pos, .. } => ("Cypress", TerrainAnchored(*pos)),
            LevelObject::Roller { pos, .. } => ("Roller", TerrainAnchored(*pos)),
            LevelObject::HeartCritter { pos, .. } => ("HeartCritter", TerrainAnchored(*pos)),
            LevelObject::Fish { pos, .. } => ("Fish", TerrainAnchored(*pos)),
            LevelObject::Turtle { pos, .. } => ("Turtle", TerrainAnchored(*pos)),
            LevelObject::Shieldback { pos, .. } => ("Shieldback", TerrainAnchored(*pos)),
            LevelObject::Peeper { pos, .. } => ("Peeper", TerrainAnchored(*pos)),
            LevelObject::Stalker { pos } => ("Stalker", TerrainAnchored(*pos)),
            LevelObject::EggWalker { pos } => ("EggWalker", TerrainAnchored(*pos)),
            LevelObject::FishWalker { pos } => ("FishWalker", TerrainAnchored(*pos)),
            LevelObject::BellCarrier { pos } => ("BellCarrier", TerrainAnchored(*pos)),
            LevelObject::Piper { pos } => ("Piper", TerrainAnchored(*pos)),
            LevelObject::FlyingFish { pos, .. } => ("FlyingFish", TerrainAnchored(*pos)),
            LevelObject::Mussel { pos } => ("Mussel", TerrainAnchored(*pos)),
            LevelObject::Pendulum { pos, .. } => ("Pendulum", TerrainAnchored(*pos)),
            LevelObject::MovingPlatform { waypoints, .. } => (
                "MovingPlatform",
                // The deck at its spawn point, which is the first waypoint. A
                // platform spends most of its life away from there, but the
                // footprint is about what it is placed on.
                // An empty list is degenerate and the platform will not move;
                // reporting the origin keeps `describe` total rather than
                // making every caller handle a case a level should not author.
                waypoints.first().map_or(Free(Point3::origin()), point),
            ),
            LevelObject::FerryFish { waypoints, .. } => (
                "FerryFish",
                waypoints.first().map_or(Free(Point3::origin()), point),
            ),
            LevelObject::PlayWheel { pos, .. } => ("PlayWheel", TerrainAnchored(*pos)),
            LevelObject::Seesaw { pos, .. } => ("Seesaw", TerrainAnchored(*pos)),
            LevelObject::Tetrahedron { pos, .. } => ("Tetrahedron", point(pos)),
            LevelObject::Octahedron { pos, .. } => ("Octahedron", point(pos)),
            LevelObject::Dodecahedron { pos, .. } => ("Dodecahedron", point(pos)),
            LevelObject::HexPrism { pos, .. } => ("HexPrism", point(pos)),
            LevelObject::HoneycombWall { base, .. } => ("HoneycombWall", point(base)),
            LevelObject::Icosahedron { pos, .. } => ("Icosahedron", point(pos)),
            LevelObject::HoverSled { pos, .. } => ("HoverSled", point(pos)),
            LevelObject::Trampoline { pos, .. } => ("Trampoline", point(pos)),
            LevelObject::Table { pos, .. } => ("Table", point(pos)),
            LevelObject::Pyramid { base, .. } => ("Pyramid", point(base)),
            LevelObject::Dolos { pos, .. } => ("Dolos", point(pos)),
            LevelObject::Domino { base, .. } => ("Domino", point(base)),
            LevelObject::VoussoirArch { base, .. } => ("VoussoirArch", point(base)),
            LevelObject::Jack { pos, .. } => ("Jack", point(pos)),
            LevelObject::Jenga { base, .. } => ("Jenga", point(base)),
            LevelObject::PlankBridge { pos, .. } => ("PlankBridge", point(pos)),
            LevelObject::Trilithon { pos, .. } => ("Trilithon", point(pos)),
            LevelObject::HornedGate { pos, .. } => ("HornedGate", point(pos)),
            LevelObject::Balance { pos, .. } => ("Balance", point(pos)),
            LevelObject::TurnedStone { pos, .. } => ("TurnedStone", point(pos)),
            LevelObject::ArchimedesTomb { pos, .. } => ("ArchimedesTomb", point(pos)),
            LevelObject::Temple { pos, .. } => ("Temple", point(pos)),
            LevelObject::Dropped(inner) => {
                let info = inner.describe();
                let placement = match info.placement {
                    Free(p) => ObjectPlacement::Dropped(p),
                    // The loader rejects a drop around anything but a free
                    // object, so this is only ever seen before validation.
                    other => other,
                };
                (info.kind, placement)
            }
        };

        ObjectInfo {
            kind,
            placement,
            footprint: self.footprint(),
            support: self.support(),
        }
    }

    /// How much ground this object covers, in its own axes.
    ///
    /// Exhaustive for the same reason [`Self::describe`] is, and the stakes are
    /// the same: an object given a point footprint it does not deserve is
    /// validated at one corner, which is the failure this exists to end.
    ///
    /// Two rules keep the answers honest. It describes what touches the
    /// **ground**, so a pendulum's overhead arm and a temple's roof overhang do
    /// not count. And it is measured from the authored point, which is not
    /// always the middle — [`Footprint::Rect::offset`] carries the difference.
    ///
    /// Approximation is fine and intended. Anything within a voxel of a point
    /// is [`Footprint::Point`], and a shape whose corners do not matter gets a
    /// disc. The check downstream reports drops of a metre and more.
    pub fn footprint(&self) -> Footprint {
        use Footprint::{Disc, Point, Rect};

        // Objects built as a grid of parts run `n` cells either side of the
        // authored point, so the half-extent is the cell half-extent times the
        // count, not times the count less one.
        let grid_half = |count: u32, cell_half: f32| count as f32 * cell_half;

        let rect = |half_x: f32, half_z: f32, yaw: f32| Rect {
            offset: (0.0, 0.0),
            half: (half_x, half_z),
            yaw,
        };

        match self {
            // Loose props: a fruit, a ball, a die. Every one of them is within
            // a voxel of the point it was authored at.
            LevelObject::OysterShell { .. } => Disc {
                radius: OysterShellDef::RADIUS,
            },
            LevelObject::Jar { kind, height, .. } => Disc {
                radius: height.unwrap_or(kind.height()) * 0.5,
            },
            LevelObject::Banana { length, .. } => Disc {
                radius: length * 0.5,
            },
            LevelObject::Barrel { .. } => Disc {
                radius: BARREL_RADIUS,
            },
            LevelObject::BeachBall { .. } => Point,
            LevelObject::Pearl { .. } => Point,
            LevelObject::Pomegranate { .. } => Point,
            LevelObject::Apple { .. } => Point,
            LevelObject::Fruit { .. } => Point,
            LevelObject::GlazedOrb { .. } => Point,
            LevelObject::GlowingOrb { .. } => Point,
            // Hangs in the air and is never stood on; what it covers is the
            // point it was authored at.
            LevelObject::Solid { .. } => Point,
            LevelObject::Scroll { .. } => Point,
            // It stands on its three feet.
            LevelObject::Brazier { .. } => Disc {
                radius: BrazierDef::FOOTPRINT_RADIUS,
            },
            LevelObject::Capsule { radius, .. } => Disc { radius: *radius },
            LevelObject::Tetrahedron { size, .. } => Disc { radius: *size },
            LevelObject::Octahedron { size, .. } => Disc { radius: *size },
            LevelObject::Dodecahedron { size, .. } => Disc { radius: *size },
            LevelObject::Icosahedron { size, .. } => Disc { radius: *size },
            LevelObject::HexPrism { radius, .. } => Disc { radius: *radius },
            LevelObject::Jack { length, .. } => Disc {
                radius: length * 0.5,
            },
            // Three perpendicular bars; the shank is the longest of them.
            LevelObject::Dolos { shank_length, .. } => Disc {
                radius: shank_length * 0.5,
            },

            // Single boxes. `size` on the crates is a half-extent.
            LevelObject::Box {
                half_extents, yaw, ..
            } => rect(half_extents.0, half_extents.2, *yaw),
            LevelObject::Plank {
                length, width, yaw, ..
            } => rect(length * 0.5, width * 0.5, *yaw),
            LevelObject::Crate { size, .. } => rect(*size, *size, 0.0),
            LevelObject::HeavyCrate { size, .. } => rect(*size, *size, 0.0),
            LevelObject::IceBox {
                half_extents, yaw, ..
            } => rect(half_extents.0, half_extents.2, *yaw),
            LevelObject::ColumnDrum {
                radius,
                length,
                yaw,
                standing,
                ..
            } => {
                if *standing {
                    rect(*radius, *radius, *yaw)
                } else {
                    rect(length * 0.5, *radius, *yaw)
                }
            }
            LevelObject::MetalCube { size, yaw, .. }
            | LevelObject::Timber { size, yaw, .. }
            | LevelObject::FleshStone { size, yaw, .. }
            | LevelObject::Coral { size, yaw, .. }
            | LevelObject::Wicker { size, yaw, .. }
            | LevelObject::Ashlar { size, yaw, .. } => rect(size * 0.5, size * 0.5, *yaw),
            LevelObject::House { half_extents, .. } => rect(half_extents.0, half_extents.2, 0.0),
            // A window stands on its bottom edge; a floor covers its size.
            LevelObject::GlassSheet {
                size,
                thickness,
                yaw,
                lying,
                ..
            } => {
                let depth = if *lying {
                    size.1 * 0.5
                } else {
                    thickness * 0.5
                };
                rect(size.0 * 0.5, depth, *yaw)
            }
            LevelObject::FramedWindow { width, yaw, .. } => {
                let (half_w, half_d) = FramedWindowDef::base_half_footprint(*width);
                rect(half_w, half_d, *yaw)
            }

            // Assemblies that stand on one patch of ground.
            LevelObject::Stack { items, yaw, .. } => {
                let (half_x, half_z) = stack_ground_half_extents(items);
                rect(half_x, half_z, *yaw)
            }
            LevelObject::Tower {
                box_half_extents,
                yaw,
                ..
            } => rect(box_half_extents.0, box_half_extents.2, *yaw),
            LevelObject::BoxWall {
                box_half_extents,
                columns,
                yaw,
                ..
            } => rect(
                grid_half(*columns, box_half_extents.0),
                box_half_extents.2,
                *yaw,
            ),
            LevelObject::IceWall {
                brick_half_extents,
                columns,
                yaw,
                ..
            } => rect(
                grid_half(*columns, brick_half_extents.0),
                brick_half_extents.2,
                *yaw,
            ),
            // The dome touches the ground all the way round its base.
            LevelObject::Igloo { radius, .. } => Disc { radius: *radius },
            LevelObject::HoneycombWall {
                columns,
                radius,
                half_height,
                yaw,
                ..
            } => {
                // Pointy-topped hex tiling: centres are sqrt(3) * radius apart
                // along the wall's own +X, and the prism axis is Z.
                let cell_half = radius * 3.0_f32.sqrt() * 0.5;
                rect(grid_half(*columns, cell_half), *half_height, *yaw)
            }
            LevelObject::Pyramid {
                block_half_extents,
                base_width,
                ..
            } => rect(
                grid_half(*base_width, block_half_extents.0),
                grid_half(*base_width, block_half_extents.2),
                0.0,
            ),
            LevelObject::Jenga {
                block_half_length, ..
            } => rect(*block_half_length, *block_half_length, 0.0),
            LevelObject::HoverSled { yaw, .. } => rect(0.78, 0.5, *yaw),
            LevelObject::Trampoline { radius, yaw, .. } => {
                let reach = TrampolineShape::with_radius(*radius).footprint_radius();
                rect(reach, reach, *yaw)
            }
            LevelObject::Table {
                top_half_extents,
                yaw,
                ..
            } => rect(top_half_extents.0, top_half_extents.2, *yaw),
            LevelObject::VoussoirArch {
                inner_radius,
                thickness,
                depth,
                ..
            } => rect(inner_radius + thickness, depth * 0.5, 0.0),
            LevelObject::Trilithon {
                gap,
                upright_half_width,
                upright_half_depth,
                lintel_overhang,
                yaw,
                ..
            } => rect(
                gap * 0.5 + upright_half_width * 2.0 + lintel_overhang,
                *upright_half_depth,
                *yaw,
            ),
            LevelObject::Balance { yaw, .. } => {
                let (half_x, half_z) = BalanceDef::half_footprint();
                rect(half_x, half_z, *yaw)
            }
            LevelObject::TurnedStone { radius, .. } => Disc { radius: *radius },
            LevelObject::ArchimedesTomb { yaw, .. } => {
                let half = ArchimedesTombDef::half_footprint();
                rect(half, half, *yaw)
            }
            LevelObject::HornedGate { yaw, size, .. } => {
                let (half_x, half_z) = HornedGateDef::half_footprint(*size);
                rect(half_x, half_z, *yaw)
            }
            LevelObject::Temple {
                pos,
                column_height,
                front_columns,
                side_columns,
            } => {
                let def = TempleDef {
                    pos: *pos,
                    column_height: *column_height,
                    front_columns: *front_columns,
                    side_columns: *side_columns,
                };
                let (half_x, half_z) = def.ground_half_extents();
                rect(half_x, half_z, 0.0)
            }

            // A domino row is authored at its *first* block and extends one way
            // from there. Blocks are turned so their thin axis — local +Z —
            // points along the row, which is the axis they topple along.
            LevelObject::Domino {
                direction,
                count,
                spacing,
                half_extents,
                ..
            } => {
                let span = count.saturating_sub(1) as f32 * spacing;
                Rect {
                    offset: (0.0, span * 0.5),
                    half: (half_extents.0, span * 0.5 + half_extents.2),
                    yaw: direction.0.atan2(direction.1).to_degrees(),
                }
            }

            // The bridge runs along its own +Z; the beams straddle +X.
            LevelObject::PlankBridge {
                length,
                beam_spacing,
                beam_half_extents,
                yaw,
                ..
            } => rect(beam_spacing * 0.5 + beam_half_extents.0, length * 0.5, *yaw),

            // Terrain-anchored: the height is derived, so placement cannot be
            // authored wrongly and the footprint is never validated. Recorded
            // truthfully anyway, for anything that draws the level rather than
            // checks it.
            LevelObject::Menhir { bottom_radius, .. } => Disc {
                radius: *bottom_radius,
            },
            LevelObject::Pump { radius, .. } => Disc { radius: *radius },
            // Its base is what stands on the bed.
            LevelObject::Fountain { scale, .. } => Disc {
                radius: 1.2 * scale,
            },
            LevelObject::Outcrop { form, scale, .. } => Disc {
                radius: form.footprint() * scale,
            },
            LevelObject::FencePost { radius, .. } => Disc { radius: *radius },
            // Its core is what touches the ground; the leaves round it give.
            LevelObject::Shrub { radius, .. } => Disc {
                radius: radius * 0.6,
            },
            LevelObject::Rock { size, .. } => Disc { radius: size * 0.5 },
            // Only its trunk touches the ground.
            LevelObject::Tree { .. } => Disc {
                radius: LollipopSpec::default().trunk_radius,
            },
            LevelObject::Cypress { .. } => Disc {
                radius: CypressSpec::default().trunk_radius,
            },
            LevelObject::Roller { radius, .. } => Disc { radius: *radius },
            // Small and it moves off immediately; the footprint is only
            // ever about what it is standing on at spawn.
            LevelObject::HeartCritter { .. } => Disc { radius: 0.15 },
            LevelObject::Fish { .. } => Disc { radius: 0.2 },
            LevelObject::Turtle { .. } => Disc { radius: 0.45 },
            LevelObject::Shieldback { .. } => Disc { radius: 0.6 },
            // All legs: what it stands on is a stance barely wider than
            // its own haunch, whatever the eye on top of it measures.
            LevelObject::Peeper { .. } => Disc { radius: 0.25 },
            LevelObject::Stalker { .. } => Disc { radius: 0.3 },
            LevelObject::EggWalker { .. } => Disc { radius: 0.3 },
            LevelObject::FishWalker { .. } => Disc { radius: 0.3 },
            LevelObject::BellCarrier { .. } => Disc { radius: 0.45 },
            LevelObject::Piper { .. } => Disc { radius: 0.5 },
            LevelObject::FlyingFish { .. } => Disc { radius: 0.5 },
            LevelObject::Mussel { .. } => Disc { radius: 0.75 },
            LevelObject::PlayWheel { radius, .. } => Disc { radius: *radius },
            // The deck at its spawn point. A platform spends most of its life
            // away from there, but the footprint is about what it is placed
            // over.
            LevelObject::MovingPlatform { half_extents, .. } => {
                rect(half_extents.0, half_extents.2, 0.0)
            }
            // Its deck: the disc of its body, its fins and wings overhead of
            // nothing it is placed on.
            LevelObject::FerryFish { .. } => rect(1.55, 2.2, 0.0),
            // Both stand on a single post or fulcrum; what reaches out sideways
            // is overhead and touches nothing.
            LevelObject::Pendulum { .. } => Point,
            LevelObject::Seesaw { .. } => Point,
            LevelObject::Dropped(inner) => inner.footprint(),
        }
    }

    /// Whether the ground under this object is expected to be continuous.
    ///
    /// A short list on purpose. Marking something [`Support::Spanning`] silences
    /// the footprint check for it, so the bar is that having nothing underneath
    /// is the object's *purpose* rather than a shape it happens to tolerate.
    pub fn support(&self) -> Support {
        match self {
            // The one thing in the library authored to cross a gap. Reporting
            // the void under its middle would be reporting that it works.
            LevelObject::PlankBridge { .. } => Support::Spanning,
            // A held pane is welded along its edges; a glass floor over a
            // drop is the whole reason to have one.
            LevelObject::GlassSheet { fixed: true, .. } => Support::Spanning,
            LevelObject::Fish { .. }
            | LevelObject::Turtle { .. }
            | LevelObject::FlyingFish { .. } => Support::Afloat,
            LevelObject::Dropped(inner) => inner.support(),
            _ => Support::Bedded,
        }
    }

    /// Whether this object's *shape* follows its segment's yaw, not just its
    /// position.
    ///
    /// The audit behind [`Self::place_in`], written out rather than inferred.
    /// Three answers, and the enum makes the difference explicit because it is
    /// the difference between "nothing to do" and "not done yet":
    ///
    /// - [`Orientable::Symmetric`] — a sphere, a cube, a vertical post, a
    ///   regular solid. A quarter turn changes nothing observable, so there is
    ///   no work and never will be.
    /// - [`Orientable::Turns`] — carries a `yaw` that `place_in` adds the
    ///   segment's turn to.
    /// - [`Orientable::Fixed`] — has a meaningful axis and does **not** yet
    ///   carry a yaw. `level_check` warns when one is placed in a rotated
    ///   segment; it will keep its world orientation while the segment turns
    ///   around it.
    pub fn orientability(&self) -> Orientable {
        use Orientable::{Fixed, Symmetric, Turns};
        match self {
            // Turned by their own yaw.
            LevelObject::Box { .. }
            | LevelObject::IceBox { .. }
            | LevelObject::MetalCube { .. }
            | LevelObject::Ashlar { .. }
            | LevelObject::FleshStone { .. }
            | LevelObject::Coral { .. }
            | LevelObject::ColumnDrum { .. }
            | LevelObject::Wicker { .. }
            | LevelObject::Jar { .. }
            | LevelObject::OysterShell { .. }
            | LevelObject::Timber { .. }
            | LevelObject::IceWall { .. }
            | LevelObject::GlassSheet { .. }
            | LevelObject::FramedWindow { .. }
            | LevelObject::Igloo { .. }
            | LevelObject::Plank { .. }
            | LevelObject::Stack { .. }
            | LevelObject::Tower { .. }
            | LevelObject::BoxWall { .. }
            | LevelObject::HoneycombWall { .. }
            | LevelObject::HornedGate { .. }
            | LevelObject::Balance { .. }
            | LevelObject::ArchimedesTomb { .. }
            | LevelObject::Trampoline { .. }
            | LevelObject::HoverSled { .. }
            | LevelObject::Table { .. }
            | LevelObject::Dolos { .. }
            | LevelObject::Trilithon { .. }
            | LevelObject::PlankBridge { .. }
            | LevelObject::Outcrop { .. }
            // Domino carries its axis as a vector, which place_in rotates.
            | LevelObject::Domino { .. } => Turns,

            // No observable orientation: spheres, cubes, bodies of revolution
            // about the vertical, and regular solids whose resting pose is
            // arbitrary anyway.
            LevelObject::Barrel { .. }
            | LevelObject::TurnedStone { .. }
            | LevelObject::BeachBall { .. }
            | LevelObject::Pearl { .. }
            | LevelObject::Pomegranate { .. }
            | LevelObject::Apple { .. }
            | LevelObject::Fruit { .. }
            | LevelObject::GlazedOrb { .. }
            | LevelObject::GlowingOrb { .. }
            | LevelObject::Solid { .. }
            // It turns about the vertical as it hangs.
            | LevelObject::Scroll { .. }
            | LevelObject::Brazier { .. }
            | LevelObject::Crate { .. }
            | LevelObject::HeavyCrate { .. }
            | LevelObject::Capsule { .. }
            | LevelObject::Menhir { .. }
            | LevelObject::Pump { .. }
            | LevelObject::Fountain { .. }
            // Its pose is drawn from its seed; there is no authored one to turn.
            | LevelObject::Rock { .. }
            | LevelObject::FencePost { .. }
            | LevelObject::Shrub { .. }
            | LevelObject::Tree { .. }
            | LevelObject::Cypress { .. }
            | LevelObject::Roller { .. }
            | LevelObject::HeartCritter { .. }
            | LevelObject::Fish { .. }
            | LevelObject::Turtle { .. }
            | LevelObject::Shieldback { .. }
            | LevelObject::Peeper { .. }
            | LevelObject::Stalker { .. }
            | LevelObject::EggWalker { .. }
            | LevelObject::FishWalker { .. }
            | LevelObject::BellCarrier { .. }
            | LevelObject::Piper { .. }
            | LevelObject::FlyingFish { .. }
            | LevelObject::Mussel { .. }
            | LevelObject::PlayWheel { .. }
            | LevelObject::Tetrahedron { .. }
            | LevelObject::Octahedron { .. }
            | LevelObject::Dodecahedron { .. }
            | LevelObject::Icosahedron { .. }
            | LevelObject::HexPrism { .. }
            | LevelObject::Jack { .. }
            // Square-based and layer-alternating: a quarter turn maps each of
            // these onto an equally valid instance of itself.
            | LevelObject::Pyramid { .. }
            | LevelObject::Jenga { .. } => Symmetric,

            // Genuinely directional, not yet turnable. Each builds internal
            // structure from more than a body rotation — a swing plane, a
            // colonnade, an arch — so each is its own piece of work rather
            // than one more `yaw` field.
            LevelObject::Banana { .. }
            | LevelObject::House { .. }
            | LevelObject::Pendulum { .. }
            | LevelObject::Seesaw { .. }
            // Its patrol axis is authored in world space, so a turned segment
            // would rotate the deck's footprint but not the direction it
            // travels. Turning it means turning `axis` too.
            | LevelObject::MovingPlatform { .. }
            | LevelObject::FerryFish { .. }
            | LevelObject::VoussoirArch { .. }
            | LevelObject::Temple { .. } => Fixed,
            LevelObject::Dropped(inner) => inner.orientability(),
        }
    }

    /// Rewrite this object's authored placement from segment-local coordinates
    /// into world coordinates: position, and orientation where the spawnable
    /// has one.
    ///
    /// An object with a meaningful horizontal axis carries a `yaw` in degrees,
    /// authored relative to its segment; placing the segment adds the segment's
    /// own yaw to it. An object without one — a sphere, a cube, a vertical post
    /// — is unaffected, correctly.
    ///
    /// **Not every direction-sensitive spawnable has been given a `yaw` yet.**
    /// [`Self::turns_with_its_segment`] is the authoritative list, and
    /// `level_check` warns when one that has not is placed in a rotated
    /// segment, so what is left reads as a known gap rather than as silence.
    pub fn place_in(&mut self, frame: &SegmentFrame) {
        let p3 = |t: &mut (f32, f32, f32)| {
            let w = frame.to_world(Point3::new(t.0, t.1, t.2));
            *t = (w.x, w.y, w.z);
        };
        let spot = |spot: &mut GroundSpot| *spot = spot.placed_in(frame);
        // The segment's own quarter turn, in the degrees the object fields use.
        let turn = frame.yaw_degrees();
        let dir = |t: &mut (f32, f32)| {
            // A quarter turn about +Y maps (x, z) to (z, -x).
            let v = frame.to_world(Point3::new(t.0, 0.0, t.1)) - frame.to_world(Point3::origin());
            *t = (v.x, v.z);
        };

        match self {
            LevelObject::Banana { pos, .. } => p3(pos),
            LevelObject::Barrel { pos } => p3(pos),
            LevelObject::BeachBall { pos } => p3(pos),
            LevelObject::Pearl { pos } => p3(pos),
            LevelObject::Pomegranate { pos, .. } => p3(pos),
            LevelObject::Apple { pos, .. } => p3(pos),
            LevelObject::Fruit { pos, .. } => p3(pos),
            LevelObject::GlazedOrb { pos, .. } => p3(pos),
            LevelObject::GlowingOrb { pos, .. } => p3(pos),
            LevelObject::Solid { pos, .. } => p3(pos),
            LevelObject::Scroll { pos, .. } => p3(pos),
            LevelObject::Brazier { pos, .. } => p3(pos),
            LevelObject::Box { pos, yaw, .. } => {
                p3(pos);
                *yaw += turn;
            }
            LevelObject::Plank { pos, yaw, .. } => {
                p3(pos);
                *yaw += turn;
            }
            LevelObject::IceBox { pos, yaw, .. } => {
                p3(pos);
                *yaw += turn;
            }
            LevelObject::MetalCube { pos, yaw, .. }
            | LevelObject::Jar { pos, yaw, .. }
            | LevelObject::OysterShell { pos, yaw, .. }
            | LevelObject::Timber { pos, yaw, .. }
            | LevelObject::FleshStone { pos, yaw, .. }
            | LevelObject::Coral { pos, yaw, .. }
            | LevelObject::ColumnDrum { pos, yaw, .. }
            | LevelObject::Wicker { pos, yaw, .. }
            | LevelObject::Ashlar { pos, yaw, .. } => {
                p3(pos);
                *yaw += turn;
            }
            LevelObject::IceWall { base, yaw, .. } => {
                p3(base);
                *yaw += turn;
            }
            LevelObject::GlassSheet { pos, yaw, .. } => {
                p3(pos);
                *yaw += turn;
            }
            LevelObject::FramedWindow { pos, yaw, .. } => {
                p3(pos);
                *yaw += turn;
            }
            LevelObject::Igloo { pos, yaw, .. } => {
                p3(pos);
                *yaw += turn;
            }
            LevelObject::Crate { pos, .. } => p3(pos),
            LevelObject::HeavyCrate { pos, .. } => p3(pos),
            LevelObject::Stack { base, yaw, .. } => {
                p3(base);
                *yaw += turn;
            }
            LevelObject::Tower { base, yaw, .. } => {
                p3(base);
                *yaw += turn;
            }
            LevelObject::BoxWall { base, yaw, .. } => {
                p3(base);
                *yaw += turn;
            }
            LevelObject::House { pos, .. } => p3(pos),
            LevelObject::Capsule { pos, .. } => p3(pos),
            LevelObject::Menhir { pos, .. } => spot(pos),
            LevelObject::Pump { pos, .. } => spot(pos),
            LevelObject::Fountain { pos, .. } => spot(pos),
            LevelObject::Outcrop { pos, yaw, .. } => {
                spot(pos);
                *yaw += turn;
            }
            LevelObject::Rock { pos, .. } => spot(pos),
            LevelObject::FencePost { pos, .. } => spot(pos),
            LevelObject::Shrub { pos, .. } => spot(pos),
            LevelObject::Tree { pos, .. } => spot(pos),
            LevelObject::Cypress { pos, .. } => spot(pos),
            LevelObject::Roller { pos, .. } => spot(pos),
            LevelObject::HeartCritter { pos, .. } => spot(pos),
            LevelObject::Fish { pos, .. } => spot(pos),
            LevelObject::Turtle { pos, .. } => spot(pos),
            LevelObject::Shieldback { pos, .. } => spot(pos),
            LevelObject::Peeper { pos, .. } => spot(pos),
            LevelObject::Stalker { pos } => spot(pos),
            LevelObject::EggWalker { pos } => spot(pos),
            LevelObject::FishWalker { pos } => spot(pos),
            LevelObject::BellCarrier { pos } => spot(pos),
            LevelObject::Piper { pos } => spot(pos),
            LevelObject::FlyingFish { pos, .. } => spot(pos),
            LevelObject::Mussel { pos } => spot(pos),
            LevelObject::Pendulum { pos, .. } => spot(pos),
            LevelObject::MovingPlatform { waypoints, .. }
            | LevelObject::FerryFish { waypoints, .. } => {
                for waypoint in waypoints.iter_mut() {
                    p3(waypoint);
                }
            }
            LevelObject::PlayWheel { pos, .. } => spot(pos),
            LevelObject::Seesaw { pos, .. } => spot(pos),
            LevelObject::Tetrahedron { pos, .. } => p3(pos),
            LevelObject::Octahedron { pos, .. } => p3(pos),
            LevelObject::Dodecahedron { pos, .. } => p3(pos),
            LevelObject::HexPrism { pos, .. } => p3(pos),
            LevelObject::HoneycombWall { base, yaw, .. } => {
                p3(base);
                *yaw += turn;
            }
            LevelObject::Icosahedron { pos, .. } => p3(pos),
            LevelObject::HoverSled { pos, yaw } => {
                p3(pos);
                *yaw += turn;
            }
            LevelObject::Trampoline { pos, yaw, .. } => {
                p3(pos);
                *yaw += turn;
            }
            LevelObject::Table { pos, yaw, .. } => {
                p3(pos);
                *yaw += turn;
            }
            LevelObject::Pyramid { base, .. } => p3(base),
            LevelObject::Dolos { pos, yaw, .. } => {
                p3(pos);
                *yaw += turn;
            }
            LevelObject::Domino {
                base, direction, ..
            } => {
                p3(base);
                // The row already carries its axis as a vector, so it needs
                // rotating rather than a yaw of its own.
                dir(direction);
            }
            LevelObject::VoussoirArch { base, .. } => p3(base),
            LevelObject::Jack { pos, .. } => p3(pos),
            LevelObject::Jenga { base, .. } => p3(base),
            LevelObject::PlankBridge { pos, yaw, .. } => {
                p3(pos);
                *yaw += turn;
            }
            LevelObject::Trilithon { pos, yaw, .. } => {
                p3(pos);
                *yaw += turn;
            }
            LevelObject::TurnedStone { pos, .. } => p3(pos),
            LevelObject::HornedGate { pos, yaw, .. }
            | LevelObject::Balance { pos, yaw, .. }
            | LevelObject::ArchimedesTomb { pos, yaw } => {
                p3(pos);
                *yaw += turn;
            }
            LevelObject::Temple { pos, .. } => p3(pos),
            LevelObject::Dropped(inner) => inner.place_in(frame),
        }
    }

    /// Whether the spawner drops this object onto what is below it rather
    /// than placing it where it is authored.
    pub fn is_dropped(&self) -> bool {
        matches!(self, LevelObject::Dropped(_))
    }

    /// Convert this level object into a boxed [`Spawnable`].
    ///
    /// This bridges the RON deserialization format (named-field enum variants)
    /// with the spawnable trait system. The allocation only happens at level
    /// load time, not per frame.
    pub fn to_spawnable(&self) -> Box<dyn Spawnable> {
        match self {
            LevelObject::OysterShell {
                pos,
                yaw,
                overturned,
            } => Box::new(OysterShellDef {
                pos: *pos,
                yaw: *yaw,
                overturned: *overturned,
            }),

            LevelObject::Jar {
                pos,
                kind,
                yaw,
                height,
                standing,
            } => Box::new(JarDef {
                pos: *pos,
                kind: *kind,
                yaw: *yaw,
                height: *height,
                standing: *standing,
            }),

            LevelObject::Banana {
                pos,
                length,
                thickness,
                curvature,
                ripeness,
                density,
                restitution,
                friction,
            } => Box::new(BananaDef {
                pos: *pos,
                length: *length,
                thickness: *thickness,
                curvature: *curvature,
                ripeness: *ripeness,
                density: *density,
                restitution: *restitution,
                friction: *friction,
            }),

            LevelObject::Barrel { pos } => Box::new(BarrelDef { pos: *pos }),

            LevelObject::BeachBall { pos } => Box::new(BeachBallDef { pos: *pos }),
            LevelObject::Pearl { pos } => Box::new(PearlDef { pos: *pos }),
            LevelObject::Apple { pos, kind, radius } => Box::new(AppleDef {
                pos: *pos,
                kind: *kind,
                radius: *radius,
            }),
            LevelObject::Pomegranate { pos, radius } => Box::new(PomegranateDef {
                pos: *pos,
                radius: *radius,
            }),

            LevelObject::Fruit {
                pos,
                kind,
                radius,
                holds,
            } => Box::new(FruitDef {
                pos: *pos,
                kind: *kind,
                radius: *radius,
                holds: *holds,
            }),

            LevelObject::GlazedOrb { pos, radius } => Box::new(GlazedOrbDef {
                pos: *pos,
                radius: *radius,
            }),

            LevelObject::GlowingOrb { pos, colour, glow } => Box::new(GlowingOrbDef {
                pos: *pos,
                colour: *colour,
                glow: *glow,
            }),

            LevelObject::Solid { pos, kind } => Box::new(PlatonicSolidDef {
                pos: *pos,
                kind: *kind,
            }),

            LevelObject::Scroll { pos, proposition } => Box::new(ScrollDef {
                pos: *pos,
                proposition: *proposition,
            }),

            LevelObject::Brazier { pos, radius } => Box::new(BrazierDef {
                pos: *pos,
                radius: *radius,
            }),

            LevelObject::Box {
                pos,
                half_extents,
                yaw,
                style,
                density,
                restitution,
                friction,
            } => Box::new(BoxDef {
                pos: *pos,
                half_extents: *half_extents,
                yaw: *yaw,
                style: *style,
                density: *density,
                restitution: *restitution,
                friction: *friction,
            }),

            LevelObject::Plank {
                pos,
                length,
                width,
                yaw,
            } => Box::new(PlankDef {
                pos: *pos,
                length: *length,
                width: *width,
                yaw: *yaw,
            }),

            LevelObject::Crate { pos, size } => Box::new(CrateDef {
                pos: *pos,
                size: *size,
            }),

            LevelObject::IceBox {
                pos,
                half_extents,
                yaw,
            } => Box::new(IceBoxDef {
                pos: *pos,
                half_extents: *half_extents,
                yaw: *yaw,
            }),

            LevelObject::MetalCube {
                pos,
                metal,
                size,
                yaw,
            } => Box::new(MetalCubeDef {
                pos: *pos,
                metal: *metal,
                size: *size,
                yaw: *yaw,
            }),

            LevelObject::Timber { pos, size, yaw } => Box::new(TimberDef {
                pos: *pos,
                size: *size,
                yaw: *yaw,
            }),

            LevelObject::Wicker { pos, size, yaw } => Box::new(WickerDef {
                pos: *pos,
                size: *size,
                yaw: *yaw,
            }),

            LevelObject::ColumnDrum {
                pos,
                radius,
                length,
                yaw,
                standing,
            } => Box::new(DrumDef {
                pos: *pos,
                radius: *radius,
                length: *length,
                yaw: *yaw,
                standing: *standing,
            }),

            LevelObject::Coral { pos, size, yaw } => Box::new(CoralDef {
                pos: *pos,
                size: *size,
                yaw: *yaw,
            }),

            LevelObject::FleshStone { pos, size, yaw } => Box::new(FleshStoneDef {
                pos: *pos,
                size: *size,
                yaw: *yaw,
            }),

            LevelObject::Ashlar {
                pos,
                size,
                yaw,
                mark,
            } => Box::new(AshlarDef {
                pos: *pos,
                size: *size,
                yaw: *yaw,
                mark: *mark,
            }),

            LevelObject::IceWall {
                base,
                brick_half_extents,
                columns,
                rows,
                yaw,
                stagger,
            } => Box::new(IceWallDef {
                base: *base,
                brick_half_extents: *brick_half_extents,
                columns: *columns,
                rows: *rows,
                yaw: *yaw,
                stagger: *stagger,
            }),

            LevelObject::GlassSheet {
                pos,
                size,
                thickness,
                yaw,
                lying,
                fixed,
                impact_threshold,
                blast_threshold,
                bearing,
                endurance,
            } => Box::new(GlassSheetDef {
                pos: *pos,
                size: *size,
                thickness: *thickness,
                yaw: *yaw,
                lying: *lying,
                fixed: *fixed,
                impact_threshold: *impact_threshold,
                blast_threshold: *blast_threshold,
                bearing: *bearing,
                endurance: *endurance,
            }),

            LevelObject::FramedWindow {
                pos,
                yaw,
                width,
                height,
                thickness,
                impact_threshold,
                blast_threshold,
                frame_grip,
            } => Box::new(FramedWindowDef {
                pos: *pos,
                yaw: *yaw,
                width: *width,
                height: *height,
                thickness: *thickness,
                impact_threshold: *impact_threshold,
                blast_threshold: *blast_threshold,
                frame_grip: *frame_grip,
            }),

            LevelObject::Igloo {
                pos,
                radius,
                wall_thickness,
                block_height,
                door_width,
                door_height,
                yaw,
                fracture_threshold,
            } => Box::new(IglooDef {
                pos: *pos,
                radius: *radius,
                wall_thickness: *wall_thickness,
                block_height: *block_height,
                door_width: *door_width,
                door_height: *door_height,
                yaw: *yaw,
                fracture_threshold: *fracture_threshold,
                // Not a level knob yet: one home for the value, in the
                // spawnable that owns it.
                cleave_threshold: IglooDef::default_cleave_threshold(),
            }),

            LevelObject::HeavyCrate { pos, size } => Box::new(HeavyCrateDef {
                pos: *pos,
                size: *size,
            }),

            LevelObject::Stack { base, items, yaw } => Box::new(StackDef {
                base: *base,
                yaw: *yaw,
                items: items
                    .iter()
                    .map(|item| match item {
                        StackItem::Crate { size } => StackItemDef::Crate { size: *size },
                        StackItem::HeavyCrate { size } => StackItemDef::HeavyCrate { size: *size },
                        StackItem::Plank { length, width } => StackItemDef::Plank {
                            length: *length,
                            width: *width,
                        },
                        StackItem::BeachBall => StackItemDef::BeachBall,
                        StackItem::Capsule {
                            half_height,
                            radius,
                        } => StackItemDef::Capsule {
                            half_height: *half_height,
                            radius: *radius,
                        },
                    })
                    .collect(),
            }),

            LevelObject::Tower {
                base,
                box_half_extents,
                count,
                yaw,
                density,
            } => Box::new(TowerDef {
                base: *base,
                box_half_extents: *box_half_extents,
                count: *count,
                yaw: *yaw,
                density: *density,
            }),

            LevelObject::BoxWall {
                base,
                box_half_extents,
                columns,
                rows,
                yaw,
                density,
                stagger,
            } => Box::new(BoxWallDef {
                base: *base,
                box_half_extents: *box_half_extents,
                columns: *columns,
                rows: *rows,
                yaw: *yaw,
                density: *density,
                stagger: *stagger,
            }),

            LevelObject::House { pos, half_extents } => Box::new(HouseDef {
                pos: *pos,
                half_extents: *half_extents,
            }),

            LevelObject::Capsule {
                pos,
                half_height,
                radius,
                density,
                restitution,
                friction,
            } => Box::new(CapsuleDef {
                pos: *pos,
                half_height: *half_height,
                radius: *radius,
                density: *density,
                restitution: *restitution,
                friction: *friction,
            }),

            LevelObject::Outcrop {
                pos,
                form,
                scale,
                yaw,
                seed,
                stone,
            } => Box::new(OutcropDef {
                pos: *pos,
                form: *form,
                scale: *scale,
                yaw: *yaw,
                seed: *seed,
                stone: *stone,
            }),
            LevelObject::Fountain {
                pos,
                scale,
                rate,
                jet_speed,
            } => Box::new(FountainDef {
                pos: *pos,
                scale: *scale,
                rate: *rate,
                jet_speed: *jet_speed,
            }),
            LevelObject::Pump {
                pos,
                radius,
                height,
                rate,
                jet_speed,
            } => Box::new(PumpDef {
                pos: *pos,
                radius: *radius,
                height: *height,
                rate: *rate,
                jet_speed: *jet_speed,
            }),
            LevelObject::Menhir {
                pos,
                half_height,
                bottom_radius,
                top_radius,
                density,
            } => Box::new(MenhirDef {
                pos: *pos,
                half_height: *half_height,
                bottom_radius: *bottom_radius,
                top_radius: *top_radius,
                density: *density,
            }),

            LevelObject::Rock {
                pos,
                size,
                seed,
                bury,
                density,
            } => Box::new(RockDef {
                pos: *pos,
                size: *size,
                seed: *seed,
                bury: *bury,
                density: *density,
            }),

            LevelObject::Shrub {
                pos,
                radius,
                loose,
                height,
            } => Box::new(ShrubDef {
                pos: *pos,
                radius: *radius,
                loose: *loose,
                height: *height,
            }),

            LevelObject::Tree {
                pos,
                height,
                crown_radius,
                crowns,
            } => Box::new(TreeDef {
                pos: *pos,
                height: *height,
                crown_radius: *crown_radius,
                crowns: *crowns,
            }),

            LevelObject::Cypress {
                pos,
                height,
                radius,
            } => Box::new(CypressDef {
                pos: *pos,
                height: *height,
                radius: *radius,
            }),

            LevelObject::FencePost {
                pos,
                half_height,
                radius,
                density,
            } => Box::new(FencePostDef {
                pos: *pos,
                half_height: *half_height,
                radius: *radius,
                density: *density,
            }),

            LevelObject::Roller {
                pos,
                radius,
                speed,
                spin_up_time,
                sight_range,
            } => Box::new(RollerDef {
                pos: *pos,
                radius: *radius,
                speed: *speed,
                spin_up_time: *spin_up_time,
                sight_range: *sight_range,
            }),

            LevelObject::Fish { pos, flee_range } => Box::new(FishDef {
                pos: *pos,
                flee_range: *flee_range,
            }),

            LevelObject::Turtle { pos, flee_range } => Box::new(TurtleDef {
                pos: *pos,
                flee_range: *flee_range,
            }),

            LevelObject::Shieldback { pos, flee_range } => Box::new(ShieldbackDef {
                pos: *pos,
                flee_range: *flee_range,
            }),

            LevelObject::HeartCritter {
                pos,
                speed,
                flee_range,
                reward,
            } => Box::new(HeartCritterDef {
                pos: *pos,
                speed: *speed,
                flee_range: *flee_range,
                reward: *reward,
            }),

            LevelObject::Stalker { pos } => Box::new(StalkerDef { pos: *pos }),
            LevelObject::EggWalker { pos } => Box::new(EggWalkerDef { pos: *pos }),
            LevelObject::FishWalker { pos } => Box::new(FishWalkerDef { pos: *pos }),
            LevelObject::BellCarrier { pos } => Box::new(BellCarrierDef { pos: *pos }),
            LevelObject::Piper { pos } => Box::new(PiperDef { pos: *pos }),
            LevelObject::FlyingFish { pos, territory } => Box::new(FlyingFishDef {
                pos: *pos,
                territory: *territory,
            }),
            LevelObject::Mussel { pos } => Box::new(MusselDef { pos: *pos }),
            LevelObject::Peeper {
                pos,
                speed,
                sight_range,
                peck_damage,
            } => Box::new(PeeperDef {
                pos: *pos,
                speed: *speed,
                sight_range: *sight_range,
                peck_damage: *peck_damage,
            }),

            LevelObject::Pendulum {
                pos,
                frame_height,
                arm_length,
                rope_length,
                ball_radius,
                ball_density,
            } => Box::new(PendulumDef {
                pos: *pos,
                frame_height: *frame_height,
                arm_length: *arm_length,
                rope_length: *rope_length,
                ball_radius: *ball_radius,
                ball_density: *ball_density,
            }),

            LevelObject::MovingPlatform {
                waypoints,
                looping,
                half_extents,
                speed,
                spin_up,
                density,
                suspension,
                carries,
                look,
            } => Box::new(MovingPlatformDef {
                waypoints: waypoints.clone(),
                looping: *looping,
                half_extents: *half_extents,
                speed: *speed,
                spin_up: *spin_up,
                density: *density,
                suspension: *suspension,
                carries: *carries,
                look: *look,
            }),

            LevelObject::FerryFish {
                waypoints,
                looping,
                speed,
                spin_up,
                suspension,
            } => Box::new(FerryFishDef {
                waypoints: waypoints.clone(),
                looping: *looping,
                speed: *speed,
                spin_up: *spin_up,
                suspension: *suspension,
            }),

            LevelObject::PlayWheel {
                pos,
                radius,
                thickness,
                density,
                hub_height,
            } => Box::new(PlayWheelDef {
                pos: *pos,
                radius: *radius,
                thickness: *thickness,
                density: *density,
                hub_height: *hub_height,
            }),

            LevelObject::Seesaw {
                pos,
                beam_half_length,
                beam_half_width,
                beam_half_thickness,
                fulcrum_height,
                density,
            } => Box::new(SeesawDef {
                pos: *pos,
                beam_half_length: *beam_half_length,
                beam_half_width: *beam_half_width,
                beam_half_thickness: *beam_half_thickness,
                fulcrum_height: *fulcrum_height,
                density: *density,
            }),

            LevelObject::Tetrahedron {
                pos,
                size,
                density,
                restitution,
                friction,
            } => Box::new(TetrahedronDef {
                pos: *pos,
                size: *size,
                density: *density,
                restitution: *restitution,
                friction: *friction,
            }),

            LevelObject::Octahedron {
                pos,
                size,
                density,
                restitution,
                friction,
            } => Box::new(OctahedronDef {
                pos: *pos,
                size: *size,
                density: *density,
                restitution: *restitution,
                friction: *friction,
            }),

            LevelObject::Dodecahedron {
                pos,
                size,
                density,
                restitution,
                friction,
            } => Box::new(DodecahedronDef {
                pos: *pos,
                size: *size,
                density: *density,
                restitution: *restitution,
                friction: *friction,
            }),

            LevelObject::HexPrism {
                pos,
                radius,
                half_height,
                density,
                restitution,
                friction,
            } => Box::new(HexPrismDef {
                pos: *pos,
                radius: *radius,
                half_height: *half_height,
                density: *density,
                restitution: *restitution,
                friction: *friction,
            }),

            LevelObject::HoneycombWall {
                base,
                yaw,
                columns,
                rows,
                radius,
                half_height,
                density,
            } => Box::new(HoneycombWallDef {
                base: *base,
                yaw: *yaw,
                columns: *columns,
                rows: *rows,
                radius: *radius,
                half_height: *half_height,
                density: *density,
            }),

            LevelObject::Icosahedron {
                pos,
                size,
                density,
                restitution,
                friction,
            } => Box::new(IcosahedronDef {
                pos: *pos,
                size: *size,
                density: *density,
                restitution: *restitution,
                friction: *friction,
            }),

            LevelObject::HoverSled { pos, yaw } => Box::new(HoverSledDef {
                pos: *pos,
                yaw: *yaw,
            }),

            LevelObject::Trampoline { pos, yaw, radius } => Box::new(TrampolineDef {
                pos: *pos,
                yaw: *yaw,
                radius: *radius,
            }),

            LevelObject::Table {
                pos,
                yaw,
                top_half_extents,
                leg_half_extents,
                density,
                restitution,
                friction,
            } => Box::new(TableDef {
                pos: *pos,
                yaw: *yaw,
                top_half_extents: *top_half_extents,
                leg_half_extents: *leg_half_extents,
                density: *density,
                restitution: *restitution,
                friction: *friction,
            }),

            LevelObject::Pyramid {
                base,
                block_half_extents,
                base_width,
                density,
            } => Box::new(PyramidDef {
                base: *base,
                block_half_extents: *block_half_extents,
                base_width: *base_width,
                density: *density,
            }),

            LevelObject::Dolos {
                pos,
                yaw,
                shank_length,
                fluke_length,
                thickness,
                density,
                restitution,
                friction,
            } => Box::new(DolosDef {
                pos: *pos,
                yaw: *yaw,
                shank_length: *shank_length,
                fluke_length: *fluke_length,
                thickness: *thickness,
                density: *density,
                restitution: *restitution,
                friction: *friction,
            }),

            LevelObject::Domino {
                base,
                direction,
                count,
                spacing,
                half_extents,
                density,
            } => Box::new(DominoDef {
                base: *base,
                direction: *direction,
                count: *count,
                spacing: *spacing,
                half_extents: *half_extents,
                density: *density,
            }),

            LevelObject::VoussoirArch {
                base,
                inner_radius,
                thickness,
                depth,
                num_voussoirs,
                abutment_height,
                density,
                friction,
            } => Box::new(VoussoirArchDef {
                base: *base,
                inner_radius: *inner_radius,
                thickness: *thickness,
                depth: *depth,
                num_voussoirs: *num_voussoirs,
                abutment_height: *abutment_height,
                density: *density,
                friction: *friction,
            }),

            LevelObject::Jack {
                pos,
                length,
                thickness,
                density,
                restitution,
                friction,
            } => Box::new(JackDef {
                pos: *pos,
                length: *length,
                thickness: *thickness,
                density: *density,
                restitution: *restitution,
                friction: *friction,
            }),

            LevelObject::Jenga {
                base,
                layers,
                block_half_length,
                density,
                friction,
            } => Box::new(JengaDef {
                base: *base,
                layers: *layers,
                block_half_length: *block_half_length,
                density: *density,
                friction: *friction,
            }),

            LevelObject::PlankBridge {
                pos,
                length,
                beam_spacing,
                plank_count,
                beam_half_extents,
                plank_half_extents,
                density,
                yaw,
                fracture_threshold,
                contact_threshold,
            } => Box::new(PlankBridgeDef {
                pos: *pos,
                length: *length,
                beam_spacing: *beam_spacing,
                plank_count: *plank_count,
                beam_half_extents: *beam_half_extents,
                plank_half_extents: *plank_half_extents,
                density: *density,
                yaw: *yaw,
                fracture_threshold: *fracture_threshold,
                contact_threshold: *contact_threshold,
            }),

            LevelObject::Trilithon {
                pos,
                yaw,
                upright_half_height,
                upright_half_width,
                upright_half_depth,
                gap,
                lintel_half_thickness,
                lintel_overhang,
                density,
            } => Box::new(TrilithonDef {
                pos: *pos,
                yaw: *yaw,
                upright_half_height: *upright_half_height,
                upright_half_width: *upright_half_width,
                upright_half_depth: *upright_half_depth,
                gap: *gap,
                lintel_half_thickness: *lintel_half_thickness,
                lintel_overhang: *lintel_overhang,
                density: *density,
            }),

            LevelObject::HornedGate { pos, yaw, size } => Box::new(HornedGateDef {
                pos: *pos,
                yaw: *yaw,
                size: *size,
            }),
            LevelObject::Balance { pos, yaw, lean } => Box::new(BalanceDef {
                pos: *pos,
                yaw: *yaw,
                lean: *lean,
            }),
            LevelObject::TurnedStone { pos, solid, radius } => Box::new(TurnedStoneDef {
                pos: *pos,
                solid: *solid,
                radius: *radius,
            }),
            LevelObject::ArchimedesTomb { pos, yaw } => Box::new(ArchimedesTombDef {
                pos: *pos,
                yaw: *yaw,
            }),
            LevelObject::Temple {
                pos,
                column_height,
                front_columns,
                side_columns,
            } => Box::new(TempleDef {
                pos: *pos,
                column_height: *column_height,
                front_columns: *front_columns,
                side_columns: *side_columns,
            }),
            LevelObject::Dropped(inner) => inner.to_spawnable(),
        }
    }
}

/// Items that can appear inside a `Stack`.
#[derive(Deserialize)]
pub enum StackItem {
    Crate { size: f32 },
    HeavyCrate { size: f32 },
    Plank { length: f32, width: f32 },
    BeachBall,
    Capsule { half_height: f32, radius: f32 },
}

/// Level-authored water placement data. Every field is optional; missing
/// ones take [`WaterConfig::default`]'s values.
#[derive(Deserialize, Clone)]
#[serde(default, deny_unknown_fields)]
pub struct WaterConfig {
    /// The sea beyond the map's open edges. Without one, every edge of the
    /// map drains into the void.
    pub ocean: Option<OceanConfig>,

    /// Individual water bodies placed in the level.
    pub bodies: Vec<WaterBody>,

    /// How the level opens.
    pub settle: Settle,
}

impl Default for WaterConfig {
    fn default() -> Self {
        Self {
            ocean: None,
            bodies: Vec::new(),
            settle: Settle::default(),
        }
    }
}

/// The sea: a fixed level beyond the map's open edges, flooding every span
/// below it that the edges reach (§12).
#[derive(Deserialize, Clone, Debug, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct OceanConfig {
    /// Sea level, world y.
    pub level: f32,
    /// The edges of the map that open onto the sea. Left out, all four do:
    /// an island. The rest are closed, and drain into the void.
    #[serde(default = "MapEdge::all")]
    pub open_edges: Vec<MapEdge>,
    /// Height of the swell at sea, m.
    #[serde(default = "OceanConfig::default_swell")]
    pub swell: f32,
}

impl OceanConfig {
    fn default_swell() -> f32 {
        0.25
    }
}

/// One edge of the map, by the direction it faces.
#[derive(Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
pub enum MapEdge {
    /// −x.
    West,
    /// +x.
    East,
    /// −z.
    South,
    /// +z.
    North,
}

impl MapEdge {
    pub fn all() -> Vec<MapEdge> {
        vec![MapEdge::West, MapEdge::East, MapEdge::South, MapEdge::North]
    }
}

/// How a level's water starts.
#[derive(Deserialize, Default, Debug, Clone, Copy, PartialEq, Eq)]
pub enum Settle {
    /// At rest: run until the water stops changing (within a limit), so
    /// channels run full and every fed lake stands where what flows in
    /// equals what flows out.
    #[default]
    Steady,
    /// Exactly as authored, and left to settle in play.
    AsAuthored,
}

/// A discrete body of water placed at level load time.
#[derive(Deserialize, Clone)]
pub enum WaterBody {
    /// Still water standing at `surface_level` over the basin holding `seed`:
    /// everything connected to it below that level.
    Pool {
        /// Seed point (x, z) — must be inside a terrain depression.
        seed: (f32, f32),
        /// Target water surface height (world Y). Still water stands no higher
        /// than its rim. A pool a spring feeds stands a head over its rim, so
        /// that as much runs out as runs in: give it the level `level_check`
        /// says it comes to rest at, or it opens there wrongly and drains or
        /// fills in play. Below its rim, the head is guessed.
        surface_level: f32,
    },
    /// Water issuing from a point, as from a cliff face, and falling from
    /// there. Blasting the rock around it moves where it lands, never where
    /// it comes from.
    Spring {
        /// Where the water comes out. A point just inside rock is moved out
        /// along `direction` to the nearest air.
        position: (f32, f32, f32),
        /// Launch velocity, m/s: its length is the speed the water leaves at.
        direction: (f32, f32, f32),
        /// m³/s, forever.
        discharge: f32,
    },
    /// Water falling from a point in the sky with no launch speed.
    SkySource {
        position: (f32, f32, f32),
        /// m³/s, forever.
        discharge: f32,
    },
    /// A box that swallows water: every span whose floor lies inside it
    /// drains away, as at an open edge of the world.
    Sink {
        min: (f32, f32, f32),
        max: (f32, f32, f32),
    },
}

#[cfg(test)]
mod tests {
    use crate::app::spawnables::MovingPlatformDef;
    use crate::platform::{DeckSuspension, SeekMotion};

    /// A dial is only a dial if it survives the trip from the level file to
    /// the component. `spin_up` reaches `MovingPlatformDef` but is consumed by
    /// `spawn`, which needs a world; parsing is the half that can be checked
    /// here, and it is the half that silently drops an unknown field.
    #[test]
    fn a_platform_carries_its_authored_motion_out_of_the_level_file() {
        let authored: LevelObject = ron::from_str(
            "MovingPlatform(waypoints: [(0.0, 1.0, 0.0), (8.0, 1.0, 0.0)], \
             speed: 4.0, spin_up: 1.5, density: 500.0, half_extents: (3.0, 0.5, 1.0), \
             suspension: (tilt_degrees: 6.0, damping: 0.2), carries: Some(Cube), look: Thistle)",
        )
        .expect("MovingPlatform should parse");

        let LevelObject::MovingPlatform {
            waypoints,
            speed,
            spin_up,
            density,
            half_extents,
            suspension,
            looping,
            carries,
            look,
        } = authored
        else {
            panic!("parsed as the wrong object");
        };
        assert_eq!(waypoints.len(), 2);
        assert_eq!(speed, 4.0);
        assert_eq!(spin_up, 1.5);
        assert_eq!(density, 500.0);
        assert_eq!(half_extents, (3.0, 0.5, 1.0));
        assert_eq!(looping, RouteLoop::Shuttle);
        assert_eq!(suspension.tilt_degrees, 6.0);
        assert_eq!(suspension.damping, 0.2);
        assert_eq!(carries, Some(PlatonicSolid::Cube));
        assert_eq!(look, DeckLook::Thistle);
    }

    /// Omitting the motion falls back to `SeekMotion`'s defaults, not to a
    /// second copy of them.
    ///
    /// Two sources of truth for one default is worse than a wrong default: the
    /// copy that looks authoritative is the one a reader edits, and editing it
    /// changes nothing the game spawns.
    #[test]
    fn an_unauthored_platform_falls_back_to_the_motion_model_defaults() {
        let authored: LevelObject =
            ron::from_str("MovingPlatform(waypoints: [(0.0, 1.0, 0.0), (8.0, 1.0, 0.0)])")
                .expect("MovingPlatform should parse");

        let LevelObject::MovingPlatform {
            speed,
            spin_up,
            density,
            half_extents,
            suspension,
            carries,
            look,
            ..
        } = authored
        else {
            panic!("parsed as the wrong object");
        };
        assert_eq!(density, MovingPlatformDef::default_density());
        assert_eq!(half_extents, MovingPlatformDef::default_half_extents());
        let motion = SeekMotion::default();
        assert_eq!(spin_up, motion.tau);
        assert_eq!(speed, motion.speed);
        assert_eq!(MovingPlatformDef::default_spin_up(), motion.tau);
        assert_eq!(MovingPlatformDef::default_speed(), motion.speed);
        assert_eq!(suspension, DeckSuspension::PLATFORM_DECK);
        assert_eq!(carries, None);
        assert_eq!(look, DeckLook::Striped);
    }

    use super::*;

    #[test]
    fn water_config_serde_defaults_apply_when_fields_are_omitted() {
        let config: WaterConfig = ron::from_str("(bodies: [])").expect("WaterConfig should parse");

        assert_eq!(config.ocean, None);
        assert!(config.bodies.is_empty());
        assert_eq!(config.settle, Settle::Steady);
    }

    #[test]
    fn water_config_default_matches_serde_defaults() {
        let config = WaterConfig::default();

        assert_eq!(config.ocean, None);
        assert!(config.bodies.is_empty());
    }

    #[test]
    fn an_ocean_opens_on_every_edge_unless_told() {
        let island: OceanConfig = ron::from_str("(level: 0.0)").unwrap();
        assert_eq!(island.open_edges, MapEdge::all());
        let coast: OceanConfig = ron::from_str("(level: 1.5, open_edges: [South])").unwrap();
        assert_eq!(coast.open_edges, vec![MapEdge::South]);
    }

    #[test]
    fn water_config_rejects_runtime_tuning_fields() {
        let parse_result: Result<WaterConfig, _> = ron::from_str("(wave_damping: 2.0, bodies: [])");

        assert!(
            parse_result.is_err(),
            "WaterConfig should reject runtime tuning fields from level data"
        );
    }
}

#[cfg(test)]
mod orientation_tests {
    use super::*;
    use crate::terrain::SegmentFrame;

    /// An object with a meaningful axis must turn with its segment, not merely
    /// move with it. A wall drawn along a segment's `+X` that keeps facing
    /// world `+X` after a quarter turn is the exact trap this closes.
    #[test]
    fn an_oriented_object_turns_with_a_yaw_90_segment() {
        let frame = SegmentFrame::new(Point3::new(100.0, 0.0, 0.0), 1);

        let mut wall = LevelObject::BoxWall {
            base: (10.0, 0.0, 4.0),
            box_half_extents: (0.5, 0.5, 0.25),
            columns: 6,
            rows: 3,
            yaw: 0.0,
            density: 50.0,
            stagger: false,
        };
        wall.place_in(&frame);

        let LevelObject::BoxWall { base, yaw, .. } = wall else {
            unreachable!()
        };
        // A quarter turn maps local +X onto world −Z.
        let expected = frame.to_world(Point3::new(10.0, 0.0, 4.0));
        assert!(
            (Point3::new(base.0, base.1, base.2) - expected).norm() < 1e-4,
            "base moved to {base:?}, expected {expected:?}"
        );
        assert!((yaw - 90.0).abs() < 1e-4, "yaw is {yaw}, expected 90");
    }

    /// A yaw-invariant object gets no phantom rotation and no warning.
    #[test]
    fn a_symmetric_object_needs_no_orientation() {
        let ball = LevelObject::BeachBall {
            pos: (1.0, 2.0, 3.0),
        };
        assert_eq!(ball.orientability(), Orientable::Symmetric);
    }

    /// A domino row carries its axis as a vector, so the vector is what has to
    /// turn — there is no yaw field to add to.
    #[test]
    fn a_domino_rows_direction_is_rotated() {
        let mut row = LevelObject::Domino {
            base: (0.0, 0.0, 0.0),
            direction: (1.0, 0.0),
            count: 5,
            spacing: 0.4,
            half_extents: (0.05, 0.3, 0.15),
            density: 50.0,
        };
        row.place_in(&SegmentFrame::new(Point3::origin(), 1));
        let LevelObject::Domino { direction, .. } = row else {
            unreachable!()
        };
        assert!(
            (direction.0).abs() < 1e-5 && (direction.1 + 1.0).abs() < 1e-5,
            "direction turned to {direction:?}, expected (0, -1)"
        );
    }

    /// The audit has to cover every variant: a new spawnable must be classified
    /// rather than silently defaulting to "fine".
    #[test]
    fn every_object_kind_is_classified() {
        // `orientability` is an exhaustive match, so this is really a check
        // that the three classes are all populated and none is empty by
        // accident.
        let kinds = [
            LevelObject::BeachBall {
                pos: (0.0, 0.0, 0.0),
            }
            .orientability(),
            LevelObject::Plank {
                pos: (0.0, 0.0, 0.0),
                length: 1.0,
                width: 1.0,
                yaw: 0.0,
            }
            .orientability(),
            LevelObject::Temple {
                pos: (0.0, 0.0, 0.0),
                column_height: 1.0,
                front_columns: 4,
                side_columns: 6,
            }
            .orientability(),
        ];
        assert_eq!(
            kinds,
            [Orientable::Symmetric, Orientable::Turns, Orientable::Fixed]
        );
    }
}

#[cfg(test)]
mod objective_tests {
    use super::*;

    #[test]
    fn a_solid_parses_with_its_position_and_kind() {
        let object: LevelObject = ron::from_str("Solid(pos: (1.0, 2.0, 3.0), kind: Dodecahedron)")
            .expect("Solid should parse");

        let LevelObject::Solid { pos, kind } = object else {
            panic!("expected a Solid");
        };
        assert_eq!(pos, (1.0, 2.0, 3.0));
        assert_eq!(kind, PlatonicSolid::Dodecahedron);
    }

    #[test]
    fn a_scroll_parses_with_its_position_and_proposition() {
        let object: LevelObject =
            ron::from_str("Scroll(pos: (1.0, 2.0, 3.0), proposition: Pythagoras)")
                .expect("Scroll should parse");

        let LevelObject::Scroll { pos, proposition } = object else {
            panic!("expected a Scroll");
        };
        assert_eq!(pos, (1.0, 2.0, 3.0));
        assert_eq!(proposition, Proposition::Pythagoras);
    }

    #[test]
    fn a_brazier_falls_back_to_its_default_radius() {
        let object: LevelObject =
            ron::from_str("Brazier(pos: (4.0, 0.5, -2.0))").expect("Brazier should parse");

        let LevelObject::Brazier { pos, radius } = object else {
            panic!("expected a Brazier");
        };
        assert_eq!(pos, (4.0, 0.5, -2.0));
        assert_eq!(radius, BrazierDef::default_radius());
    }

    /// Both are yaw-invariant: a quarter turn of their segment changes nothing
    /// about how they look or where they are reached from.
    #[test]
    fn the_objective_objects_are_symmetric() {
        let solid = LevelObject::Solid {
            pos: (0.0, 0.0, 0.0),
            kind: PlatonicSolid::Cube,
        };
        let brazier = LevelObject::Brazier {
            pos: (0.0, 0.0, 0.0),
            radius: 2.0,
        };

        assert_eq!(solid.orientability(), Orientable::Symmetric);
        assert_eq!(brazier.orientability(), Orientable::Symmetric);
    }

    /// A brazier moves with its segment like anything else.
    #[test]
    fn a_brazier_is_lifted_into_world_coordinates() {
        let frame = SegmentFrame::new(Point3::new(50.0, 0.0, -10.0), 0);
        let mut brazier = LevelObject::Brazier {
            pos: (2.0, 1.0, 3.0),
            radius: 2.0,
        };
        brazier.place_in(&frame);

        let LevelObject::Brazier { pos, .. } = brazier else {
            unreachable!()
        };
        let expected = frame.to_world(Point3::new(2.0, 1.0, 3.0));
        assert!((Point3::new(pos.0, pos.1, pos.2) - expected).norm() < 1e-4);
    }
}
