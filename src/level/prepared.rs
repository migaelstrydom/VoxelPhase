//! What is made of a level before its objects are spawned: what they are drawn
//! in, stand on and float in, and, beside all that, the looks they will have.
//!
//! ```text
//!   Level ─┬─▶ materials (their textures painted) ─▶ terrain ─▶ water ─┬─▶ PreparedLevel
//!          └─▶ looks sculpted, on threads of their own ─▶ their caches ┘
//! ```
//!
//! Sculpting asks for nothing but the level, so it runs beside the rest, all of
//! which shares its own work out over the cores too.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::thread;
use std::time::Instant;

use rustc_hash::FxHashMap;

use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::baked::BakedTally;
use crate::core::error::{EngineError, EngineResult};
use crate::distant_mountains::distant_mountain_material;
use crate::level::data::{Level, LevelObject};
use crate::level::placement::{local_frame, PlacementError};
use crate::meadow::meadow_material;
use crate::rendering::material::{MaterialId, MaterialManagerBuilder};
use crate::rendering::pattern::TextureCache;
use crate::resources::textures::TextureManager;
use crate::sculpture::SculptTally;
use crate::terrain::{generate_terrain, Anchor, ChunkGrid, MossPlan, Segment, TerrainWorld};
use crate::water::WaterWorld;

/// A level ready for its objects to be spawned into.
pub struct PreparedLevel {
    /// What its objects are drawn in.
    pub materials: LevelMaterials,
    pub terrain: TerrainWorld,
    /// If it has any.
    pub water: Option<WaterWorld>,
}

impl PreparedLevel {
    /// Makes all of `level` but its objects, registering its materials with
    /// `material_builder`, and sculpts its objects' looks meanwhile
    /// ([`sculpt_looks`]).
    pub fn prepare(
        level: &Level,
        texture_manager: &TextureManager,
        material_builder: &mut MaterialManagerBuilder,
    ) -> EngineResult<Self> {
        let baked = BakedTally::now();
        let prepared = thread::scope(|scope| {
            scope.spawn(|| sculpt_looks(level));
            let materials = create_materials(level, texture_manager, material_builder)?;
            let terrain = create_terrain(level, texture_manager)?;
            let water = create_level_water(level, &terrain);
            Ok(Self {
                materials,
                terrain,
                water,
            })
        });
        BakedTally::now().since(baked).log_made();
        prepared
    }
}

/// Pre-created materials for all objects in a level.
///
/// Each inner `Vec` corresponds to one `LevelObject`, in order.
pub struct LevelMaterials {
    /// One material set per object, indexed by object position in the level.
    pub per_object: Vec<Vec<MaterialId>>,
    /// What the level's meadow is drawn in, if it has one.
    pub meadow: Option<MaterialId>,
    /// What its distant mountains are drawn in, if it has any.
    pub distant_mountains: Option<MaterialId>,
    /// What its kraken is drawn in: none if it has no sea.
    pub kraken: Vec<MaterialId>,
}

/// Registers every material the level needs, painting its textures.
fn create_materials(
    level: &Level,
    texture_manager: &TextureManager,
    material_builder: &mut MaterialManagerBuilder,
) -> EngineResult<LevelMaterials> {
    // One cache for the whole level, so objects that ask for the same surface
    // get the same texture rather than each baking their own.
    let mut textures_cache = TextureCache::new();
    let mut palettes = FxHashMap::default();
    let mut ctx = MaterialCtx {
        textures: texture_manager,
        materials: material_builder,
        textures_cache: &mut textures_cache,
        palettes: &mut palettes,
    };

    let mut per_object = Vec::with_capacity(level.object_count());
    for (_, obj) in level.objects() {
        let spawnable = obj.to_spawnable();
        let mats = spawnable.create_materials(&mut ctx)?;
        per_object.push(mats);
    }

    let meadow = level
        .meadow
        .map(|_| ctx.materials.register(meadow_material()));
    let distant_mountains = (!level.distant_mountains.is_empty())
        .then(|| ctx.materials.register(distant_mountain_material()));

    let kraken = level.kraken().create_materials(&mut ctx)?;

    let (baked, shared) = textures_cache.stats();
    log::info!("level textures: {baked} baked, {shared} shared from the cache");

    Ok(LevelMaterials {
        per_object,
        meadow,
        distant_mountains,
        kraken,
    })
}

/// Generate every segment's terrain and place it at its resolved frame.
///
/// Generation is entirely segment-local — the frame is only ever applied to
/// query results — so the same segment definition produces identical geometry
/// wherever it is placed.
///
/// `level` must have been through [`load_level`], which fills in `frames`.
///
/// [`load_level`]: crate::level::load_level
pub fn build_segments(level: &Level) -> Result<Vec<Segment>, PlacementError> {
    let mut segments = Vec::with_capacity(level.segments.len());

    for (index, def) in level.segments.iter().enumerate() {
        let bounds = def.terrain.bounds.to_aabb();
        let mut grid = ChunkGrid::new(def.terrain.voxel_size);
        generate_terrain(&mut grid, &def.terrain, &bounds);
        grid.grow_moss(MossPlan::new(def.moss.clone()));

        let anchors = def
            .anchors
            .iter()
            .map(|a| Ok(Anchor::new(a.name.clone(), local_frame(&def.name, a)?)))
            .collect::<Result<Vec<_>, PlacementError>>()?;

        segments.push(Segment::new(
            def.name.clone(),
            level.frame(index),
            grid,
            anchors,
        ));
    }

    Ok(segments)
}

/// Build the level's `TerrainWorld`: every segment generated, placed and meshed.
fn create_terrain(level: &Level, texture_manager: &TextureManager) -> EngineResult<TerrainWorld> {
    log::info!(
        "Generating terrain for '{}' ({} segments)...",
        level.name,
        level.segments.len()
    );

    let segments = build_segments(level)
        .map_err(|e| EngineError::InvalidState(format!("level placement failed: {e}")))?;

    let terrain = TerrainWorld::from_segments(segments, texture_manager)?;
    log::info!(
        "Terrain generated: {} triangles in {} mesh leaves",
        terrain.triangle_count(),
        terrain.leaf_count()
    );

    Ok(terrain)
}

/// A level's water, placed over its terrain, if the level has any.
///
/// Pools that cannot be placed are logged and skipped; `level_check` reports
/// them, and any pool authored above where it spills.
pub fn create_level_water(level: &Level, terrain: &TerrainWorld) -> Option<WaterWorld> {
    let config = level.water.as_ref()?;
    let water = WaterWorld::from_config(config, terrain);
    let (settled, took) = water.opened();
    log::info!(
        "Water placed: {:.0} m³, settled {:.0} s in {:.2} s",
        water.volume(),
        settled.seconds,
        took.as_secs_f64()
    );
    Some(water)
}

/// Sculpts the looks of the level's objects into the caches they are spawned
/// from, several at once. Not those that depend on the ground an object stands
/// on (a rock's, a menhir's), which are sculpted as it spawns.
///
/// On plain threads, not rayon's: a sculpture waited on by one thread while
/// another makes it must not be asked for again by the one making it, and a
/// rayon worker waiting inside a sculpt may take up another object's.
pub fn sculpt_looks(level: &Level) {
    let start = Instant::now();
    let before = SculptTally::now();
    let objects: Vec<&LevelObject> = level.objects().map(|(_, object)| object).collect();
    let next = AtomicUsize::new(0);
    let threads = sculpting_threads().min(objects.len());
    thread::scope(|scope| {
        for _ in 0..threads {
            scope.spawn(|| {
                while let Some(object) = objects.get(next.fetch_add(1, Ordering::Relaxed)) {
                    object.to_spawnable().sculpt_looks();
                }
            });
        }
        scope.spawn(|| level.kraken().sculpt_looks());
    });
    let sculpted = SculptTally::now().since(before);
    log::info!(
        "Looks sculpted: {} in {:.2} s on {threads} threads ({:.2} s of sculpting)",
        sculpted.sculpted,
        start.elapsed().as_secs_f64(),
        sculpted.took.as_secs_f64()
    );
}

/// How many threads to sculpt on: three quarters of the cores.
///
/// Sculptures share much of their work out over rayon's threads, so these fill
/// the cores between them. One for every core gains 2 to 3% when nothing else
/// is running, and nothing beside the rest of a level's preparing.
fn sculpting_threads() -> usize {
    let cores = thread::available_parallelism().map_or(1, usize::from);
    (cores * 3 / 4).max(1)
}
