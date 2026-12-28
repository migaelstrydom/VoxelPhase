//! Core trait and context types for the spawnable object library.

use rustc_hash::FxHashMap;
use specs::{Entity, World};

use crate::core::error::EngineResult;
use crate::rendering::carving::Carving;
use crate::rendering::material::{Material, MaterialId, MaterialManagerBuilder};
use crate::rendering::pattern::{Pattern, Spread, TextureCache};
use crate::rendering::substance::Substance;
use crate::resources::textures::TextureManager;

/// Resources available during the material-creation phase.
///
/// Passed to [`Spawnable::create_materials`] so that each spawnable can
/// register its materials without needing to know about the full init flow.
pub struct MaterialCtx<'a> {
    pub textures: &'a TextureManager,
    pub materials: &'a mut MaterialManagerBuilder,

    /// Baked pattern textures, shared across every object in the level load.
    ///
    /// Lives here rather than per spawnable because the sharing that matters is
    /// *between* objects: a level's twenty menhirs asked for the same stone
    /// twenty times, and nothing was in a position to notice.
    pub textures_cache: &'a mut TextureCache,

    /// Sets of materials shared by every object in the level load that asks
    /// for them by the same name.
    ///
    /// A model's primitives name their materials, so two objects can share
    /// one model, uploaded once, only if they share its materials too: a
    /// clutch of creatures of one kind is one model drawn several times.
    pub palettes: &'a mut FxHashMap<&'static str, Vec<MaterialId>>,
}

impl MaterialCtx<'_> {
    /// The materials registered under `name`, registering `make`'s the
    /// first time the level asks for them.
    pub fn palette(
        &mut self,
        name: &'static str,
        make: impl FnOnce() -> Vec<Material>,
    ) -> Vec<MaterialId> {
        if let Some(ids) = self.palettes.get(name) {
            return ids.clone();
        }
        let ids: Vec<MaterialId> = make()
            .into_iter()
            .map(|material| self.materials.register(material))
            .collect();
        self.palettes.insert(name, ids.clone());
        ids
    }

    /// As [`palette`](Self::palette), for materials whose making can fail,
    /// such as those that upload a texture: `make` is given the textures,
    /// and runs only the first time the level asks for `name`.
    pub fn try_palette(
        &mut self,
        name: &'static str,
        make: impl FnOnce(&TextureManager) -> EngineResult<Vec<Material>>,
    ) -> EngineResult<Vec<MaterialId>> {
        if let Some(ids) = self.palettes.get(name) {
            return Ok(ids.clone());
        }
        let materials = make(self.textures)?;
        Ok(self.palette(name, || materials))
    }

    /// Register a material whose texture is a pattern baked over a substance's
    /// palette, reusing an identical texture if one has already been made.
    ///
    /// The path a spawnable should take unless it needs something the pattern
    /// library cannot express. It ties the three libraries together in one
    /// call: the substance decides the palette, finish and grain, the pattern
    /// decides the markings, and the cache decides whether any work is needed.
    pub fn patterned(
        &mut self,
        substance: &Substance,
        pattern: &Pattern,
        seed: u32,
        size: u32,
    ) -> EngineResult<MaterialId> {
        self.patterned_spread(substance, pattern, seed, size, Spread::ONE)
    }

    /// The same, for a surface large enough that one tile of the pattern would
    /// visibly repeat across it.
    ///
    /// The caller is the only one who knows how many metres of surface a tile
    /// has to cover, so it is the caller that asks for the [`Spread`]. See
    /// [`Spread`] for what it costs.
    pub fn patterned_spread(
        &mut self,
        substance: &Substance,
        pattern: &Pattern,
        seed: u32,
        tile_size: u32,
        spread: Spread,
    ) -> EngineResult<MaterialId> {
        let texture = self.textures_cache.get_or_bake(
            self.textures,
            pattern,
            &substance.palette,
            seed,
            tile_size,
            spread,
        )?;

        // A pattern that cuts into the surface bakes its relief into the
        // texture's alpha, in tile widths; the texture holds `spread` tiles
        // across its one unit of texture coordinates.
        let relief = pattern.relief_depth() / spread.tiles() as f32;
        Ok(self
            .materials
            .register(substance.material(texture).with_relief(relief)))
    }

    /// The same, with `carving` cut into the texture: one tile, laid out on
    /// the texture's own coordinates, so the mesh wearing it has to map the
    /// carved face across exactly `0..1`.
    pub fn carved(
        &mut self,
        substance: &Substance,
        pattern: &Pattern,
        seed: u32,
        size: u32,
        carving: &dyn Carving,
    ) -> EngineResult<MaterialId> {
        let texture = self.textures_cache.get_or_carve(
            self.textures,
            pattern,
            &substance.palette,
            seed,
            size,
            carving,
        )?;

        // The carving is the only relief the texture carries, so the alpha
        // runs across exactly its depth.
        Ok(self
            .materials
            .register(substance.material(texture).with_relief(carving.depth())))
    }
}

/// A level object that can be spawned into the ECS world.
///
/// Each spawnable owns its serialized data and knows how to:
/// 1. Declare how many materials it needs (for pre-allocation).
/// 2. Create those materials during init.
/// 3. Sculpt its looks, apart from the world, so many can be sculpted at once.
/// 4. Spawn itself into the world using the pre-created materials.
pub trait Spawnable {
    /// Why this instance's parameters cannot be built, if they cannot: a
    /// count too small to lay out, a shape with no volume. Checked when the
    /// level loads, so a bad parameter is a load error rather than a panic,
    /// a runaway allocation or a body that silently cannot move.
    fn validate(&self) -> Result<(), String> {
        Ok(())
    }

    /// How many materials this instance needs.
    fn material_count(&self) -> usize;

    /// Create materials during init (before `MaterialManagerBuilder::build()`).
    ///
    /// Must return exactly [`material_count`](Self::material_count) entries.
    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>>;

    /// Sculpt every look [`spawn`](Self::spawn) will draw this instance
    /// with into the cache spawn takes it from, so spawn finds it made. A
    /// level's objects are sculpted at once, across threads, before any is
    /// spawned, as sculpting is most of what loading them costs. One with
    /// no look of its own sculpts nothing; one that spawns others sculpts
    /// theirs.
    fn sculpt_looks(&self);

    /// Spawn the object into the ECS world.
    ///
    /// `materials` contains exactly the IDs returned by [`create_materials`](Self::create_materials).
    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity>;
}

/// What one object spawns of another it may or may not come with: nothing,
/// from no materials, if it does not.
impl<S: Spawnable> Spawnable for Option<S> {
    fn validate(&self) -> Result<(), String> {
        self.as_ref().map_or(Ok(()), S::validate)
    }

    fn material_count(&self) -> usize {
        self.as_ref().map_or(0, S::material_count)
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        self.as_ref()
            .map_or(Ok(Vec::new()), |spawnable| spawnable.create_materials(ctx))
    }

    fn sculpt_looks(&self) {
        if let Some(spawnable) = self {
            spawnable.sculpt_looks();
        }
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        self.as_ref()
            .map_or(Vec::new(), |spawnable| spawnable.spawn(world, materials))
    }
}
