//! One texture per distinct surface, not one per object.
//!
//! Nothing shared textures. A seven-column temple baked and uploaded seven
//! identical 256×256 marble tiles, a level with twenty menhirs uploaded twenty
//! stone tiles, and the only reason it was not worse is that levels are small.
//! Each is a quarter-megabyte of noise evaluation and a GPU upload for a result
//! already sitting in memory.
//!
//! The cache is keyed by everything that goes into the bake, so a hit is
//! byte-identical by construction rather than by assumption:
//!
//! ```text
//!   (pattern name, palette, seed, tile size, spread, carving) ──▶ TextureHandle
//! ```
//!
//! Objects that *want* to differ still do — they pass different seeds, which is
//! exactly what a menhir does so two standing stones are not the same rock
//! twice. The cache does not take that away; it removes the case where the
//! inputs were identical and the work was repeated anyway.

use std::collections::HashMap;

use crate::core::error::EngineResult;
use crate::rendering::carving::Carving;
use crate::rendering::pattern::layer::{Pattern, Spread};
use crate::rendering::substance::Palette;
use crate::resources::textures::{TextureHandle, TextureManager};

/// Everything a baked pattern depends on.
///
/// Floats are keyed by their bits rather than their value, because a cache key
/// needs `Eq` and float equality does not provide it. Two palettes that differ
/// in the last bit are a miss, which costs a bake and is always correct — the
/// opposite mistake would hand out the wrong texture.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub struct TextureKey {
    pattern: &'static str,
    palette: [u32; 16],
    seed: u32,
    size: u32,
    spread: Spread,
    /// The id of the carving cut into the bake, if any.
    carving: Option<&'static str>,
}

impl TextureKey {
    /// The key for baking `pattern` over `palette`.
    pub fn new(pattern: &Pattern, palette: &Palette, seed: u32, size: u32, spread: Spread) -> Self {
        let mut bits = [0u32; 16];
        for (slot, colour) in [palette.base, palette.light, palette.dark, palette.accent]
            .iter()
            .enumerate()
        {
            bits[slot * 4] = colour.r.to_bits();
            bits[slot * 4 + 1] = colour.g.to_bits();
            bits[slot * 4 + 2] = colour.b.to_bits();
            bits[slot * 4 + 3] = colour.a.to_bits();
        }

        Self {
            pattern: pattern.name,
            palette: bits,
            seed,
            size,
            spread,
            carving: None,
        }
    }

    /// Edge length of the texture this key names.
    fn size_in_texels(&self) -> u32 {
        self.spread.texture_size(self.size)
    }

    /// The same key, for the bake with `carving` cut into it.
    pub fn carved(self, carving: &dyn Carving) -> Self {
        Self {
            carving: Some(carving.id()),
            ..self
        }
    }
}

/// Baked pattern textures, shared for the lifetime of a level load.
///
/// Holds a `TextureHandle` per entry, which is what keeps the texture alive:
/// dropping the last handle frees the GPU resources and its descriptor set, so
/// a cache that stored ids rather than handles would hand out dead textures.
#[derive(Default)]
pub struct TextureCache {
    entries: HashMap<TextureKey, TextureHandle>,
    /// The bakes that were carved, as they were before: one face often takes
    /// many carvings (a letter to each block of a wall).
    uncarved: HashMap<TextureKey, Vec<u8>>,
    hits: u32,
    misses: u32,
}

impl TextureCache {
    pub fn new() -> Self {
        Self::default()
    }

    /// The texture for this pattern, baking and uploading it only if no
    /// identical one has been made yet.
    pub fn get_or_bake(
        &mut self,
        textures: &TextureManager,
        pattern: &Pattern,
        palette: &Palette,
        seed: u32,
        tile_size: u32,
        spread: Spread,
    ) -> EngineResult<TextureHandle> {
        let key = TextureKey::new(pattern, palette, seed, tile_size, spread);
        if let Some(existing) = self.existing(&key) {
            return Ok(existing);
        }

        let pixels = pattern.bake_spread(tile_size, palette, seed, spread);
        self.insert(textures, key, &pixels)
    }

    /// The texture for this pattern with `carving` cut into it, baked once
    /// per carving. One tile across: a carving is laid out on the texture's
    /// own coordinates, so a spread would repeat it.
    pub fn get_or_carve(
        &mut self,
        textures: &TextureManager,
        pattern: &Pattern,
        palette: &Palette,
        seed: u32,
        size: u32,
        carving: &dyn Carving,
    ) -> EngineResult<TextureHandle> {
        let plain = TextureKey::new(pattern, palette, seed, size, Spread::ONE);
        let key = plain.carved(carving);
        if let Some(existing) = self.existing(&key) {
            return Ok(existing);
        }

        let mut pixels = self
            .uncarved
            .entry(plain)
            .or_insert_with(|| pattern.bake(size, palette, seed))
            .clone();
        carving.carve(&mut pixels, size)?;
        self.insert(textures, key, &pixels)
    }

    /// The texture already made under `key`, if there is one.
    fn existing(&mut self, key: &TextureKey) -> Option<TextureHandle> {
        let existing = self.entries.get(key)?.clone();
        self.hits += 1;
        Some(existing)
    }

    /// Uploads `pixels` as the texture under `key`.
    fn insert(
        &mut self,
        textures: &TextureManager,
        key: TextureKey,
        pixels: &[u8],
    ) -> EngineResult<TextureHandle> {
        self.misses += 1;
        let size = key.size_in_texels();
        let handle = textures.create_from_rgba(size, size, pixels, true)?;
        self.entries.insert(key, handle.clone());

        Ok(handle)
    }

    /// Textures baked, and requests served from one already baked.
    pub fn stats(&self) -> (u32, u32) {
        (self.misses, self.hits)
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rendering::colour::Colour;
    use crate::rendering::engraving::{CutFill, Engraving};
    use crate::rendering::pattern::library;

    fn palette(base: f32) -> Palette {
        Palette::from_base(Colour::new(base, base, base, 1.0), 0.2)
    }

    #[test]
    fn the_same_inputs_give_the_same_key() {
        let a = TextureKey::new(&library::STONE, &palette(0.6), 1, 256, Spread::ONE);
        let b = TextureKey::new(&library::STONE, &palette(0.6), 1, 256, Spread::ONE);

        assert_eq!(a, b);
    }

    /// Each input has to actually participate. A key that ignored one would
    /// serve a marble tile where granite was asked for, and only sometimes.
    #[test]
    fn every_input_changes_the_key() {
        let base = TextureKey::new(&library::STONE, &palette(0.6), 1, 256, Spread::ONE);

        assert_ne!(
            base,
            TextureKey::new(&library::MARBLE, &palette(0.6), 1, 256, Spread::ONE)
        );
        assert_ne!(
            base,
            TextureKey::new(&library::STONE, &palette(0.7), 1, 256, Spread::ONE)
        );
        assert_ne!(
            base,
            TextureKey::new(&library::STONE, &palette(0.6), 2, 256, Spread::ONE)
        );
        assert_ne!(
            base,
            TextureKey::new(&library::STONE, &palette(0.6), 1, 128, Spread::ONE)
        );
    }

    /// The accent is the slot a pattern uses least, so it is the one a key is
    /// most likely to forget.
    #[test]
    fn a_difference_in_any_palette_slot_changes_the_key() {
        let plain = palette(0.6);
        let accented = plain.with_accent(Colour::new(0.9, 0.1, 0.1, 1.0));

        assert_ne!(
            TextureKey::new(&library::STONE, &plain, 1, 256, Spread::ONE),
            TextureKey::new(&library::STONE, &accented, 1, 256, Spread::ONE)
        );
    }

    /// A spread is part of what a texture *is*, not just how big it is: the
    /// same tile size at two spreads holds different pictures, and a key that
    /// forgot it would hand out a tile where a spread was asked for.
    #[test]
    fn a_spread_changes_the_key() {
        assert_ne!(
            TextureKey::new(&library::STONE, &palette(0.6), 1, 256, Spread::ONE),
            TextureKey::new(
                &library::STONE,
                &palette(0.6),
                1,
                256,
                Spread::covering(3.0)
            )
        );
    }

    /// A carved bake is a different picture from the plain one, and from
    /// the same bake carved with something else.
    #[test]
    fn a_carving_changes_the_key() {
        let engraving = |id| Engraving {
            id,
            lines: Vec::new(),
            depth: 0.0,
            fill: CutFill::Darkened(1.0),
        };
        let plain = TextureKey::new(&library::STONE, &palette(0.6), 1, 256, Spread::ONE);

        assert_ne!(plain, plain.carved(&engraving("W")));
        assert_ne!(
            plain.carved(&engraving("W")),
            plain.carved(&engraving("Au"))
        );
    }

    #[test]
    fn a_fresh_cache_is_empty() {
        let cache = TextureCache::new();
        assert!(cache.is_empty());
        assert_eq!(cache.stats(), (0, 0));
    }
}
