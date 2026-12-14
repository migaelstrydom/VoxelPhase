//! The stone an outcrop is carved from, as a level authors it: its colour
//! and the unevenness of it, the colour it shows where it breaks, and its
//! finish. A garden rock in warm ivory by default; set to stand apart from
//! the ground round it, or to match it.

use serde::Deserialize;

use crate::app::spawnables::shared::rose_stone;
use crate::rendering::colour::Colour;
use crate::rendering::grain::GrainSpec;
use crate::rendering::material::{Material, SurfaceFinish};
use crate::sculpture::Mottle;

/// The default stone's colour: a warm ivory (linear red, green, blue).
const IVORY: (f32, f32, f32) = (0.74, 0.55, 0.36);
/// The default stone's inside, where it has just broken.
const FRESH: (f32, f32, f32) = (0.74, 0.62, 0.50);
/// How big a patch of the mottle is against the outcrop, as a share of its
/// scale, m: a rock's blotches grow with the rock.
const PATCH: f32 = 3.0;
/// Seed of the mottle's patches.
const MOTTLE_SEED: u32 = 31;

/// The stone an outcrop is carved from.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct OutcropStone {
    /// Its colour (linear red, green, blue).
    pub colour: (f32, f32, f32),
    /// Its colour inside, where it breaks.
    pub fresh: (f32, f32, f32),
    /// How uneven its colour is.
    pub mottle: Mottling,
    /// The microstructure it shows under a highlight.
    pub grain: Grain,
    /// How rough its surface is, 0 (polished) to 1 (chalk).
    pub roughness: f32,
}

/// How a stone's colour wanders across it.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct Mottling {
    /// How far a patch lightens or darkens it, as a share of it.
    pub value: f32,
    /// How far a patch shifts it warmer or cooler, as a share of it.
    pub warmth: f32,
}

/// A stone's grain (`rendering::grain`): rock microstructure projected from
/// its own frame.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct Grain {
    /// Repeats of the grain texture per metre; each carries about 24
    /// mineral features. Broken rock is 0.5, terrain about 0.08.
    pub scale: f32,
    /// How strongly it shows: 0 for none, 1 for broken rock.
    pub strength: f32,
}

impl Default for OutcropStone {
    /// Warm ivory, carved: the garden's rose stone in another colour.
    fn default() -> Self {
        let carved = rose_stone::CARVED_GRAIN;
        Self {
            colour: IVORY,
            fresh: FRESH,
            mottle: Mottling::default(),
            grain: Grain {
                scale: carved.scale,
                strength: carved.strength,
            },
            roughness: rose_stone::CARVED.roughness,
        }
    }
}

impl Default for Mottling {
    /// The rose stone's.
    fn default() -> Self {
        let rose = rose_stone::mottle(1.0);
        Self {
            value: rose.value,
            warmth: rose.warmth,
        }
    }
}

impl Default for Grain {
    /// The rose stone's.
    fn default() -> Self {
        OutcropStone::default().grain
    }
}

impl OutcropStone {
    /// The material it is drawn in, white: its colour is in its sculpture.
    pub fn material(&self) -> Material {
        let grain = GrainSpec::STONE
            .with_scale(self.grain.scale)
            .with_strength(self.grain.strength);
        Material::coloured(Colour::WHITE)
            .with_finish(SurfaceFinish {
                roughness: self.roughness,
                metallic: 0.0,
            })
            .with_grain(grain)
    }

    /// Its colour.
    pub fn colour(&self) -> Colour {
        let (r, g, b) = self.colour;
        Colour::new(r, g, b, 1.0)
    }

    /// Its colour where it breaks.
    pub fn fresh(&self) -> Colour {
        let (r, g, b) = self.fresh;
        Colour::new(r, g, b, 1.0)
    }

    /// The unevenness of its colour on an outcrop of `scale`.
    pub fn mottle(&self, scale: f32) -> Mottle {
        Mottle {
            seed: MOTTLE_SEED,
            value: self.mottle.value,
            warmth: self.mottle.warmth,
            ..rose_stone::mottle(PATCH * scale)
        }
    }

    /// What tells its sculpted look apart from another stone's: the bits of
    /// what it is painted with, for a cache key. Its finish is in its
    /// material and its breaks are drawn when it breaks, neither in its look.
    pub fn look_key(&self) -> [u32; 5] {
        let (r, g, b) = self.colour;
        [r, g, b, self.mottle.value, self.mottle.warmth].map(f32::to_bits)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_level_sets_only_what_it_changes() {
        let stone: OutcropStone =
            ron::from_str("(colour: (0.3, 0.32, 0.28), grain: (strength: 0.8))").unwrap();
        assert_eq!(stone.colour, (0.3, 0.32, 0.28));
        assert_eq!(stone.grain.strength, 0.8);
        let carved = OutcropStone::default();
        assert_eq!(stone.grain.scale, carved.grain.scale);
        assert_eq!(stone.fresh, carved.fresh);
        assert_eq!(stone.mottle, carved.mottle);
    }

    #[test]
    fn a_stone_of_another_colour_is_sculpted_apart_and_one_of_another_finish_is_not() {
        let carved = OutcropStone::default();
        let grey = OutcropStone {
            colour: (0.3, 0.3, 0.3),
            ..carved
        };
        let rough = OutcropStone {
            roughness: 1.0,
            ..carved
        };
        assert_ne!(carved.look_key(), grey.look_key());
        assert_eq!(carved.look_key(), rough.look_key());
    }
}
