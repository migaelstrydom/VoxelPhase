//! The patterns the game's surfaces are drawn with.
//!
//! Each is the recipe that was duplicated across the spawnables, written once.
//! What changed is that they name their colours by palette slot, so a pattern
//! and a substance compose: [`STONE`] over granite's palette is granite, and
//! over sandstone's palette is sandstone, with no second generator.
//!
//! Frequencies are in features per tile, and a tile is one texture repeat. The
//! ordering within a pattern matters — broad variation first, so later layers
//! modulate a surface that already has large-scale structure rather than a flat
//! one.

use crate::rendering::pattern::layer::{Layer, Pattern, Slot};

/// Broken igneous rock: blotchy, veined, and speckled with mineral grain.
///
/// The recipe menhir and temple-stone had independently arrived at, which is
/// the strongest evidence it was the right one.
pub const STONE: Pattern = Pattern {
    name: "stone",
    layers: &[
        // Large blotchy regions — what the surface reads as from a distance.
        Layer::Wash {
            scale: 3.0,
            octaves: 3,
            towards: Slot::Light,
            amount: 1.0,
        },
        // Weathering: bumpy mid-frequency undulation.
        Layer::Shade {
            scale: 8.0,
            octaves: 3,
            amount: 0.15,
        },
        // Lichen and mineral deposits.
        Layer::Patch {
            scale: 4.0,
            octaves: 2,
            threshold: 0.58,
            span: 0.18,
            amount: 0.5,
            towards: Slot::Dark,
        },
        // The odd hairline crack. Thin and faint on purpose: at any width
        // worth noticing these stop reading as cracks in a rock and start
        // reading as a net thrown over it.
        Layer::Vein {
            scale: 9.0,
            octaves: 2,
            sharpness: 18.0,
            amount: 0.18,
            towards: Slot::Dark,
        },
        // Mineral speckle. Last, so it sits on everything above it.
        Layer::Shade {
            scale: 24.0,
            octaves: 2,
            amount: 0.1,
        },
    ],
};

/// Broad mottling and a fine shade, nothing else: the ground for a surface
/// whose structure (grain, weave, pores) a carving draws over it.
pub const MOTTLE: Pattern = Pattern {
    name: "mottle",
    layers: &[
        Layer::Wash {
            scale: 2.0,
            octaves: 3,
            towards: Slot::Light,
            amount: 0.5,
        },
        Layer::Wash {
            scale: 3.0,
            octaves: 2,
            towards: Slot::Dark,
            amount: 0.35,
        },
        Layer::Shade {
            scale: 24.0,
            octaves: 2,
            amount: 0.06,
        },
    ],
};

/// Dressed stone: the same rock with the broken face worked off. Keeps the
/// blotching and the grain, loses the cracks.
pub const DRESSED_STONE: Pattern = Pattern {
    name: "dressed_stone",
    layers: &[
        Layer::Wash {
            scale: 2.0,
            octaves: 2,
            towards: Slot::Light,
            amount: 0.8,
        },
        Layer::Shade {
            scale: 8.0,
            octaves: 3,
            amount: 0.12,
        },
        Layer::Patch {
            scale: 5.0,
            octaves: 2,
            threshold: 0.62,
            span: 0.2,
            amount: 0.3,
            towards: Slot::Dark,
        },
        Layer::Shade {
            scale: 28.0,
            octaves: 2,
            amount: 0.08,
        },
    ],
};

/// Dressed stone that has stood outside for a few centuries.
///
/// [`DRESSED_STONE`] is what the mason handed over; this is what the weather
/// gave back. The difference is structure at every scale — staining in broad
/// discrete regions, cracks running across the face, and chipped pitting —
/// because a surface whose only variation is a fine speckle reads as uniform
/// roughness however much of it there is.
pub const WEATHERED_STONE: Pattern = Pattern {
    name: "weathered_stone",
    layers: &[
        // Broad tonal variation, stronger than dressed stone's: sunlight and
        // rain do not fade a wall evenly. Held back from the light end, which
        // on a pale stone in sun is plaster.
        Layer::Wash {
            scale: 2.0,
            octaves: 3,
            towards: Slot::Light,
            amount: 0.55,
        },
        // Erosion relief — where the face has worn hollow.
        Layer::Shade {
            scale: 6.0,
            octaves: 3,
            amount: 0.16,
        },
        // Damp staining, in regions large enough to see across a courtyard.
        Layer::Patch {
            scale: 2.5,
            octaves: 3,
            threshold: 0.52,
            span: 0.24,
            amount: 0.4,
            towards: Slot::Dark,
        },
        // The cracks: few, faint, running roughly one way — the way stone
        // splits along its bed — and only through part of the surface. A
        // crack that wanders the whole face at one density reads as marble
        // veining or as a pen line. Cut, so the light finds their lips.
        Layer::Crack {
            scale: 5.0,
            octaves: 2,
            elongation: 3.0,
            sharpness: 60.0,
            amount: 0.35,
            towards: Slot::Accent,
            coverage: 0.35,
            depth: 0.006,
        },
        // Pitting: sparse and large enough to be pits rather than a peened
        // finish. A high threshold over a narrow span is what makes these
        // discrete hollows rather than more mottling.
        Layer::Pits {
            scale: 16.0,
            octaves: 2,
            threshold: 0.75,
            span: 0.06,
            amount: 0.22,
            towards: Slot::Dark,
            depth: 0.004,
        },
        Layer::Shade {
            scale: 26.0,
            octaves: 2,
            amount: 0.06,
        },
    ],
};

/// Polished stone with fine veining.
///
/// The veins are marble's whole character, so they are the thinnest in the
/// library — but restraint matters more here than anywhere else: veining broad
/// enough to read as mottling turns polished marble into weathered concrete,
/// which is what the first pass at these numbers produced.
pub const MARBLE: Pattern = Pattern {
    name: "marble",
    layers: &[
        Layer::Wash {
            scale: 2.0,
            octaves: 2,
            towards: Slot::Light,
            amount: 0.6,
        },
        Layer::Vein {
            scale: 6.0,
            octaves: 4,
            sharpness: 9.0,
            amount: 0.45,
            towards: Slot::Accent,
        },
        // A second vein set at a different frequency, so the marbling branches
        // instead of running as one family of parallel lines.
        Layer::Vein {
            scale: 11.0,
            octaves: 3,
            sharpness: 13.0,
            amount: 0.25,
            towards: Slot::Dark,
        },
        Layer::Shade {
            scale: 30.0,
            octaves: 2,
            amount: 0.05,
        },
    ],
};

/// Marble honed and left out of doors: soft clouds of lighter and darker
/// stone, and a few long veins that run one way through it. Where
/// [`MARBLE`]'s veins close into a net, as a polished slab's do seen close,
/// these are what a building's marble shows from across a courtyard.
pub const HONED_MARBLE: Pattern = Pattern {
    name: "honed_marble",
    layers: &[
        Layer::Wash {
            scale: 2.0,
            octaves: 3,
            towards: Slot::Light,
            amount: 0.55,
        },
        Layer::Wash {
            scale: 3.0,
            octaves: 2,
            towards: Slot::Dark,
            amount: 0.3,
        },
        // The veins: few, soft-edged, and running along the tile.
        Layer::Streak {
            scale: 2.0,
            octaves: 3,
            elongation: 3.5,
            sharpness: 7.0,
            amount: 0.32,
            towards: Slot::Accent,
        },
        // A finer family across them, faint, so they feather.
        Layer::Streak {
            scale: 5.0,
            octaves: 2,
            elongation: 2.0,
            sharpness: 12.0,
            amount: 0.12,
            towards: Slot::Dark,
        },
        Layer::Shade {
            scale: 30.0,
            octaves: 2,
            amount: 0.04,
        },
    ],
};

/// Lapis: clouds of a second blue, a few long veins of calcite (the light
/// slot) and flecks of pyrite (the accent) scattered through it.
pub const LAPIS: Pattern = Pattern {
    name: "lapis",
    layers: &[
        Layer::Wash {
            scale: 2.0,
            octaves: 3,
            towards: Slot::Dark,
            amount: 0.8,
        },
        Layer::Streak {
            scale: 2.0,
            octaves: 3,
            elongation: 3.0,
            sharpness: 14.0,
            amount: 0.4,
            towards: Slot::Light,
        },
        Layer::Patch {
            scale: 24.0,
            octaves: 1,
            threshold: 0.8,
            span: 0.1,
            amount: 0.8,
            towards: Slot::Accent,
        },
    ],
};

/// Cast aggregate: broad staining over a coarse speckle, and no veins — poured
/// concrete has no crystal structure to crack along.
pub const CONCRETE: Pattern = Pattern {
    name: "concrete",
    layers: &[
        Layer::Wash {
            scale: 4.0,
            octaves: 3,
            towards: Slot::Light,
            amount: 0.4,
        },
        // Damp staining, in broad discrete regions rather than as mottling.
        Layer::Patch {
            scale: 2.5,
            octaves: 2,
            threshold: 0.55,
            span: 0.22,
            amount: 0.6,
            towards: Slot::Dark,
        },
        Layer::Shade {
            scale: 32.0,
            octaves: 2,
            amount: 0.1,
        },
    ],
};

/// Cleaved roofing stone: banded along one axis, smooth, and nearly veinless.
pub const SLATE: Pattern = Pattern {
    name: "slate",
    layers: &[
        Layer::Wash {
            scale: 3.0,
            octaves: 2,
            towards: Slot::Light,
            amount: 0.5,
        },
        // The cleavage planes: thin, and the only thing that says this rock
        // splits into sheets.
        Layer::Vein {
            scale: 9.0,
            octaves: 2,
            sharpness: 6.0,
            amount: 0.35,
            towards: Slot::Dark,
        },
        Layer::Shade {
            scale: 26.0,
            octaves: 2,
            amount: 0.07,
        },
    ],
};
/// Polished metal: next to nothing, because what a polished surface shows is
/// its reflection. A faint unevenness in the polish, and the smudges where it
/// has been handled — towards the accent, so a metal that tarnishes shows it
/// there first.
pub const POLISHED_METAL: Pattern = Pattern {
    name: "polished_metal",
    layers: &[
        Layer::Wash {
            scale: 2.0,
            octaves: 2,
            towards: Slot::Light,
            amount: 0.25,
        },
        Layer::Patch {
            scale: 3.0,
            octaves: 3,
            threshold: 0.64,
            span: 0.16,
            amount: 0.2,
            towards: Slot::Accent,
        },
        Layer::Shade {
            scale: 16.0,
            octaves: 2,
            amount: 0.03,
        },
    ],
};

/// Float glass: almost nothing, which is the point.
///
/// A pane has no markings of its own; what it shows is a faint unevenness in
/// how much light comes through — a wash towards clear — and the ghost of a
/// smear. Anything stronger reads as frosted, and frosted is a different
/// material.
pub const GLASS: Pattern = Pattern {
    name: "glass",
    layers: &[
        Layer::Wash {
            scale: 1.5,
            octaves: 2,
            towards: Slot::Light,
            amount: 0.25,
        },
        Layer::Shade {
            scale: 4.0,
            octaves: 2,
            amount: 0.04,
        },
    ],
};

/// Frozen water: the fracture structure inside the block, and the frost on it.
///
/// The only pattern here that is mostly not a surface. Everything else
/// describes a face a finger could run along; ice is clear, so most of what
/// the eye reads is trapped air and fracture planes some depth behind the
/// face. The exception is the frost, which is the one thing here that really
/// does sit on the outside — and it is what stops a clear block reading as
/// glass, because glass has no equivalent.
///
/// Three scales, and all three are load-bearing:
///
/// ```text
///   clouding ── broad, milky, tells you the block is not a window
///   fracture ── streaked, bright, tells you it was frozen and not cast
///   frost    ── white patches, tells you it is cold
/// ```
pub const ICE: Pattern = Pattern {
    name: "ice",
    layers: &[
        // Density variation through the block: where it is clear and where it
        // has gone milky. Broad, and strong enough to be seen through the
        // block's own Fresnel coverage.
        Layer::Wash {
            scale: 2.0,
            octaves: 2,
            towards: Slot::Light,
            amount: 0.55,
        },
        // Clouded cores where the freeze trapped air, towards the accent's
        // deeper blue. The thing that gives the block a visible inside, and
        // what the fracture planes are then drawn across.
        Layer::Patch {
            scale: 3.0,
            octaves: 2,
            threshold: 0.54,
            span: 0.2,
            amount: 0.5,
            towards: Slot::Accent,
        },
        // Fracture planes. Bright rather than dark — a crack inside ice is an
        // air gap, and an air gap reflects — and streaked rather than veined,
        // because a freeze front advances in a direction and the flaws it
        // leaves run with it. Isotropic cracks are what made the first pass at
        // this read as cracked pottery.
        //
        // The frequency *along* the streak (scale / elongation) is the number
        // that matters and the easy one to lose: take it below about four and
        // the cracks stop being cracks and become the long smooth scallops of
        // a single wave crossing the tile.
        Layer::Streak {
            scale: 11.0,
            octaves: 3,
            elongation: 4.0,
            sharpness: 11.0,
            amount: 0.85,
            towards: Slot::Light,
        },
        // A second, finer family at a different frequency and a gentler
        // stretch, so the fractures feather into each other and cross instead
        // of running as one comb of parallel lines.
        Layer::Streak {
            scale: 22.0,
            octaves: 2,
            elongation: 3.0,
            sharpness: 24.0,
            amount: 0.45,
            towards: Slot::Light,
        },
        // Frost: discrete, near-white, and on the outside. A high threshold
        // over a narrow span is what keeps it in blooms with edges rather
        // than spreading into more clouding — spread out, it just makes the
        // whole block paler, which is the one thing that would not read as
        // frost.
        Layer::Patch {
            scale: 6.0,
            octaves: 4,
            threshold: 0.57,
            span: 0.07,
            amount: 0.9,
            towards: Slot::Light,
        },
        // Crystalline flecks, at the scale of individual frost crystals rather
        // than of a bloom. Small and dense, and what keeps the frost from
        // reading as an airbrushed cloud on close inspection.
        Layer::Patch {
            scale: 70.0,
            octaves: 1,
            threshold: 0.68,
            span: 0.04,
            amount: 0.35,
            towards: Slot::Light,
        },
        // Frozen-in bubbles. Fine, faint, and the only high frequency here.
        Layer::Shade {
            scale: 18.0,
            octaves: 2,
            amount: 0.05,
        },
    ],
};

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rendering::colour::Colour;
    use crate::rendering::substance::Palette;

    const ALL: &[Pattern] = &[
        STONE,
        MOTTLE,
        DRESSED_STONE,
        WEATHERED_STONE,
        MARBLE,
        HONED_MARBLE,
        LAPIS,
        CONCRETE,
        SLATE,
        ICE,
    ];

    /// Names key the texture cache. Two patterns sharing one would have the
    /// cache hand out the wrong texture, silently and only sometimes.
    #[test]
    fn every_pattern_has_a_distinct_name() {
        for (i, a) in ALL.iter().enumerate() {
            for b in ALL.iter().skip(i + 1) {
                assert_ne!(a.name, b.name, "two patterns are called {}", a.name);
            }
        }
    }

    #[test]
    fn every_pattern_does_something() {
        assert!(ALL.iter().all(|p| !p.layers.is_empty()));
    }

    /// Patterns exist to be told apart. Two that render alike over the same
    /// palette are one pattern with two names.
    #[test]
    fn no_two_patterns_render_alike() {
        let palette = Palette::from_base(Colour::new(0.6, 0.6, 0.6, 1.0), 0.22);

        for (i, a) in ALL.iter().enumerate() {
            for b in ALL.iter().skip(i + 1) {
                let mut difference = 0.0;
                for step in 0..64 {
                    let u = (step % 8) as f32 / 8.0;
                    let v = (step / 8) as f32 / 8.0;
                    let ca = a.sample(u, v, &palette, 1);
                    let cb = b.sample(u, v, &palette, 1);
                    difference += (ca.r - cb.r).abs();
                }

                assert!(
                    difference / 64.0 > 0.01,
                    "{} and {} render alike",
                    a.name,
                    b.name
                );
            }
        }
    }

    /// The arch asked for weathered stone because dressed stone had no
    /// structure to see. Measured as the fraction of the tile the cracks and
    /// pits darken well below its own average — a dark tail a fine speckle
    /// never reaches, however much of it there is.
    #[test]
    fn weathered_stone_is_more_broken_than_dressed() {
        let palette = Palette::from_base(Colour::new(0.72, 0.69, 0.61, 1.0), 0.16);

        // Broken is either darkened in colour or cut into the surface: the
        // cracks and pits of weathered stone are drawn faint on purpose — at
        // full contrast they read as veining — and carried by the relief the
        // pattern bakes into alpha, which a colour sample cannot see.
        let broken = |pattern: &Pattern| {
            let texels = pattern.bake(64, &palette, 77);
            let reds: Vec<f32> = texels.chunks(4).map(|t| t[0] as f32).collect();
            let mean = reds.iter().sum::<f32>() / reds.len() as f32;
            let broken = texels
                .chunks(4)
                .filter(|t| (t[0] as f32) < mean - 25.0 || t[3] < 230)
                .count();
            broken as f32 / reds.len() as f32
        };

        assert!(
            broken(&WEATHERED_STONE) > 0.01
                && broken(&WEATHERED_STONE) > broken(&DRESSED_STONE) * 5.0,
            "weathered {} vs dressed {}",
            broken(&WEATHERED_STONE),
            broken(&DRESSED_STONE)
        );
    }

    /// Marble's character is its veining, and a veinless marble is just a pale
    /// stone. Measured as how much of the tile the accent reaches.
    #[test]
    fn marble_is_more_veined_than_dressed_stone() {
        let palette = Palette::from_base(Colour::new(0.85, 0.84, 0.8, 1.0), 0.2)
            .with_accent(Colour::new(0.3, 0.3, 0.32, 1.0));

        let veining = |pattern: &Pattern| {
            let mut darkest: f32 = 1.0;
            for step in 0..400 {
                let u = (step % 20) as f32 / 20.0;
                let v = (step / 20) as f32 / 20.0;
                darkest = darkest.min(pattern.sample(u, v, &palette, 4).r);
            }
            darkest
        };

        assert!(
            veining(&MARBLE) < veining(&DRESSED_STONE),
            "marble {} vs dressed {}",
            veining(&MARBLE),
            veining(&DRESSED_STONE)
        );
    }
}
