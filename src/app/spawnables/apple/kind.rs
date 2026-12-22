//! The kinds of apple: a row each, saying everything one kind has different
//! from another.

use nalgebra::Vector3;
use serde::Deserialize;

use crate::rendering::material::SurfaceFinish;

/// Which apple.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Deserialize)]
pub enum AppleKind {
    /// Red, streaked over yellow.
    #[default]
    Red,
    /// Green, blushed where the sun caught it.
    Green,
    /// Gold all through: nothing breaks it.
    Golden,
}

/// What a kind of apple is like. Colours are linear.
pub struct Style {
    /// Its name in the sculpture catalogue, and its wedges', if it breaks.
    pub name: &'static str,
    pub wedges: Option<&'static str>,
    /// The skin's ground, and what is laid over it in streaks from the stalk
    /// down.
    pub ground: Vector3<f32>,
    pub blush: Vector3<f32>,
    /// How much of the skin the blush covers, 0 to 1.
    pub blushed: f32,
    /// How plainly the skin's pale dots show, 0 to 1.
    pub dots: f32,
    pub finish: SurfaceFinish,
    /// The light of its own it gives off, as luminance, in its ground colour.
    pub glow: f32,
    pub stalk: Vector3<f32>,
    pub leaf: Vector3<f32>,
    pub stalk_finish: SurfaceFinish,
}

/// Waxed skin.
const WAXED: SurfaceFinish = SurfaceFinish {
    roughness: 0.38,
    metallic: 0.0,
};

/// Gold: short of full metal, which goes olive against a blue sky.
const GILDED: SurfaceFinish = SurfaceFinish {
    roughness: 0.28,
    metallic: 0.8,
};

const MATTE: SurfaceFinish = SurfaceFinish {
    roughness: 0.85,
    metallic: 0.0,
};

/// Deeper than the gilding on small things: over so broad a skin that goes
/// pale in the sun.
const GILT: Vector3<f32> = Vector3::new(0.95, 0.56, 0.085);

const WOOD: Vector3<f32> = Vector3::new(0.16, 0.09, 0.04);
const GREEN_LEAF: Vector3<f32> = Vector3::new(0.13, 0.3, 0.05);

impl AppleKind {
    /// Every kind, for tools that show them all.
    pub const ALL: [AppleKind; 3] = [AppleKind::Red, AppleKind::Green, AppleKind::Golden];

    pub fn style(self) -> &'static Style {
        match self {
            AppleKind::Red => &RED,
            AppleKind::Green => &GREEN,
            AppleKind::Golden => &GOLDEN,
        }
    }
}

const RED: Style = Style {
    name: "apple_red",
    wedges: Some("apple_red_wedges"),
    ground: Vector3::new(0.72, 0.5, 0.1),
    blush: Vector3::new(0.48, 0.02, 0.025),
    blushed: 0.92,
    dots: 1.0,
    finish: WAXED,
    glow: 0.0,
    stalk: WOOD,
    leaf: GREEN_LEAF,
    stalk_finish: MATTE,
};

const GREEN: Style = Style {
    name: "apple_green",
    wedges: Some("apple_green_wedges"),
    ground: Vector3::new(0.36, 0.55, 0.07),
    blush: Vector3::new(0.66, 0.3, 0.08),
    blushed: 0.22,
    dots: 1.0,
    finish: WAXED,
    glow: 0.0,
    stalk: WOOD,
    leaf: GREEN_LEAF,
    stalk_finish: MATTE,
};

const GOLDEN: Style = Style {
    name: "apple_golden",
    wedges: None,
    ground: GILT,
    blush: GILT,
    blushed: 0.0,
    dots: 0.0,
    finish: GILDED,
    // Enough that it is gold in the shade, and too little to seem lit.
    glow: 0.09,
    stalk: GILT,
    leaf: GILT,
    stalk_finish: GILDED,
};
