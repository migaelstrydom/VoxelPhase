//! The stone the mountains are of.

use nalgebra::Vector4;

use crate::rendering::colour::Colour;

/// Its colour, linear: a deep blue, which the haze pales.
const STONE: Colour = Colour {
    r: 0.002,
    g: 0.085,
    b: 0.24,
    a: 1.0,
};

/// The stone's colour where it is `tone` times as light.
pub fn stone(tone: f32) -> Vector4<f32> {
    Vector4::new(STONE.r * tone, STONE.g * tone, STONE.b * tone, STONE.a)
}
