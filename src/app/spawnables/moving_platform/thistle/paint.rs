//! The skin of a petal, painted: one texture laid on every petal, its top in
//! one half and its underside in the other.
//!
//! ```text
//!     0            ½            1   round it
//!   0 ┌─ +X ── −X ─┬─ −X ── +X ─┐   root: pale, freckled
//!     │    top     │ underside  │   veins fan out and branch
//!   1 └────────────┴────────────┘   tip: flushed
//!   along it
//! ```

use std::f32::consts::TAU;

use nalgebra::Vector2;

use crate::app::spawnables::shared::textures::Rgb;
use crate::rendering::painting::paint;
use crate::utils::math::smoothstep;
use crate::utils::noise::{fbm_perlin_3d, scatter};

/// Side of the texture, in pixels.
pub const SIZE: u32 = 512;

/// The top, sRGB: pale at the root, coral, flushed at the tip and along the
/// edges, with veins and freckles in it.
const PALE: Rgb = Rgb::new(0.96, 0.80, 0.66);
const CORAL: Rgb = Rgb::new(0.90, 0.50, 0.41);
const FLUSH: Rgb = Rgb::new(0.72, 0.21, 0.24);
const VEIN: Rgb = Rgb::new(0.60, 0.13, 0.20);
const FRECKLE: Rgb = Rgb::new(0.42, 0.07, 0.15);
/// The underside, sRGB: bruised, its veins standing pale.
const BRUISE: Rgb = Rgb::new(0.55, 0.27, 0.38);
const BRUISE_ROOT: Rgb = Rgb::new(0.36, 0.22, 0.42);
const PALE_VEIN: Rgb = Rgb::new(0.84, 0.50, 0.50);

/// Veins that run out from the root, on each side of the one in the middle.
const VEINS_A_SIDE: f32 = 3.0;
/// Freckles across a petal and along it.
const FRECKLES: Vector2<f32> = Vector2::new(13.0, 22.0);

/// The texture, RGBA.
pub fn petal_skin() -> Vec<u8> {
    paint(SIZE, SIZE, |x, y| {
        let at = Vector2::new(x as f32 + 0.5, y as f32 + 0.5) / SIZE as f32;
        let across = (at.x * TAU).cos();
        let colour = if at.x < 0.5 {
            top(across, at.y)
        } else {
            underside(across, at.y)
        };
        colour.rgba()
    })
}

/// Its top's colour `across` it, −1 to 1 from edge to edge, and `along` it.
fn top(across: f32, along: f32) -> Rgb {
    let blotch = noise(across, along, 2.5, 1);
    let edge = smoothstep(0.55, 1.0, across.abs() + 0.12 * blotch);
    let flush = smoothstep(0.62, 1.0, along + 0.12 * blotch).max(0.75 * edge);
    let skin = PALE
        .lerp(CORAL, smoothstep(0.02, 0.42, along + 0.16 * blotch))
        .lerp(FLUSH, 0.85 * flush);
    let veined = skin.lerp(VEIN, 0.75 * veins(across, along));
    veined.lerp(FRECKLE, 0.85 * freckles(across, along))
}

/// Its underside's colour, of the same.
fn underside(across: f32, along: f32) -> Rgb {
    let blotch = noise(across, along, 2.5, 2);
    let skin = BRUISE_ROOT.lerp(BRUISE, smoothstep(0.0, 0.6, along + 0.2 * blotch));
    skin.lerp(PALE_VEIN, 0.6 * veins(across, along))
}

/// How much of a vein is there: the long ones that fan out with the petal, and
/// the fine ones that branch off them toward its edges.
fn veins(across: f32, along: f32) -> f32 {
    let wander = 0.09 * noise(across, along, 3.0, 3);
    let long = {
        let nth = (across + wander) * VEINS_A_SIDE;
        let off = (nth - nth.round()).abs() / VEINS_A_SIDE;
        ridge(off, 0.034 * (1.15 - along))
    };
    let fine = {
        let nth = along * 13.0 - 3.4 * across.abs() + 9.0 * wander;
        let off = (nth - nth.round()).abs();
        0.5 * ridge(off, 0.13) * smoothstep(0.05, 0.3, across.abs())
    };
    let thread = {
        let field = noise(across, along, 9.0, 4);
        0.35 * ridge(field.abs(), 0.07)
    };
    let fading = smoothstep(1.0, 0.8, along) * smoothstep(1.0, 0.86, across.abs());
    long.max(fine).max(thread) * fading
}

/// 1 in the middle of a line, 0 from `width` off it.
fn ridge(off: f32, width: f32) -> f32 {
    smoothstep(width, 0.2 * width, off)
}

/// How much of a freckle is there: crowded at the root, gone by the middle.
fn freckles(across: f32, along: f32) -> f32 {
    let at = Vector2::new(across, along).component_mul(&FRECKLES);
    let cell = at.map(f32::floor);
    let key = (cell.x as i32 as u32).wrapping_mul(73_856_093) ^ cell.y as i32 as u32;
    let own = |salt: u32| 0.5 + 0.5 * scatter(key, salt);
    let middle = cell + Vector2::new(0.3 + 0.4 * own(1), 0.3 + 0.4 * own(2));
    let size = 0.36 * own(3) * smoothstep(0.62, 0.1, along);
    smoothstep(size, 0.5 * size, (at - middle).norm()) * smoothstep(0.02, 0.08, size)
}

/// Noise over a petal, about −1 to 1, `fine` wanderings from its middle to an
/// edge.
fn noise(across: f32, along: f32, fine: f32, salt: u32) -> f32 {
    1.6 * fbm_perlin_3d(across * fine, along * 2.0 * fine, 0.5, 3, 0.5, salt)
}
