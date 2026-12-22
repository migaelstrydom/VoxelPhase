//! An oyster shell's paint: two textures laid on it from straight above.

use nalgebra::{Vector2, Vector3};

use super::form::{along_layer, shown, LAYER_FALL};
use super::outline;
use crate::app::spawnables::shared::textures::Rgb;
use crate::utils::math::smoothstep;
use crate::utils::noise::fbm_2d_periodic;

/// Side of each texture, in pixels, and of the square of shell it covers, m.
pub const SIZE: u32 = 1024;
const SPAN: f32 = 2.9;

const SEED: u32 = 0x0157;

/// The outside, sRGB: chalk, the greyer and the warmer layers in it, and the
/// mauve rays that run out through them.
const CHALK: Rgb = Rgb::new(0.86, 0.82, 0.74);
const GREY: Rgb = Rgb::new(0.63, 0.61, 0.58);
const OCHRE: Rgb = Rgb::new(0.76, 0.65, 0.48);
const MAUVE: Rgb = Rgb::new(0.60, 0.48, 0.56);

/// The inside, sRGB: pearl and the rose, green and blue it shifts between,
/// the dull margin at its lip, and the scar where the muscle held.
const PEARL: Rgb = Rgb::new(0.95, 0.93, 0.89);
const ROSE: Rgb = Rgb::new(0.95, 0.85, 0.83);
const GREEN: Rgb = Rgb::new(0.85, 0.92, 0.85);
const BLUE: Rgb = Rgb::new(0.84, 0.87, 0.92);
const MARGIN: Rgb = Rgb::new(0.80, 0.74, 0.62);
const SCAR: Rgb = Rgb::new(0.66, 0.53, 0.60);
/// The scar's middle and its half-axes, m.
const SCAR_AT: Vector2<f32> = Vector2::new(0.16, 0.34);
const SCAR_SIZE: Vector2<f32> = Vector2::new(0.25, 0.17);

/// Where in the textures a point of the shell is.
pub fn laid(point: Vector3<f32>) -> Vector2<f32> {
    Vector2::new(point.x, point.z) / SPAN + Vector2::repeat(0.5)
}

/// Clouds of noise over the texture, −1 to 1, `across` of them side to side.
fn clouds(at: Vector2<f32>, across: i32, octaves: u32, salt: u32) -> f32 {
    let p = at * across as f32;
    2.0 * fbm_2d_periodic(p.x, p.y, octaves, 0.5, 2.0, SEED + salt, Some(across)) - 1.0
}

/// A texture painted by `colour`, which is given each pixel's place in the
/// texture and on the shell.
fn painted(colour: impl Fn(Vector2<f32>, Vector2<f32>) -> Rgb) -> Vec<u8> {
    let mut pixels = Vec::with_capacity((SIZE * SIZE * 4) as usize);
    for y in 0..SIZE {
        for x in 0..SIZE {
            let at = Vector2::new(x as f32 + 0.5, y as f32 + 0.5) / SIZE as f32;
            colour(at, (at - Vector2::repeat(0.5)) * SPAN).write_rgba(&mut pixels);
        }
    }
    pixels
}

/// The outside, RGBA.
pub fn outside() -> Vec<u8> {
    painted(|at, p| {
        let growth = outline::growth(p);
        let cloud = clouds(at, 5, 4, 1);
        let grit = clouds(at, 70, 2, 2);
        // Fine lines of growth, and broader years of them.
        let line = (growth * 190.0 + 4.0 * cloud).sin();
        let year = (growth * 23.0 + 2.0 * cloud).sin();
        let ray = {
            let round = (p.y - 0.03).atan2(p.x + 1.4);
            let wander = 0.06 * clouds(at, 8, 2, 3);
            smoothstep(0.55, 0.95, ((round + wander) * 21.0).sin())
        };
        let along = along_layer(p);
        // Pale at a layer's free edge, dark at the foot of its fall, where
        // the next comes from under it.
        // Fainter where the layers are worn smooth, but never gone.
        let shows = 0.4 + 0.6 * shown(p);
        let edge = 1.0 - smoothstep(0.0, 0.2, (along - (1.0 - LAYER_FALL)).abs());
        let foot = along.min(1.0 - along);
        let under = 1.0 - smoothstep(0.0, 0.12, foot);
        CHALK
            .lerp(GREY, 0.55 * smoothstep(-0.2, 0.7, year + 0.6 * cloud))
            .lerp(OCHRE, 0.5 * smoothstep(0.1, 0.6, clouds(at, 7, 3, 4)))
            .lerp(MAUVE, 0.55 * ray * smoothstep(-0.5, 0.3, cloud))
            .lerp(CHALK, 0.6 * edge * shows)
            .scale((1.0 - 0.4 * under * shows) * (1.0 + 0.05 * line + 0.1 * grit))
    })
}

/// The inside, RGBA.
pub fn inside() -> Vec<u8> {
    painted(|at, p| {
        let growth = outline::growth(p);
        let share = outline::share_out(p);
        let drift = clouds(at, 4, 3, 11);
        // Bands of colour that lie as it grew, wandering.
        let band = (growth * 17.0 + 5.0 * drift).sin();
        let other = (growth * 9.0 - 4.0 * clouds(at, 3, 3, 12)).sin();
        let pearl = PEARL
            .lerp(ROSE, 0.55 * smoothstep(0.0, 1.0, band))
            .lerp(GREEN, 0.4 * smoothstep(0.2, 1.0, -band))
            .lerp(BLUE, 0.4 * smoothstep(0.2, 1.0, other));
        let ragged = 0.03 * clouds(at, 14, 3, 13);
        let margin = smoothstep(0.88, 0.97, share + ragged);
        let scar = {
            let off = (p - SCAR_AT).component_div(&SCAR_SIZE);
            // Drawn in on one side, like a kidney.
            let bean = off.norm() + 0.35 * off.y * (1.0 - off.x * off.x).max(0.0);
            1.0 - smoothstep(0.86, 1.0, bean + 2.0 * ragged)
        };
        let rings = 1.0 + 0.06 * (growth * 160.0).sin() * scar;
        pearl
            .lerp(SCAR, 0.75 * scar)
            .lerp(MARGIN, 0.8 * margin)
            .scale(rings)
    })
}
