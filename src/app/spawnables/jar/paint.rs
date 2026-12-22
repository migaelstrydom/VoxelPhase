//! A jar's paint: slip on fired clay, in bands of pattern round the wall.

use std::f32::consts::TAU;

use super::form::texture_v;
use super::kind::Style;
use super::wall::Wall;
use crate::app::spawnables::shared::textures::Rgb;
use crate::utils::math::smoothstep;
use crate::utils::noise::fbm_2d_periodic;

pub const WIDTH: u32 = 1024;
pub const HEIGHT: u32 = 1024;

const SEED: u32 = 0x0a3f;

/// How a jar is painted.
pub struct Paint {
    /// Its fired clay and the slip laid on it, sRGB.
    pub clay: [f32; 3],
    pub slip: [f32; 3],
    /// Whether it is slipped all over, the patterns left in clay.
    pub reversed: bool,
    pub bands: &'static [Band],
}

/// A band round a jar, between two heights in shares of the jar's.
pub struct Band {
    pub low: f32,
    pub high: f32,
    pub pattern: Pattern,
}

/// What fills a band, and how many times it repeats round the jar.
#[derive(Clone, Copy)]
pub enum Pattern {
    Solid,
    /// Points rising from its foot.
    Rays(f32),
    /// A meander.
    Key(f32),
    /// Petals hanging, round at the bottom.
    Tongues(f32),
    /// One wavy line.
    Waves(f32),
    /// Slanting nicks, as in a twisted rope.
    Dashes(f32),
}

/// One key, painted cells `#`, top row first: a row of them hangs side by
/// side round the jar.
const KEY: [&[u8; 8]; 7] = [
    b"#######.",
    b"#.....#.",
    b"#.###.#.",
    b"#.#.#.#.",
    b"#.#...#.",
    b"#.#####.",
    b"#.......",
];

/// The texture, RGBA, once round in `u` and up the wall in `v`.
pub fn texture(style: &Style) -> Vec<u8> {
    let paint = &style.paint;
    let rgb = |[r, g, b]: [f32; 3]| Rgb::new(r, g, b);
    let (fired, slipped) = (rgb(paint.clay), rgb(paint.slip));
    // The bands fall at the same shares of a jar of any height.
    let wall = Wall::new(style, 1.0);
    let heights: Vec<f32> = {
        let foot = texture_v(&wall, 0.0);
        (0..HEIGHT)
            .map(|y| {
                let v = (y as f32 + 0.5) / HEIGHT as f32;
                if v < foot {
                    0.0
                } else {
                    wall.at((v - foot) / (1.0 - foot)).y
                }
            })
            .collect()
    };
    let mut pixels = Vec::with_capacity((WIDTH * HEIGHT * 4) as usize);
    for (y, &height) in heights.iter().enumerate() {
        for x in 0..WIDTH {
            let u = (x as f32 + 0.5) / WIDTH as f32;
            let v = y as f32 / HEIGHT as f32;
            let cloud = fbm_2d_periodic(u * 6.0, v * 6.0, 4, 0.5, 2.0, SEED, Some(6));
            let grit = fbm_2d_periodic(u * 48.0, v * 48.0, 2, 0.5, 2.0, SEED + 1, Some(48));
            // The noise runs from 0 to 1; about its middle, -1 to 1.
            let (cloud, grit) = (2.0 * cloud - 1.0, 2.0 * grit - 1.0);
            let worn = smoothstep(0.35, 0.75, cloud + 0.4 * grit);
            let clay = fired.scale(1.0 + 0.1 * cloud + 0.06 * grit);
            let slip = slipped.scale(1.0 + 0.25 * cloud).lerp(clay, 0.6 * worn);
            let colour = if paint.slipped(u, height) { slip } else { clay };
            colour.write_rgba(&mut pixels);
        }
    }
    pixels
}

impl Paint {
    /// Whether slip is laid at `u` round the jar, `height` up it.
    fn slipped(&self, u: f32, height: f32) -> bool {
        let marked = self
            .bands
            .iter()
            .find(|band| (band.low..band.high).contains(&height))
            .is_some_and(|band| {
                let up = (height - band.low) / (band.high - band.low);
                band.pattern.marks(u, up)
            });
        marked != self.reversed
    }
}

impl Pattern {
    /// Whether it marks the point `u` round the jar and `up` its band.
    fn marks(self, u: f32, up: f32) -> bool {
        // How far from the middle of its repeat, 0 to 1.
        let aside = |repeats: f32| ((u * repeats).fract() - 0.5).abs() * 2.0;
        match self {
            Pattern::Solid => true,
            Pattern::Rays(repeats) => aside(repeats) < 0.8 * (1.0 - up),
            Pattern::Key(repeats) => {
                let row = (((1.0 - up) * KEY.len() as f32) as usize).min(KEY.len() - 1);
                let column = (((u * repeats).fract() * 8.0) as usize).min(7);
                KEY[row][column] == b'#'
            }
            Pattern::Tongues(repeats) => {
                // Round at the bottom, straight above.
                let round = (1.0 - (1.0 - (up / 0.25).min(1.0)).powi(2)).sqrt();
                aside(repeats) < 0.72 * round
            }
            Pattern::Waves(repeats) => {
                let line = 0.5 + 0.32 * (u * repeats * TAU).sin();
                (up - line).abs() < 0.16
            }
            Pattern::Dashes(repeats) => (u * repeats + 0.6 * up).fract() < 0.42,
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::app::spawnables::jar::kind::JarKind;

    #[test]
    fn bands_are_painted_and_clay_shows_between() {
        let paint = &JarKind::PaintedAmphora.style().paint;
        assert!(paint.slipped(0.3, 0.01), "the foot is dark");
        assert!(paint.slipped(0.3, 0.9), "the neck is dark");
        assert!(!paint.slipped(0.3, 0.35), "clay between rays and key");
        let dark = &JarKind::DarkAmphora.style().paint;
        assert!(dark.slipped(0.3, 0.35), "the dark one is slip all over");
    }

    /// A band that ran over the next would hide some of it.
    #[test]
    fn no_band_runs_over_another() {
        for kind in JarKind::ALL {
            for pair in kind.style().paint.bands.windows(2) {
                assert!(pair[0].high <= pair[1].low, "{kind:?} at {}", pair[1].low);
            }
        }
    }
}
