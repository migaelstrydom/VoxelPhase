//! A petal: a thick waxy blade, wide near its root and drawn in to a point,
//! dished along its length, its tip curled.
//!
//! ```text
//!   from above          along it                 across it
//!     ╭───────╮                      ╭╮ curl      ╲▁▁▁▁▁╱  dished,
//!   ──╯        ╲          ╱▔▔▔▔▔▔▔▔▔                       ribbed on top
//!   root        ▷ tip    ╱ rise
//!   ──╮   bite ╱
//!     ╰──╮▟╭──╯
//! ```

use std::f32::consts::TAU;

use nalgebra::{UnitQuaternion, Vector2, Vector3};

use crate::rendering::colour::Colour;
use crate::shape::Sheet;
use crate::utils::math::smoothstep;
use crate::utils::noise::scatter;

/// Quads round a petal and along it.
const ROUND: u32 = 24;
const ALONG: u32 = 16;
/// Steps its middle line is followed in.
const STEPS: usize = 12;

/// How wide it is at its root, against its widest, and where its widest is.
const ROOT_WIDTH: f32 = 0.58;
const WIDEST: f32 = 0.36;
/// How much thinner it is at its tip than at its root.
const THINNING: f32 = 0.55;
/// Ribs across its top, and how far they stand out, of its thickness.
const RIBS: f32 = 5.0;
const RIB_DEPTH: f32 = 0.09;

/// A petal, in the frame of its hinge: +Z out along it, +Y up.
#[derive(Debug, Clone, Copy)]
pub struct Blade {
    /// How far it reaches from its root, along +Z, m.
    pub reach: f32,
    /// Its widest, and its thickest, m.
    pub width: f32,
    pub thickness: f32,
    /// How sharply it is drawn in to its tip: at ½ its end is round, at 1 its
    /// edges run nearly straight in.
    pub sharpness: f32,
    /// How steeply it leaves its root, radians over level; it is level by
    /// where its tip begins to curl.
    pub rise: f32,
    /// How far its tip curls, radians: up, or down if below zero.
    pub curl: f32,
    /// How far its edges stand over its middle, of its width.
    pub dish: f32,
    /// How wavy its edges are, of its width.
    pub ruffle: f32,
    /// A bite torn out of one edge: how far along it, and how deep, of its
    /// width there; the edge is the one at +X, or at −X if below zero.
    pub bite: Option<(f32, f32)>,
    /// Seed of its waves.
    pub seed: u32,
}

impl Blade {
    /// It as a shape, in `colour`.
    pub fn sheet(self, colour: Colour) -> Sheet {
        Sheet::through(ROUND, ALONG, move |at| self.point(at)).colour(colour)
    }

    /// Where its tip is.
    pub fn tip(&self) -> Vector3<f32> {
        self.middle(1.0).0
    }

    /// How far its skin rises over its root, turned by `turn`, m.
    pub fn highest(&self, turn: &UnitQuaternion<f32>) -> f32 {
        let grid = |cuts: u32| (0..=cuts).map(move |nth| nth as f32 / cuts as f32);
        grid(ROUND)
            .flat_map(|round| grid(ALONG).map(move |along| Vector2::new(round, along)))
            .map(|at| (turn * self.point(at)).y)
            .fold(f32::MIN, f32::max)
    }

    /// How far over level it runs, `along` it.
    fn slope(&self, along: f32) -> f32 {
        self.rise * (1.0 - smoothstep(0.1, 0.75, along)) + self.curl * smoothstep(0.6, 1.0, along)
    }

    /// Its middle line `along` it, and the way up from its top there.
    fn middle(&self, along: f32) -> (Vector3<f32>, Vector3<f32>) {
        let step = along / STEPS as f32;
        let run = |to: f32| (to * step, self.slope((to - 0.5) * step));
        let mut at = Vector3::zeros();
        for nth in 1..=STEPS {
            let (_, slope) = run(nth as f32);
            at += Vector3::new(0.0, slope.sin(), slope.cos()) * (step * self.reach);
        }
        let slope = self.slope(along);
        (at, Vector3::new(0.0, slope.cos(), -slope.sin()))
    }

    /// Half its width `along` it, on the side `side` (+1 toward +X).
    fn half_width(&self, along: f32, side: f32) -> f32 {
        let swelling = ROOT_WIDTH + (1.0 - ROOT_WIDTH) * smoothstep(0.0, WIDEST, along);
        let drawn_in = ((along - WIDEST) / (1.0 - WIDEST)).max(0.0);
        let whole =
            0.5 * self.width * swelling * (1.0 - drawn_in.powi(2)).max(0.0).powf(self.sharpness);
        let bitten = self.bite.map_or(0.0, |(at, depth)| {
            let off = (along - at) / 0.09;
            if side * depth > 0.0 {
                depth.abs() * (1.0 - off * off).max(0.0).sqrt()
            } else {
                0.0
            }
        });
        whole * (1.0 - bitten)
    }

    /// The point of its skin `at.x` of the way round it, from its +X edge over
    /// its top, and `at.y` along it.
    fn point(&self, at: Vector2<f32>) -> Vector3<f32> {
        let (up, across) = (TAU * at.x).sin_cos();
        let (middle, over) = self.middle(at.y);
        let half_width = self.half_width(at.y, across);
        let wave = scatter(self.seed, 21) * TAU + at.y * (9.0 + 3.0 * scatter(self.seed, 22));
        let edge = across.abs().powi(3);
        let lifted = self.width
            * (self.dish * across * across + self.ruffle * edge * (wave + across.signum()).sin())
            * (half_width / (0.5 * self.width));
        let closing = (1.0 - at.y.powi(6)).max(0.0).sqrt() * smoothstep(-0.12, 0.04, at.y);
        let ribs = 1.0 + RIB_DEPTH * (up > 0.0) as u8 as f32 * (RIBS * TAU * 0.5 * across).cos();
        let thick = 0.5 * self.thickness * (1.0 - THINNING * at.y) * closing * ribs;
        middle
            + Vector3::x() * (half_width * across)
            + over * (lifted + thick * up.signum() * up.abs().powf(0.7))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shape::Shape;

    fn blade() -> Blade {
        Blade {
            reach: 0.5,
            width: 0.4,
            thickness: 0.04,
            sharpness: 1.0,
            rise: 0.4,
            curl: 0.5,
            dish: 0.08,
            ruffle: 0.02,
            bite: Some((0.6, 0.4)),
            seed: 3,
        }
    }

    #[test]
    fn it_is_as_big_as_it_says_and_faces_out() {
        let mesh = blade().sheet(Colour::WHITE).mesh();
        let widest = mesh.vertices.iter().map(|v| v.pos.x.abs());
        let widest = widest.fold(0.0, f32::max);
        assert!((widest - 0.2).abs() < 0.01, "{widest}");
        for t in mesh.indices.chunks_exact(3) {
            let [a, b, c] = [0, 1, 2].map(|i| &mesh.vertices[t[i] as usize]);
            let facing = (b.pos - a.pos).cross(&(c.pos - a.pos));
            let normals = a.normal + b.normal + c.normal;
            assert!(facing.dot(&normals) >= -1e-7);
        }
        // Its top is over its underside.
        let volume: f32 = mesh
            .indices
            .chunks_exact(3)
            .map(|t| {
                let [a, b, c] = [0, 1, 2].map(|i| mesh.vertices[t[i] as usize].pos);
                a.dot(&b.cross(&c)) / 6.0
            })
            .sum();
        assert!(volume > 0.002, "{volume}");
    }
}
