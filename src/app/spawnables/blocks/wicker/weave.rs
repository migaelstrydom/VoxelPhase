//! A hamper's weave, cut into its texture: round willow rods over and under
//! one another, the dark of the inside between them, and a border of cane
//! wrapped round the rim of each face.
//!
//! ```text
//!   stakes run along v, weavers along u ── whichever is over at a crossing
//!   stands proud, the other dips under it ── gaps between them sink dark
//!   rim: cane wrapped on the slant, round in section
//! ```

use std::f32::consts::{PI, TAU};

use crate::app::spawnables::blocks::texels::{each_texel, from_edge, smoothstep};
use crate::core::error::EngineResult;
use crate::rendering::carving::Carving;
use crate::utils::noise::scatter;

/// The full range of the relief, in texture widths: a rod's thickness.
const DEPTH: f32 = 0.02;

/// Lanes across a face each way, each woven by a pair of rods side by side;
/// how much of its half of the lane each rod fills (the rest is gap, which
/// shows the water running through), and how far a rod wanders off its
/// lane's line, as a share of the lane: hand-made, not machined.
const LANES: f32 = 8.0;
const ROD_FILL: f32 = 0.8;
const ROD_WANDER: f32 = 0.06;

/// Heights: a rod's crown over a crossing, under one, and the gap.
const OVER: f32 = 1.0;
const UNDER: f32 = 0.72;
const GAP: f32 = 0.0;

/// Shading: a rod passing under, the sides of a rod turning away, the gap.
const UNDER_SHADE: f32 = 0.92;
const ROD_EDGE_SHADE: f32 = 0.85;
const GAP_SHADE: f32 = 0.3;

/// How much one rod differs in colour from the next, either way.
const ROD_TONE: f32 = 0.2;

/// The wrapped border: how wide, how many turns of cane cross a face's
/// edge, and how the cane's shade stands to the willow's: lighter, so the
/// border is a bead round the face, not a dark frame.
const RIM: f32 = 0.075;
const RIM_TURNS: f32 = 60.0;
const RIM_SHADE: f32 = 1.05;

/// The weave of every face of a hamper.
#[derive(Clone, Copy, Debug)]
pub struct Weave;

impl Weave {
    /// The pair of rods' section across their lane at `across` (`0..1` over
    /// the lane): how high it stands, `0` where the lane is gap.
    fn section(across: f32) -> f32 {
        Self::rod((across.clamp(0.0, 0.999) * 2.0).fract())
    }

    /// One rod's section across its half of a lane.
    fn rod(across: f32) -> f32 {
        let off = (2.0 * across - 1.0).abs() / ROD_FILL;
        if off >= 1.0 {
            0.0
        } else {
            (1.0 - off * off).sqrt()
        }
    }

    /// The weave at `(u, v)`: height and shade.
    fn woven(u: f32, v: f32) -> (f32, f32) {
        let (su, sv) = (u * LANES, v * LANES);
        let (stake, weaver) = (su.floor(), sv.floor());
        let wander = |lane: f32, along: f32| {
            ROD_WANDER * (TAU * (along * 1.3 + scatter(lane as u32, 7))).sin()
        };
        // A stake runs along v in lane `stake`; a weaver along u in lane
        // `weaver`. At this crossing one is over: they alternate both ways.
        let stake_over = (stake + weaver) as i32 % 2 == 0;
        // Each rod bows towards the crossing it is over and away from the
        // one it dips under.
        let stake_bow = 0.5 - 0.5 * (PI * 2.0 * sv.fract()).cos();
        let weaver_bow = 0.5 - 0.5 * (PI * 2.0 * su.fract()).cos();
        let stake_section = Self::section(su.fract() + wander(stake, v));
        let weaver_section = Self::section(sv.fract() + wander(weaver + 100.0, u));

        let lift = |over: bool, bow: f32| {
            if over {
                UNDER + (OVER - UNDER) * bow
            } else {
                UNDER - 0.2 * bow
            }
        };
        let stake_height = stake_section * lift(stake_over, stake_bow);
        let weaver_height = weaver_section * lift(!stake_over, weaver_bow);

        let (height, section, lane, over) = if stake_height >= weaver_height {
            (stake_height, stake_section, stake as u32, stake_over)
        } else {
            (
                weaver_height,
                weaver_section,
                1000 + weaver as u32,
                !stake_over,
            )
        };
        if section <= 0.0 {
            return (GAP, GAP_SHADE);
        }
        let tone = 1.0 + ROD_TONE * scatter(lane, 3);
        let rounded = ROD_EDGE_SHADE + (1.0 - ROD_EDGE_SHADE) * section;
        let under = if over { 1.0 } else { UNDER_SHADE };
        (height.max(0.05), tone * rounded * under)
    }

    /// The wrapped border at `(u, v)`, `edge` from the face's edge: height
    /// and shade.
    fn wrapped(u: f32, v: f32, edge: f32) -> (f32, f32) {
        let turn = ((u + v) * RIM_TURNS).fract();
        let section = Self::rod(turn);
        let across = (edge / RIM).clamp(0.0, 1.0);
        let round = (1.0 - (2.0 * across - 1.0).powi(2)).max(0.0).sqrt();
        let height = 0.6 + 0.4 * round * section.max(0.3);
        (
            height,
            RIM_SHADE * (ROD_EDGE_SHADE + (1.0 - ROD_EDGE_SHADE) * section),
        )
    }
}

impl Carving for Weave {
    fn id(&self) -> &'static str {
        "wicker-weave"
    }

    fn depth(&self) -> f32 {
        DEPTH
    }

    fn carve(&self, pixels: &mut [u8], size: u32) -> EngineResult<()> {
        each_texel(pixels, size, |mut texel| {
            let (u, v) = (texel.u, texel.v);
            let edge = from_edge(u, v);
            let rim = smoothstep(RIM + 0.004, RIM - 0.004, edge);
            let (woven_height, woven_shade) = Self::woven(u, v);
            let (rim_height, rim_shade) = Self::wrapped(u, v, edge);
            let height = woven_height + (rim_height - woven_height) * rim;
            let shade = woven_shade + (rim_shade - woven_shade) * rim;
            texel.shade(shade);
            texel.cut(height);
        });
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::spawnables::blocks::texels::{blank, height_at};

    const SIZE: u32 = 256;

    /// The rods stand proud of the gaps between them, and the gaps, where
    /// water runs through, are a fraction of the face, not most of it.
    #[test]
    fn rods_stand_over_gaps() {
        let mut pixels = blank(SIZE);
        Weave.carve(&mut pixels, SIZE).expect("carves");
        let heights: Vec<f32> = pixels
            .chunks_exact(4)
            .map(|t| t[3] as f32 / 255.0)
            .collect();
        let top = heights.iter().copied().fold(0.0, f32::max);
        let gaps = heights.iter().filter(|&&h| h < 0.1).count() as f32 / heights.len() as f32;
        assert!(top > 0.95, "no rod stands proud: {top}");
        assert!((0.01..0.4).contains(&gaps), "gaps cover {gaps} of the face");
        assert!(
            height_at(&pixels, SIZE, 0.01, 0.5) > 0.5,
            "the rim is wrapped cane"
        );
    }
}
