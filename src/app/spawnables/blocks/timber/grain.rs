//! A hewn oak baulk's faces, cut into its texture: long grain on the four
//! sides it was hewn along, growth rings on the two ends it was sawn across.
//!
//! ```text
//!   sides: latewood lines along the grain ─┬─ adze scallops across it
//!                                          ├─ one drying check, running a way and stopping
//!                                          └─ a knot
//!   ends:  growth rings round an off-centre pith ── radial checks out from it
//! ```
//!
//! Which way the grain runs on a side is the face's business: the mesh lays
//! each face's texture by its own axes, so a side whose `u` runs along the
//! baulk is cut with its grain along `u`.

use std::f32::consts::TAU;

use crate::app::spawnables::blocks::texels::{each_texel, from_edge, smoothstep};
use crate::core::error::EngineResult;
use crate::rendering::carving::Carving;
use crate::utils::noise::fbm_2d_periodic;

/// The full range of the relief, in texture widths: as deep as a check.
const DEPTH: f32 = 0.055;

/// Latewood lines across a side, how dark they are and how far they sink.
const GRAIN_LINES: f32 = 26.0;
const GRAIN_SHADE: f32 = 0.93;
const GRAIN_HEIGHT: f32 = 0.98;

/// Adze scallops along a side: about how many, how much their pitch
/// wanders (in scoops), how deep each scoop is, and how much brighter the lip
/// at its end catches the light. What a hewn face is seen by first.
const SCALLOPS: f32 = 5.0;
const SCALLOP_WANDER: f32 = 1.6;
const SCALLOP_HEIGHT: f32 = 0.7;
const SCALLOP_LIP: f32 = 0.12;

/// The drying check on a side: where across it runs, from where to where
/// along, its widest half-width, and how dark its depth is.
const CHECK_AT: f32 = 0.78;
const CHECK_SPAN: (f32, f32) = (0.3, 0.9);
const CHECK_WIDTH: f32 = 0.004;
const CHECK_SHADE: f32 = 0.55;

/// The knot on a side: where, its half-length along the grain and across.
const KNOT_AT: (f32, f32) = (0.22, 0.3);
const KNOT_SIZE: (f32, f32) = (0.08, 0.05);
const KNOT_SHADE: f32 = 0.55;

/// End grain: where the pith sits, how many rings cross to the rim, and how
/// much darker end grain reads, drinking the light.
const PITH: (f32, f32) = (0.56, 0.45);
const RINGS: f32 = 16.0;
const END_SHADE: f32 = 0.96;
const RING_SHADE: f32 = 0.88;

/// How far the rings wander from true circles, as a share of their radius.
const RING_WOBBLE: f32 = 0.3;

/// Radial checks on an end: their bearings (rad) and how far out they run.
/// Uneven, and one splits right to the rim: evenly spaced, they read as a
/// symbol.
const RADIAL_CHECKS: [(f32, f32); 4] = [(0.5, 0.75), (1.9, 0.18), (3.5, 0.3), (4.4, 0.12)];
const RADIAL_WIDTH: f32 = 0.006;

/// Grime the arrises gather, darkening the rim of every face.
const RIM_GRIME: f32 = 0.85;
const RIM_REACH: f32 = 0.05;

/// Which face of the baulk is cut.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Grain {
    /// A side whose texture's `v` runs along the baulk.
    AlongV,
    /// A side whose texture's `u` runs along the baulk.
    AlongU,
    /// An end, sawn across the grain.
    End,
}

/// The cutting of one face of a baulk.
#[derive(Clone, Copy, Debug)]
pub struct TimberFace(pub Grain);

impl TimberFace {
    /// A side, with `along` the distance along the grain and `across` the
    /// distance across it: relief height and shade.
    fn side(along: f32, across: f32, soft: f32) -> (f32, f32) {
        let wander = fbm_2d_periodic(along * 2.0, across * 3.0, 3, 0.5, 2.0, 5, Some(2));
        let line = 0.5 + 0.5 * (TAU * (across * GRAIN_LINES + wander * 2.5)).sin();
        let latewood = smoothstep(0.75, 0.95, line);
        let mut height = 1.0 + (GRAIN_HEIGHT - 1.0) * latewood;
        let mut shade = 1.0 + (GRAIN_SHADE - 1.0) * latewood;

        let pitch = fbm_2d_periodic(along * 2.0, across * 0.5, 2, 0.5, 2.0, 9, Some(2));
        let scoop = (along * SCALLOPS + pitch * SCALLOP_WANDER).fract();
        height += (SCALLOP_HEIGHT - 1.0) * (1.0 - (2.0 * scoop - 1.0).powi(2));
        shade *= 1.0 + SCALLOP_LIP * smoothstep(0.75, 1.0, scoop);

        let check_line = CHECK_AT + 0.06 * (wander - 0.5);
        let reach = smoothstep(CHECK_SPAN.0, CHECK_SPAN.0 + 0.08, along)
            * smoothstep(CHECK_SPAN.1, CHECK_SPAN.1 - 0.15, along);
        let check = smoothstep(
            CHECK_WIDTH * reach + soft,
            CHECK_WIDTH * reach,
            (across - check_line).abs(),
        ) * reach;
        height = height.min(1.0 - check);
        shade *= 1.0 + (CHECK_SHADE - 1.0) * check;

        let knot = (((along - KNOT_AT.0) / KNOT_SIZE.0).powi(2)
            + ((across - KNOT_AT.1) / KNOT_SIZE.1).powi(2))
        .sqrt();
        let in_knot = smoothstep(1.0, 0.85, knot);
        let knot_rings = 0.5 + 0.5 * (knot * 12.0).sin();
        let knot_rim = smoothstep(0.6, 0.95, knot) * in_knot;
        shade *= 1.0 + (KNOT_SHADE - 1.0) * in_knot * (0.5 + 0.3 * knot_rings + 0.2 * knot_rim);
        height += 0.06 * in_knot * (1.0 - knot);
        (height, shade)
    }

    /// An end: rings round the pith, checks out from it.
    fn end(u: f32, v: f32, soft: f32) -> (f32, f32) {
        let (dx, dy) = (u - PITH.0, v - PITH.1);
        let warp = fbm_2d_periodic(u * 4.0, v * 4.0, 2, 0.5, 2.0, 17, Some(4));
        let radius = (dx * dx + dy * dy).sqrt() * (1.0 + RING_WOBBLE * (warp - 0.5));
        let ring = 0.5 + 0.5 * (TAU * radius * RINGS).sin();
        let latewood = smoothstep(0.7, 0.95, ring);
        let mut height = 1.0 - 0.04 * latewood;
        let mut shade = END_SHADE * (1.0 + (RING_SHADE - 1.0) * latewood);

        let bearing = dy.atan2(dx).rem_euclid(TAU);
        for (towards, reach) in RADIAL_CHECKS {
            let off = (bearing - towards + TAU * 0.5).rem_euclid(TAU) - TAU * 0.5;
            let taper = smoothstep(reach, 0.0, radius);
            let width = RADIAL_WIDTH * taper / radius.max(0.02);
            let check = smoothstep(width + soft, width, off.abs())
                * smoothstep(0.02, 0.06, radius)
                * taper.min(1.0);
            height = height.min(1.0 - check);
            shade *= 1.0 + (CHECK_SHADE - 1.0) * check;
        }
        (height, shade)
    }
}

impl Carving for TimberFace {
    fn id(&self) -> &'static str {
        match self.0 {
            Grain::AlongV => "timber-side-v",
            Grain::AlongU => "timber-side-u",
            Grain::End => "timber-end",
        }
    }

    fn depth(&self) -> f32 {
        DEPTH
    }

    fn carve(&self, pixels: &mut [u8], size: u32) -> EngineResult<()> {
        let soft = 1.2 / size as f32;
        each_texel(pixels, size, |mut texel| {
            let (u, v) = (texel.u, texel.v);
            let (height, shade) = match self.0 {
                Grain::AlongV => Self::side(v, u, soft),
                Grain::AlongU => Self::side(u, v, soft),
                Grain::End => Self::end(u, v, soft),
            };
            let grime = 1.0 + (RIM_GRIME - 1.0) * smoothstep(RIM_REACH, 0.0, from_edge(u, v));
            texel.shade(shade * grime);
            texel.cut(height);
        });
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::spawnables::blocks::texels::{blank, height_at};

    const SIZE: u32 = 128;

    fn cut(grain: Grain) -> Vec<u8> {
        let mut pixels = blank(SIZE);
        TimberFace(grain).carve(&mut pixels, SIZE).expect("carves");
        pixels
    }

    /// A side's grain runs the way it is told: along `v`, the texture changes
    /// less down a column than along a row.
    #[test]
    fn a_side_s_grain_runs_its_own_way() {
        let pixels = cut(Grain::AlongV);
        let shade = |x: u32, y: u32| pixels[((y * SIZE + x) * 4) as usize] as f32;
        let (mut down, mut across) = (0.0, 0.0);
        for y in 10..SIZE - 11 {
            for x in 10..SIZE - 11 {
                down += (shade(x, y + 1) - shade(x, y)).abs();
                across += (shade(x + 1, y) - shade(x, y)).abs();
            }
        }
        assert!(across > down * 1.5, "across {across}, down {down}");
    }

    /// A side's check is cut deep; an end's checks run out from its pith.
    #[test]
    fn checks_are_cut() {
        let lowest = |pixels: &[u8]| pixels.chunks_exact(4).map(|t| t[3]).min().unwrap();
        assert!(lowest(&cut(Grain::AlongU)) < 100);
        assert!(lowest(&cut(Grain::End)) < 100);
        assert!(height_at(&cut(Grain::End), SIZE, 0.05, 0.05) > 0.9);
    }
}
